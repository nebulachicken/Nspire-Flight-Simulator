#include "flight.h"

static const float gravity_sea = 9.80665f;
static const float vectoring_gain = .48f, vectoring_limit = 320000;

typedef struct { float density, sound; } Air;
typedef struct { float height; Air air; } AirSample;

/* Samples of the standard atmosphere. Linear interpolation avoids exp and pow in the solver. */
static const AirSample atmosphere[] = {
    {0,      {1.2250f, 340.29f}},
    {2000,   {1.0065f, 332.53f}},
    {4000,   {.81913f, 324.58f}},
    {6000,   {.65970f, 316.45f}},
    {8000,   {.52517f, 308.06f}},
    {10000,  {.41271f, 299.46f}},
    {11000,  {.36392f, 295.07f}},
    {15000,  {.19367f, 295.07f}},
    {20000,  {.08803f, 295.07f}},
    {25000,  {.03947f, 298.46f}},
    {30000,  {.01801f, 301.71f}},
    {35000,  {.00821f, 308.44f}},
    {40000,  {.00400f, 317.19f}},
    {45000,  {.00197f, 325.80f}},
    {50000,  {.00103f, 329.80f}},
    {60000,  {.000310f, 315.06f}},
    {70000,  {.000083f, 296.82f}},
    {80000,  {.0000185f, 281.12f}},
    {90000,  {.0000034f, 276.0f}},
    {100000, {.00000056f, 280.0f}},
    {120000, {.00000002f, 310.0f}},
    {160000, {0, 310.0f}},
};

static inline float bound(float value, float low, float high) {
    return value < low ? low : value > high ? high : value;
}

static Air air_at(float altitude) {
    unsigned upper = 1;
    unsigned count = sizeof(atmosphere) / sizeof(*atmosphere);
    if (altitude >= atmosphere[count - 1].height) return atmosphere[count - 1].air;
    while (altitude > atmosphere[upper].height) upper++;
    AirSample a = atmosphere[upper - 1], b = atmosphere[upper];
    float t = bound((altitude - a.height) / (b.height - a.height), 0, 1);
    return (Air){a.air.density + t * (b.air.density - a.air.density),
                 a.air.sound + t * (b.air.sound - a.air.sound)};
}

static float speed_limit(const FlightModel *model, double altitude, float sound_speed) {
    float mach = model->max_mach;
    if (model->peak_mach_altitude > 0) {
        /* Full rated Mach in the design altitude band, lower limits outside it. */
        float offset = fabsf((float)altitude - model->peak_mach_altitude);
        mach *= 1 - bound((offset - 1500) * .000014f, 0, .60f);
    }
    return mach * sound_speed;
}

static inline FlightVector fv(float x, float y, float z) { return (FlightVector){x, y, z}; }
static inline FlightVector from_vec(Vec3 v) { return fv(v.x, v.y, v.z); }
static inline FlightVector plus(FlightVector a, FlightVector b) { return fv(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline FlightVector times(FlightVector a, float b) { return fv(a.x * b, a.y * b, a.z * b); }
static inline float dot(FlightVector a, FlightVector b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline FlightVector cross(FlightVector a, FlightVector b) {
    return fv(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}

/* Because these axes already have unit length before each small rotation, one Newton step
 * corrects roundoff without a square root. The cross products keep them perpendicular. */
static inline FlightVector near_unit(FlightVector axis) {
    return times(axis, 1.5f - .5f * dot(axis, axis));
}

static void straighten(FlightAttitude *attitude) {
    attitude->forward = near_unit(attitude->forward);
    attitude->right = near_unit(cross(attitude->up, attitude->forward));
    attitude->up = cross(attitude->forward, attitude->right);
}

static void rotate_pair(FlightVector *a, FlightVector *b, float angle) {
    /* Per-tick rotations and the initial trim angle are both small. */
    float squared = angle * angle;
    float s = angle * (1 - squared * (1.0f / 6));
    float c = 1 + squared * (-.5f + squared * (1.0f / 24));
    FlightVector old_a = *a;
    *a = plus(times(old_a, c), times(*b, s));
    *b = plus(times(*b, c), times(old_a, -s));
}

static void set_attitude(FlightMotion *motion, const EarthFrame *earth, double heading) {
    float s = sinf((float)heading), c = cosf((float)heading);
    FlightVector east = from_vec(earth->east), north = from_vec(earth->north);
    motion->attitude = (FlightAttitude){
        .right = plus(times(east, c), times(north, -s)),
        .up = from_vec(earth->up),
        .forward = plus(times(east, s), times(north, c))
    };
    straighten(&motion->attitude);
}

void flight_toggle_altitude_hold(FlightMotion *motion) {
    motion->altitude_hold = !motion->grounded && !motion->altitude_hold;
    if (motion->altitude_hold) {
        motion->hold_altitude = motion->altitude;
        motion->hold_trim = 0;
    }
}

void flight_reset(FlightMotion *motion, const FlightModel *model, const EarthFrame *earth,
                  double altitude, float speed, double heading, float throttle, bool grounded) {
    Air air = air_at((float)altitude);
    if (!grounded && model->engine == THRUST_COMBINED) {
        /* Use a density-adjusted speed for custom spawns in thin air. */
        float density = air.density > .00085f ? air.density : .00085f;
        float trim_speed = sqrtf(2 * gravity_sea / (density * model->wing_area_per_mass * .85f));
        speed = bound(trim_speed, speed, .85f * speed_limit(model, altitude, air.sound));
    }
    *motion = (FlightMotion){.altitude = altitude, .speed = speed, .air_density = air.density,
                             .sound_speed = air.sound, .power = throttle, .grounded = grounded};
    set_attitude(motion, earth, heading);
    motion->velocity = times(motion->attitude.forward, speed);

    /* Airborne starts begin in trim when the selected speed and density permit it. */
    if (!grounded && model->engine != THRUST_VECTOR) {
        float q = .5f * air.density * speed * speed * model->wing_area_per_mass;
        if (q > .1f) {
            float pitch = bound(gravity_sea / (q * model->lift_slope) - model->incidence,
                                -.04f, .67f * model->stall_sine);
            rotate_pair(&motion->attitude.forward, &motion->attitude.up, pitch);
            straighten(&motion->attitude);
        }
    }
}

bool flight_gear_down(const FlightMotion *motion, const FlightModel *model) {
    return model->gear && (motion->grounded || motion->altitude < model->wheel + 28);
}

/* Positive means the nose is above the local flight path. Incidence is in sine units. */
static float attack_sine(const FlightAttitude *attitude, const FlightModel *model,
                         FlightVector track, float along) {
    return -dot(attitude->up, track) + model->incidence * along;
}

static void follow_surface(FlightAttitude *attitude, FlightVector radial) {
    float nose = dot(attitude->forward, radial);
    float elevation = bound(nose, 0, .24f);
    FlightVector horizontal = plus(attitude->forward, times(radial, -nose));
    horizontal = times(horizontal, 1 / sqrtf(dot(horizontal, horizontal)));
    attitude->forward = plus(times(horizontal, sqrtf(1 - elevation * elevation)), times(radial, elevation));
    attitude->right = cross(radial, horizontal);
    attitude->up = cross(attitude->forward, attitude->right);
}

static FlightVector ground_track(const FlightAttitude *attitude, FlightVector radial) {
    return near_unit(cross(attitude->right, radial));
}

static void update_attitude(FlightMotion *motion, const FlightModel *model, FlightInput input,
                            FlightVector radial, FlightVector track, float authority, float dt) {
    FlightAttitude *a = &motion->attitude;
    float response = bound(dt * 11, 0, 1);
    float pitch = input.pitch * model->pitch_rate * authority;
    if (!motion->grounded && motion->stalled)
        pitch -= bound(attack_sine(a, model, track, dot(a->forward, track)), -.45f, .45f) * .4f;
    motion->pitch_rate += (pitch - motion->pitch_rate) * response;
    motion->roll_rate += (input.roll * model->roll_rate * authority - motion->roll_rate) * response;
    float yaw = 0;
    if (motion->grounded) {
        yaw = input.roll * bound(motion->speed * .041f, 0, .85f);
        motion->roll_rate = 0;
    } else if (motion->speed > 1) {
        /* Align the nose with the airflow as lift bends the flight path into a turn. */
        yaw = bound(dot(a->right, track) * 2.5f * authority, -1.1f, 1.1f);
    }
    if (!motion->grounded && motion->roll_rate) rotate_pair(&a->up, &a->right, motion->roll_rate * dt);
    if (motion->pitch_rate) rotate_pair(&a->forward, &a->up, motion->pitch_rate * dt);
    if (yaw) rotate_pair(&a->forward, &a->right, yaw * dt);
    if (motion->grounded && (yaw || motion->pitch_rate)) follow_surface(a, radial);
    else if (motion->roll_rate || motion->pitch_rate || yaw) straighten(a);
}

static float engine_accel(const FlightModel *model, Air air, float speed, float mach, float power) {
    float available = model->thrust * power;
    switch (model->engine) {
    case THRUST_PROP:
        return available * (air.density / 1.225f) / (1 + speed * (1.0f / 90));
    case THRUST_JET:
        return available * sqrtf(air.density / 1.225f) * (1 + .22f * bound(mach, 0, 1.8f));
    case THRUST_BOOST:
        /* The air-launched model uses boost before the ramjet is up to operating speed. */
        return available * bound(.58f + mach * .075f, .58f, 1.25f) * bound(air.density * 100, 0, 1);
    case THRUST_VECTOR:
        return available;
    case THRUST_COMBINED: {
        /* The low-speed turbine hands off to the high-speed air-breathing cycle. */
        float turbo = sqrtf(air.density * (1.0f / 1.225f)) * (.90f + .20f * bound(mach, 0, 1.9f));
        float ram = bound(air.density * 1400, 0, 1) * (.76f + .045f * bound(mach, 0, 10));
        float transition = bound((mach - 1.1f) * .65f, 0, 1);
        return available * (turbo + (ram - turbo) * transition);
    }
    }
    return 0;
}

static float vectoring_accel(float speed) { return bound(speed * vectoring_gain, 0, vectoring_limit); }

static float vector_drag(const FlightModel *model, float mach) {
    float ratio = mach / (model->max_mach * 1.035f);
    return model->thrust * ratio * ratio;
}

static float altitude_hold_rate(FlightMotion *motion, const FlightModel *model,
                                FlightVector radial, FlightVector track, float q, float thrust,
                                float mach, float gravity, float inverse_radius, float max_rate, float dt) {
    const FlightAttitude *a = &motion->attitude;
    float speed = motion->speed, vertical = motion->vertical_speed;
    float along = dot(a->forward, track);
    if (speed < 1 || along < .5f) return 0;

    float horizontal_squared = bound(speed * speed - vertical * vertical, 0, speed * speed);
    float climb_limit = .22f * speed;
    float climb = bound((float)(motion->hold_altitude - motion->altitude) * .25f, -climb_limit, climb_limit);
    float climb_error = climb - vertical;
    /* Cancel gravity and follow the globe's curvature while correcting the vertical speed. */
    float level_force = gravity - horizontal_squared * inverse_radius;
    float required = level_force + .8f * climb_error + motion->hold_trim;
    float nose = dot(a->forward, radial), up = dot(a->up, radial);
    float current = thrust * nose, response = thrust * up;
    float trim_rate = -speed * inverse_radius * up;
    float correction;
    bool lift_limited = false;
    if (model->engine == THRUST_VECTOR) {
        float vectoring = vectoring_accel(speed), track_up = dot(track, radial);
        float drag = vector_drag(model, mach);
        current += vectoring * (nose - along * track_up) - drag * track_up;
        response += vectoring * (up - dot(a->up, track) * track_up);
        if (fabsf(response) < 1) return 0;
        correction = (required - current) / response;
        /* Quasar can gain several km/s in a tick. Lead the change in the force needed to stay level. */
        float force_slope = -2 * speed * inverse_radius;
        if (vectoring < vectoring_limit) force_slope -= vectoring_gain * level_force / (thrust + vectoring);
        trim_rate += force_slope * (thrust * along - drag) / response;
    } else {
        float lift_up = q * model->lift_slope * dot(cross(track, a->right), radial);
        float attack = attack_sine(a, model, track, along);
        current += lift_up * attack;
        response += lift_up * along;
        if (fabsf(response) < 1) return 0;
        float limit = .85f * model->stall_sine;
        float target = attack + (required - current) / response * along;
        float limited = bound(target, -limit, limit);
        lift_limited = limited != target;
        correction = (limited - attack) / along;
    }
    /* Forces are evaluated after the pitch step, so account for that rotation in the correction. */
    float rate = trim_rate + 3 * (correction - trim_rate * dt);
    if (!lift_limited && fabsf(rate) < max_rate) {
        float trim_limit = fabsf(response) * .04f;
        motion->hold_trim = bound(motion->hold_trim + .2f * dt * climb_error, -trim_limit, trim_limit);
    }
    return rate;
}

static FlightVector forces(FlightMotion *motion, const FlightModel *model, float thrust, float mach,
                           FlightVector radial, FlightVector track, float q, float gravity, float dt) {
    const FlightAttitude *a = &motion->attitude;
    FlightVector net = plus(times(a->forward, thrust), times(radial, -gravity));
    if (model->engine == THRUST_VECTOR) {
        /* The fictional Quasar keeps its rated speed and steerable drive in thin air. */
        float along = dot(a->forward, track);
        FlightVector steering = plus(a->forward, times(track, -along));
        if (along < -.98f) steering = times(a->right, .23f);
        motion->stalled = false;
        return plus(plus(net, times(steering, vectoring_accel(motion->speed))), times(track, -vector_drag(model, mach)));
    }

    float slip = dot(track, a->right);
    float along = dot(track, a->forward);
    float attack = attack_sine(a, model, track, along);
    float separated = bound((fabsf(attack) - model->stall_sine) * 3.2f, 0, 1);
    float cl = model->lift_slope * attack;
    if (separated > 0) {
        cl = copysignf(model->lift_slope * model->stall_sine * (1 - .72f * separated), attack);
    }
    if (along < 0) {
        separated = 1;
        cl *= .2f;
    }
    motion->stalled = !motion->grounded && q > .025f && separated > 0;

    float wave = bound((mach - .76f) * 5, 0, 1) * bound(2.1f - mach, .21f, 1);
    float drag = model->parasitic_drag + model->wave_drag * wave + model->induced_drag * cl * cl +
                 .58f * separated * separated + .20f * slip * slip;
    if (flight_gear_down(motion, model)) drag += .023f;
    float resistance = bound(drag * q, 0, motion->speed * (.72f / dt));
    float max_lift = model->load_limit * gravity;
    FlightVector lift = times(cross(track, a->right), bound(q * cl, -max_lift, max_lift));
    FlightVector lateral = plus(a->right, times(track, -slip));
    float side_force = bound(-.38f * q * slip, -35, 35);
    return plus(plus(net, lift), plus(times(track, -resistance), times(lateral, side_force)));
}

/* First contact of the straight displacement with the sea-level surface plus gear clearance. */
static double contact_fraction(Vec3 displacement, Vec3 radial, double radius, double clearance) {
    double inward = -vdot(displacement, radial);
    if (inward <= 0 || inward < clearance) return 2;
    if (clearance <= 0) return 0;
    double a = vdot(displacement, displacement);
    double b = radius * inward;
    double c = clearance * (2 * radius - clearance);
    double disc = b * b - a * c;
    if (disc < 0) return 2;
    return c / (b + sqrt(disc));
}

static void cap_speed(FlightMotion *motion, const FlightModel *model) {
    if (model->max_mach <= 0) return;
    float limit = speed_limit(model, motion->altitude, motion->sound_speed);
    if (motion->speed > limit) {
        float factor = limit / motion->speed;
        motion->velocity = times(motion->velocity, factor);
        motion->vertical_speed *= factor;
        motion->speed = limit;
    }
}

FlightContact flight_step(FlightMotion *motion, const FlightModel *model, EarthFrame *earth,
                          FlightInput input, float throttle, float dt) {
    double altitude = motion->altitude;
    FlightVector radial = from_vec(earth->up);
    Air air = {motion->air_density, motion->sound_speed};
    float r = 1 / (1 + (float)altitude * (1.0f / (float)EARTH_RADIUS));
    float gravity = gravity_sea * r * r;
    float power_gain = bound(dt / model->spool_seconds, 0, 1);
    motion->power += (throttle - motion->power) * power_gain;
    float q = .5f * air.density * motion->speed * motion->speed * model->wing_area_per_mass;
    float mach = motion->speed / air.sound;
    float thrust = engine_accel(model, air, motion->speed, mach, motion->power);
    FlightVector track = motion->speed > .001f
        ? times(motion->velocity, 1 / motion->speed) : motion->attitude.forward;
    float authority = model->engine == THRUST_VECTOR ? 1 : bound(.35f + q * .095f, .35f, 1);
    if (motion->altitude_hold) {
        if (motion->grounded || input.pitch != 0) {
            motion->altitude_hold = false;
        } else {
            float max_rate = model->pitch_rate * authority;
            float rate = altitude_hold_rate(motion, model, radial, track, q, thrust, mach, gravity,
                                            r * (1.0f / (float)EARTH_RADIUS), max_rate, dt);
            input.pitch = bound(rate / max_rate, -1, 1);
        }
    }
    update_attitude(motion, model, input, radial, track, authority, dt);
    if (motion->grounded) track = ground_track(&motion->attitude, radial);
    FlightVector before = motion->grounded ? times(track, motion->speed) : motion->velocity;
    FlightVector net = forces(motion, model, thrust, mach, radial, track, q, gravity, dt);

    float normal_acceleration = 0;
    if (motion->grounded) {
        normal_acceleration = dot(net, radial);
        motion->grounded = normal_acceleration <= .05f || motion->speed < model->rotate_speed ||
                           dot(motion->attitude.forward, radial) < .045f;
    }
    if (motion->grounded) {
        float friction = (input.brake ? -.75f : -.025f) * bound(-normal_acceleration, 0, gravity * 2);
        float speed = motion->speed + (dot(net, track) + friction) * dt;
        motion->speed = speed > 0 ? speed : 0;
        motion->velocity = times(track, motion->speed);
    } else {
        motion->velocity = plus(before, times(net, dt));
        motion->speed = sqrtf(dot(motion->velocity, motion->velocity));
    }
    cap_speed(motion, model);

    Vec3 displacement = vmul(flight_vector(plus(before, motion->velocity)), .5 * dt);
    double radius = EARTH_RADIUS + altitude;
    double hit = motion->grounded ? 2 : contact_fraction(displacement, earth->up, radius, altitude - model->wheel);
    if (hit <= 1) displacement = vmul(displacement, hit);
    double end_radius = radius;
    if (displacement.x || displacement.y || displacement.z) {
        Vec3 end = vadd(vmul(earth->up, radius), displacement);
        end_radius = vlen(end);
        earth_set_up(earth, vmul(end, 1 / end_radius));
        radial = from_vec(earth->up);
    }

    if (motion->grounded) {
        motion->altitude = model->wheel;
        motion->vertical_speed = 0;
        if (motion->speed > 0) {
            follow_surface(&motion->attitude, radial);
            motion->velocity = times(ground_track(&motion->attitude, radial), motion->speed);
        }
    } else {
        motion->altitude = end_radius - EARTH_RADIUS;
        motion->vertical_speed = dot(motion->velocity, radial);
    }
    if (hit <= 1) {
        motion->altitude = model->wheel;
        motion->altitude_hold = false;
        FlightVector impact = plus(before, times(plus(motion->velocity, times(before, -1)), (float)hit));
        float nose = dot(motion->attitude.forward, radial);
        float forward = dot(impact, motion->attitude.forward);
        if (!model->gear || dot(impact, radial) < -model->max_sink || nose < -.12f || nose > .36f ||
            forward < -2 || fabsf(dot(impact, motion->attitude.right)) > 2 + .18f * forward ||
            dot(motion->attitude.up, radial) < .88f || fabsf(dot(motion->attitude.right, radial)) > .29f)
            return FLIGHT_HARD_CONTACT;

        follow_surface(&motion->attitude, radial);
        motion->grounded = true;
        motion->stalled = false;
        motion->pitch_rate = motion->roll_rate = 0;
        motion->vertical_speed = 0;
        track = ground_track(&motion->attitude, radial);
        motion->speed = bound(dot(motion->velocity, track), 0, motion->speed);
        motion->velocity = times(track, motion->speed);
    }

    if (motion->altitude != altitude) {
        air = air_at((float)motion->altitude);
        motion->air_density = air.density;
        motion->sound_speed = air.sound;
        /* Hold the Mach rating when climbing between atmosphere samples. */
        cap_speed(motion, model);
    }
    return hit <= 1 ? FLIGHT_LANDED : FLIGHT_CLEAR;
}
