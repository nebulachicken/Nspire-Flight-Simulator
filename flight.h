#ifndef FLIGHTSIM_FLIGHT_H
#define FLIGHTSIM_FLIGHT_H

#include "earth.h"

typedef struct { float x, y, z; } FlightVector;
typedef struct { FlightVector right, up, forward; } FlightAttitude;

typedef enum { THRUST_PROP, THRUST_JET, THRUST_BOOST, THRUST_VECTOR, THRUST_COMBINED } FlightEngine;

typedef struct {
    FlightEngine engine;
    float thrust, spool_seconds, wing_area_per_mass;
    float lift_slope, incidence, stall_sine;
    float parasitic_drag, induced_drag, wave_drag, load_limit;
    float pitch_rate, roll_rate, rotate_speed, max_mach, peak_mach_altitude;
    float wheel, max_sink;
    bool gear;
} FlightModel;

typedef struct { float pitch, roll; bool brake; } FlightInput;

typedef struct {
    FlightAttitude attitude;
    FlightVector velocity;
    double altitude, hold_altitude;
    float speed, vertical_speed, air_density, sound_speed, power;
    float pitch_rate, roll_rate, hold_trim;
    bool grounded, stalled, altitude_hold;
} FlightMotion;

typedef enum { FLIGHT_CLEAR, FLIGHT_LANDED, FLIGHT_HARD_CONTACT } FlightContact;

void flight_reset(FlightMotion *motion, const FlightModel *model, const EarthFrame *earth,
                  double altitude, float speed, double heading, float throttle, bool grounded);
void flight_toggle_altitude_hold(FlightMotion *motion);
bool flight_gear_down(const FlightMotion *motion, const FlightModel *model);
FlightContact flight_step(FlightMotion *motion, const FlightModel *model, EarthFrame *earth,
                          FlightInput input, float throttle, float dt);

static inline Vec3 flight_vector(FlightVector value) { return v3(value.x, value.y, value.z); }

#endif
