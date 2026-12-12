#include "atmosphere.h"

#include <math.h>
#include <string.h>

enum { BINS = 106, GLOW_BINS = 48, HAZE_STEPS = 257, DISPLAY_STEPS = 1024 };
#define SIN_MIN (-0.3125)   /* about -18 degrees, below which it is full night */
#define SIN_SCALE 80.0      /* bins per unit of sine */
#define DEGREES (EARTH_PI / 180)
#define HAZE_LENGTH 80000.0 /* meters of sea-level air that cut visibility to about 63% */
#define SCALE_HEIGHT 8000.0
#define GROUND_FLOOR 0.21   /* ground brightness at night, relative to full daylight */

/* Optical depth of the whole atmosphere straight up (red, green, blue): Rayleigh scattering plus a
 * little ozone and aerosol. */
static const double TAU[3] = {0.05, 0.11, 0.26};

static AtmosphereColor horizon[BINS][GLOW_BINS], zenith[BINS], sun_disc[BINS];
static float object_light[BINS][3];
static AtmosphereLight light[BINS];
static bool full_day[BINS];
static uint16_t haze_curve[HAZE_STEPS];
static uint8_t display_table[DISPLAY_STEPS];
static bool ready;

/* Screen-anchored Bayer thresholds, halfway between successive sixteenths. */
const uint8_t atmosphere_dither[4][4] = {
    {  8, 136,  40, 168}, {200,  72, 232, 104},
    { 56, 184,  24, 152}, {248, 120, 216,  88}
};

static double clamp01(double x) { return x < 0 ? 0 : x > 1 ? 1 : x; }

/* Kasten-Young relative air mass: about 1 overhead and 38 on the horizon. */
static double air_mass(double elevation_degrees) {
    if (elevation_degrees < -2) elevation_degrees = -2;
    return 1.0 / (sin(elevation_degrees * DEGREES) + 0.50572 * pow(elevation_degrees + 6.07995, -1.6364));
}

static void transmittance(double elevation_degrees, double t[3]) {
    double mass = air_mass(elevation_degrees);
    for (int i = 0; i < 3; i++) t[i] = exp(-TAU[i] * mass);
}

/* Relative brightness of the scattered skylight; fades quickly once the sun is below the horizon. */
static double sky_brightness(double e) {
    return e >= 0 ? 0.06 + 0.94 * (1 - exp(-e / 14)) : 0.06 * exp(e / 4.5);
}

/* Linear light to an 8-bit display value, x^0.55. The table is indexed by sqrt(x) so dark values keep
 * their precision, and it avoids thousands of pow() calls while the tables are built. */
static int display(double linear) {
    return display_table[(int)(sqrt(clamp01(linear)) * (DISPLAY_STEPS - 1) + .5)];
}

static double smoothstep(double edge0, double edge1, double x) {
    double t = clamp01((x - edge0) / (edge1 - edge0));
    return t * t * (3 - 2 * t);
}

void atmosphere_init(void) {
    if (ready) return;
    ready = true;
    for (int i = 0; i < DISPLAY_STEPS; i++)
        display_table[i] = (uint8_t)(pow(i / (DISPLAY_STEPS - 1.0), 1.1) * 255 + .5);
    for (int bin = 0; bin < BINS; bin++) {
        double s = bin == BINS - 1 ? 1.0 : SIN_MIN + bin / SIN_SCALE;
        double e = asin(s) / DEGREES;
        double t[3];
        transmittance(e, t);
        double b = sky_brightness(e);

        /* Sky: pale blue at the horizon, deep blue overhead, scaled by how much light the air receives. */
        static const double horizon_base[3] = {0.48, 0.64, 0.82}, zenith_base[3] = {0.04, 0.19, 0.62};
        static const double night_horizon[3] = {0.004, 0.006, 0.016}, night_zenith[3] = {0.002, 0.003, 0.010};
        static const double pink[3] = {0.9, 0.45, 0.45};
        double belt = 0.35 * exp(-pow((e + 1) / 4, 2));  /* pink band opposite the sunset */
        /* Toward the sun the horizon takes the color the sunlight has after its long path (orange,
         * then red), strongest when the sun is within a few degrees of the horizon. */
        double strongest = fmax(t[0], fmax(t[1], t[2]));
        double intensity = 0.9 * exp(-pow(e / (e >= 0 ? 12 : 6), 2));
        double away[3], toward[3];
        uint8_t zenith_rgb[3], sun_rgb[3];
        for (int i = 0; i < 3; i++) {
            double base = horizon_base[i] * b + night_horizon[i];
            away[i] = base + belt * pink[i];
            toward[i] = base + belt * 0.4 * pink[i] + pow(t[i] / strongest, 0.8) * intensity;
            zenith_rgb[i] = (uint8_t)display(zenith_base[i] * b + night_zenith[i]);
        }
        zenith[bin] = (AtmosphereColor){zenith_rgb[0], zenith_rgb[1], zenith_rgb[2]};
        for (int g = 0; g < GLOW_BINS; g++) {
            double weight = pow(g / (GLOW_BINS - 1.0), 2), mixed[3];
            for (int i = 0; i < 3; i++) mixed[i] = away[i] * (1 - weight) + toward[i] * weight;
            horizon[bin][g] = (AtmosphereColor){display(mixed[0]), display(mixed[1]), display(mixed[2])};
        }

        /* Sun disc: its color is the transmittance, normalized so the strongest channel is full. */
        for (int i = 0; i < 3; i++) sun_rgb[i] = (uint8_t)(pow(t[i] / strongest, 0.6) * 255 + .5);
        sun_disc[bin] = (AtmosphereColor){sun_rgb[0], sun_rgb[1], sun_rgb[2]};

        /* Light on the ground, as multipliers on gamma-encoded colors. Brightness follows the sun's
         * elevation (full by about 30 degrees, dim twilight below the horizon, a faint floor at night);
         * color is warm while the sun is low and turns cool and blue as it sinks below the horizon. */
        double level = pow(clamp01((e + 8) / 40), 0.55);
        double day = GROUND_FLOOR + (1 - GROUND_FLOOR) * level;
        double cool_amount = smoothstep(0, -8, e);
        static const double cool[3] = {0.64, 0.80, 1.0};
        double multiplier[3];
        bool identity = true;
        for (int i = 0; i < 3; i++) {
            double warm = pow(t[i] / strongest, 0.35);
            double tint = warm * (1 - cool_amount) + cool[i] * cool_amount;
            multiplier[i] = clamp01(day * tint);
            if (multiplier[i] < 0.995) identity = false;
            object_light[bin][i] = (float)multiplier[i];
        }
        full_day[bin] = identity;
        for (int v = 0; v < 32; v++) {
            light[bin].r[v] = (uint16_t)(fmin(31, v * multiplier[0] + .5)) << 11;
            light[bin].b[v] = (uint16_t)(fmin(31, v * multiplier[2] + .5));
        }
        for (int v = 0; v < 64; v++) light[bin].g[v] = (uint16_t)(fmin(63, v * multiplier[1] + .5)) << 5;
    }
    for (int i = 0; i < HAZE_STEPS; i++)
        haze_curve[i] = (uint16_t)(ATMO_BLEND_ONE * (1 - exp(-i * (8.0 / (HAZE_STEPS - 1)))) + .5);
}

static int bin_for(double sun_sin) {
    int bin = (int)((sun_sin - SIN_MIN) * SIN_SCALE + .5);
    return bin < 0 ? 0 : bin >= BINS ? BINS - 1 : bin;
}

double atmosphere_haze_rate(double altitude) {
    if (altitude < 50) return 1.0 / HAZE_LENGTH;
    /* Average air density along a ray that starts at this altitude and runs down to the ground. */
    return (SCALE_HEIGHT / altitude) * (1 - exp(-altitude / SCALE_HEIGHT)) / HAZE_LENGTH;
}

unsigned atmosphere_haze_weight(double optical_depth) {
    double index = optical_depth * ((HAZE_STEPS - 1) / 8.0);
    if (index <= 0) return 0;
    if (index >= HAZE_STEPS - 1) return haze_curve[HAZE_STEPS - 1];
    int step = (int)index;
    unsigned fraction = (unsigned)((index - step) * ATMO_BLEND_ONE + .5);
    return (haze_curve[step] * (ATMO_BLEND_ONE - fraction) + haze_curve[step + 1] * fraction + 128u) >> 8;
}

static unsigned color_bin(double sun_sin, unsigned *blend) {
    double index = (sun_sin - SIN_MIN) * SIN_SCALE;
    if (index <= 0) {
        *blend = 0;
        return 0;
    }
    if (index >= BINS - 1) {
        *blend = ATMO_BLEND_ONE;
        return BINS - 2;
    }
    unsigned bin = (unsigned)index;
    *blend = (unsigned)((index - bin) * ATMO_BLEND_ONE + .5);
    return bin;
}

AtmosphereColor atmosphere_horizon_color(double sun_sin, double cos_gamma) {
    unsigned blend;
    unsigned bin = color_bin(sun_sin, &blend);
    /* A ray outside the solar glow only needs the diffuse column of the table. */
    if (cos_gamma <= 0 || cos_gamma >= 1) {
        unsigned column = cos_gamma <= 0 ? 0 : GLOW_BINS - 1;
        return atmosphere_mix(horizon[bin][column], horizon[bin + 1][column], blend);
    }
    double index = cos_gamma * (GLOW_BINS - 1);
    unsigned glow = (unsigned)index;
    if (glow == GLOW_BINS - 1) glow--;
    unsigned glow_blend = (unsigned)((index - glow) * ATMO_BLEND_ONE + .5);
    AtmosphereColor a = atmosphere_mix(horizon[bin][glow], horizon[bin][glow + 1], glow_blend);
    if (!blend) return a;
    AtmosphereColor b = atmosphere_mix(horizon[bin + 1][glow], horizon[bin + 1][glow + 1], glow_blend);
    return atmosphere_mix(a, b, blend);
}

AtmosphereColor atmosphere_zenith_color(double sun_sin) {
    unsigned blend;
    unsigned bin = color_bin(sun_sin, &blend);
    return atmosphere_mix(zenith[bin], zenith[bin + 1], blend);
}

AtmosphereColor atmosphere_sun_color(double sun_sin) {
    unsigned blend;
    unsigned bin = color_bin(sun_sin, &blend);
    return atmosphere_mix(sun_disc[bin], sun_disc[bin + 1], blend);
}

const AtmosphereLight *atmosphere_ground_light(double sun_sin) {
    int bin = bin_for(sun_sin);
    return full_day[bin] ? NULL : &light[bin];
}

void atmosphere_object_light(double sun_sin, double out[3]) {
    int bin = bin_for(sun_sin);
    for (int i = 0; i < 3; i++) out[i] = object_light[bin][i];
}
