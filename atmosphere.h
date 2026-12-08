#ifndef FLIGHTSIM_ATMOSPHERE_H
#define FLIGHTSIM_ATMOSPHERE_H

/* A cheap single-scattering model of Earth's atmosphere, built once into small tables.
 *
 * Sunlight loses blue first on its way through air (transmittance = exp(-tau * airmass), tau larger for
 * shorter wavelengths), so a low sun is orange and red. Everything the renderer needs follows from that
 * one idea: the color of the sun, the sky near the horizon, the light on the ground, and the haze that
 * fades distant terrain into the sky. Inputs are the sine of the sun's elevation (1 = overhead,
 * 0 = on the horizon, negative = below it), so no trigonometry is needed per patch or per column. */

#include "earth.h"

typedef struct Atmosphere {
    Vec3 sun;           /* unit vector from the planet's center toward the sun, in globe axes */
    double haze_rate;   /* optical depth per meter along a view ray; 0 turns haze off */
    bool dither;
} Atmosphere;

typedef struct { uint8_t r, g, b; } AtmosphereColor;
enum { ATMO_BLEND_ONE = 256, ATMO_ROUND = 127 };
extern const uint8_t atmosphere_dither[4][4];

static inline AtmosphereColor atmosphere_unpack565(uint16_t color) {
    unsigned r = color >> 11, g = (color >> 5) & 63, b = color & 31;
    return (AtmosphereColor){(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)};
}

static inline uint16_t atmosphere_pack565(AtmosphereColor color, unsigned threshold) {
    unsigned r = (color.r * 31u + threshold) / 255u;
    unsigned g = (color.g * 63u + threshold) / 255u;
    unsigned b = (color.b * 31u + threshold) / 255u;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static inline AtmosphereColor atmosphere_mix(AtmosphereColor a, AtmosphereColor b, unsigned weight) {
    unsigned inverse = ATMO_BLEND_ONE - weight;
    /* Red and blue occupy separate 16-bit lanes during the blend. */
    unsigned rb_a = ((unsigned)a.r << 16) | a.b, rb_b = ((unsigned)b.r << 16) | b.b;
    unsigned rb = rb_a * inverse + rb_b * weight + 0x00800080u;
    return (AtmosphereColor){rb >> 24, (a.g * inverse + b.g * weight + 128u) >> 8, (rb >> 8) & 255u};
}

/* Per-channel multipliers for RGB565 colors (already shifted into place). */
typedef struct { uint16_t r[32], g[64], b[32]; } AtmosphereLight;

void atmosphere_init(void);

/* Optical depth per meter for a ray starting at this altitude (thinner air higher up). */
double atmosphere_haze_rate(double altitude);
/* Haze blend weight 0..256 for an optical depth. */
unsigned atmosphere_haze_weight(double optical_depth);
/* Sky color in RGB888 before conversion to the calculator display. */
AtmosphereColor atmosphere_horizon_color(double sun_sin, double cos_gamma);
AtmosphereColor atmosphere_zenith_color(double sun_sin);
AtmosphereColor atmosphere_sun_color(double sun_sin);
/* Light on the ground as per-channel multipliers, or NULL when it is full daylight (no change). */
const AtmosphereLight *atmosphere_ground_light(double sun_sin);
/* The same light as 0..1 multipliers for objects such as the aircraft and clouds. */
void atmosphere_object_light(double sun_sin, double light[3]);

#endif
