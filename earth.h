#ifndef FLIGHTSIM_EARTH_H
#define FLIGHTSIM_EARTH_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define EARTH_RADIUS 6371000.0
#define EARTH_PI 3.14159265358979323846

/* level_bias passed to earth_draw: negative uses finer texture levels, positive coarser ones.
 * Distance-based texture LOD. Anything closer than EARTH_LOD_NEAR meters uses the finest texture;
 * every time the distance from the camera multiplies by EARTH_LOD_STEP, one level coarser is used. */
#define EARTH_LOD_NEAR 25000.0
#define EARTH_LOD_STEP 2.0
/* Finer quality settings never go below this many texels per pixel (1 = one texel per pixel). */
#ifndef EARTH_MAX_TEXELS_PER_PIXEL
#define EARTH_MAX_TEXELS_PER_PIXEL 1.0
#endif
/* Beyond this distance every other pixel column is repeated instead of sampled. */
#define EARTH_HALF_RES_DISTANCE 100000.0
/* How far the surface is drawn along the ground (10,000 km), on every quality setting. */
#define EARTH_DRAW_DISTANCE 10000000.0
/* Brightness of the Earth texture: colors are raised to EARTH_GAMMA (below 1 brightens, 1 is off)
 * then multiplied by EARTH_GAIN. Water detection still uses the stored colors. */
#ifndef EARTH_GAMMA
#define EARTH_GAMMA 0.70
#endif
#ifndef EARTH_GAIN
#define EARTH_GAIN 1.06
#endif

typedef struct { double x, y, z; } Vec3;
static inline Vec3 v3(double x, double y, double z) { return (Vec3){x, y, z}; }
static inline Vec3 vadd(Vec3 a, Vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 vsub(Vec3 a, Vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 vmul(Vec3 v, double s) { return v3(v.x * s, v.y * s, v.z * s); }
static inline double vdot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 vcross(Vec3 a, Vec3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline double vlen(Vec3 v) { return sqrt(vdot(v, v)); }
static inline Vec3 vnorm(Vec3 v) {
    double length = vlen(v);
    return length < 1e-9 ? v3(0, 1, 0) : vmul(v, 1.0 / length);
}

/* Local axes are east, up, and north. Globe axes use +Y at the north pole. */
typedef struct { Vec3 east, up, north; } EarthFrame;
EarthFrame earth_frame(double latitude, double longitude);
void earth_coordinates(const EarthFrame *frame, double *latitude, double *longitude);
double earth_move(EarthFrame *frame, double heading, double distance);

static inline void earth_set_up(EarthFrame *frame, Vec3 up) {
    double horizontal = sqrt(up.x * up.x + up.z * up.z);
    if (horizontal > 1e-12) frame->east = v3(-up.z / horizontal, 0, up.x / horizontal);
    else frame->east = vnorm(vsub(frame->east, vmul(up, vdot(frame->east, up))));
    frame->up = up;
    frame->north = vcross(frame->east, up);
}

static inline Vec3 earth_direction(const EarthFrame *frame, Vec3 local) {
    return vadd(vadd(vmul(frame->east, local.x), vmul(frame->up, local.y)), vmul(frame->north, local.z));
}
static inline Vec3 earth_position(const EarthFrame *frame, Vec3 local) {
    local.y += EARTH_RADIUS;
    return earth_direction(frame, local);
}
static inline Vec3 earth_local(const EarthFrame *frame, Vec3 globe) {
    Vec3 relative = vsub(globe, vmul(frame->up, EARTH_RADIUS));
    return v3(vdot(relative, frame->east), vdot(relative, frame->up), vdot(relative, frame->north));
}

typedef struct { Vec3 eye, right, up, forward; } EarthCamera;
struct Atmosphere;

enum { CITY_FOOTPRINT_VERTICES = 8, LANDMARK_PREVIEW_W = 144, LANDMARK_PREVIEW_H = 70 };
typedef struct { float x, y, z; } CityVertex;
typedef struct {
    CityVertex ground[CITY_FOOTPRINT_VERTICES], center;
    float height, radius;
    unsigned vertices;
} CityBuilding;
typedef struct {
    CityVertex center;
    float radius;
    unsigned first, count;
} CityCell;
typedef struct {
    EarthFrame frame;
    CityBuilding *buildings;
    CityCell *cells;
    unsigned cell_count;
    unsigned count;
} CityScenery;
typedef struct {
    char name[28], country[4];
    double latitude, longitude, heading;
    const uint16_t *preview;
} LandmarkInfo;

bool earth_open(const char *path);
bool earth_city_open(const char *path);
const CityScenery *earth_city_scenery(void);
bool earth_landmarks_open(const char *path);
unsigned earth_landmark_count(void);
const LandmarkInfo *earth_landmark(unsigned index);
bool earth_select_landmark(unsigned index);
void earth_close(void);
bool earth_read_error(void);
bool earth_over_water(const EarthFrame *frame);
/* stride is the distance in pixels between rows of the destination, so a smaller image can be drawn
 * into the corner of a larger buffer. atmosphere adds sun lighting and distance haze (see
 * atmosphere.h); pass NULL for the plain unlit globe with the old fixed haze. */
void earth_draw(uint16_t *pixels, int stride, int width, int height, double focal, const EarthCamera *camera,
                double draw_distance, int level_bias, uint16_t haze_color,
                const struct Atmosphere *atmosphere);

#endif
