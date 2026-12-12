/*
 * FlightSim v4 - native Ndless port of flightsim_v4.lua
 * Target: TI-Nspire CX II / CX II-T with Ndless installed.
 *
 * Flight integrates in globe coordinates. Rendering uses the aircraft's
 * local east/up/north frame over a texture-mapped spherical Earth.
 * Rendering uses the Ndless LCD blit API with a logical RGB565 framebuffer.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include <libndls.h>
#include <keys.h>
#include "airports.h"
#include "atmosphere.h"
#include "earth.h"
#include "flight.h"
#include "darkstar_mesh.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SW 320
#define SH 240
#define CX (SW / 2.0)
#define CY (SH / 2.0)
#define FOCAL 230.0
#define NEAR_Z 2.0
#define MAX_FACE 112
#define MAX_VERT 8
#define TRAIL_LEN 14
#define MAX_POLY 24

#define CLAMP(v,lo,hi) ((v)<(lo)?(lo):((v)>(hi)?(hi):(v)))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))

/* ------------------------------- vectors -------------------------------- */
static double clamp(double x,double a,double b) { return x<a?a:(x>b?b:x); }

/* ------------------------------- graphics ------------------------------- */
typedef struct { int left, top, right, bottom; } ClipRect;
static ClipRect clip = {0, 0, SW, SH};
static uint16_t framebuffer[SH][SW] __attribute__((aligned(4)));
static uint16_t draw_color;

/* Size of the 3D view. At 160x120 the world is drawn into the top-left corner of the framebuffer
 * and stretched 2x afterwards; the HUD and menus always use the full SW x SH screen. */
static int view_w = SW, view_h = SH;
static double view_cx = SW / 2.0, view_cy = SH / 2.0, view_focal = FOCAL;
#define VW view_w
#define VH view_h
#define VCX view_cx
#define VCY view_cy
#define VFOCAL view_focal

static void color(int r, int g, int b) {
    draw_color = ((CLAMP(r, 0, 255) >> 3) << 11) |
                 ((CLAMP(g, 0, 255) >> 2) << 5) | (CLAMP(b, 0, 255) >> 3);
}
static uint16_t draw_color_for(int r,int g,int b) {
    return ((CLAMP(r, 0, 255) >> 3) << 11) | ((CLAMP(g, 0, 255) >> 2) << 5) | (CLAMP(b, 0, 255) >> 3);
}
/* Blend two RGB565 colors; weight 0..16 moves from a toward b. */
static uint16_t mix565_rgb(unsigned a, unsigned b, unsigned weight) {
    unsigned inverse = 16 - weight;
    unsigned red_blue = ((a & 0xf81f) * inverse + (b & 0xf81f) * weight + 0x4008) >> 4;
    unsigned green = ((a & 0x07e0) * inverse + (b & 0x07e0) * weight + 0x100) >> 4;
    return (red_blue & 0xf81f) | (green & 0x07e0);
}
static void set_color_f(double r,double g,double b) {
    color((int)(r+0.5),(int)(g+0.5),(int)(b+0.5));
}
/* Light on objects (aircraft, clouds, runway) and the horizon color they fade into. Updated every frame
 * from the sun's elevation; full daylight leaves colors unchanged. */
static double object_light_rgb[3] = {1, 1, 1}, fog_rgb[3] = {172, 200, 225};
static void fog_color(double r,double g,double b,double t) {
    t=clamp(t,0,1);
    r*=object_light_rgb[0]; g*=object_light_rgb[1]; b*=object_light_rgb[2];
    set_color_f(r+(fog_rgb[0]-r)*t,g+(fog_rgb[1]-g)*t,b+(fog_rgb[2]-b)*t);
}
/* Callers clip the row. The right edge of a span is exclusive. */
static void fill_span(int y, int left, int right) {
    left = MAX(left, clip.left);
    right = MIN(right, clip.right);
    if (left >= right) return;
    uint16_t *pixel = &framebuffer[y][left];
    for (int x = left; x < right; x++) *pixel++ = draw_color;
}

static void fill_rect(int x, int y, int w, int h) {
    int bottom = MIN(y + h, clip.bottom);
    for (int row = MAX(y, clip.top); row < bottom; row++)
        fill_span(row, x, x + w);
}

static void draw_rect(int x, int y, int w, int h) {
    fill_rect(x, y, w + 1, 1);
    fill_rect(x, y + h, w + 1, 1);
    fill_rect(x, y + 1, 1, h - 1);
    fill_rect(x + w, y + 1, 1, h - 1);
}

static void fill_arc(double x, double y, double rx, double ry) {
    if (rx <= 0 || ry <= 0 || x + rx <= clip.left || x - rx >= clip.right) return;
    int top = MAX((int)ceil(y - ry - 0.5), clip.top);
    int bottom = MIN((int)ceil(y + ry - 0.5), clip.bottom);
    for (int row = top; row < bottom; row++) {
        double dy = (row + 0.5 - y) / ry;
        double half_width = rx * sqrt(MAX(0.0, 1.0 - dy * dy));
        fill_span(row, (int)ceil(x - half_width - 0.5), (int)ceil(x + half_width - 0.5));
    }
}

static int line_outcode(int x, int y) {
    return (x < clip.left ? 1 : x >= clip.right ? 2 : 0) |
           (y < clip.top ? 4 : y >= clip.bottom ? 8 : 0);
}

static void line2(double x1, double y1, double x2, double y2) {
    int a = (int)x1, b = (int)y1, c = (int)x2, d = (int)y2;
    for (;;) {
        int start = line_outcode(a, b), end = line_outcode(c, d);
        if (!(start | end)) break;
        if (start & end) return;
        int outside = start ? start : end;
        int x, y;
        if (outside & (4 | 8)) {
            y = outside & 4 ? clip.top : clip.bottom - 1;
            x = a + (c - a) * (y - b) / (d - b);
        } else {
            x = outside & 1 ? clip.left : clip.right - 1;
            y = b + (d - b) * (x - a) / (c - a);
        }
        if (start) {
            a = x;
            b = y;
        } else {
            c = x;
            d = y;
        }
    }

    int dx = abs(c - a), dy = -abs(d - b);
    int sx = a < c ? 1 : -1, sy = b < d ? 1 : -1;
    int error = dx + dy;
    for (;;) {
        framebuffer[b][a] = draw_color;
        if (a == c && b == d) break;
        int twice_error = 2 * error;
        if (twice_error >= dy) { error += dy; a += sx; }
        if (twice_error <= dx) { error += dx; b += sy; }
    }
}

enum { FONT_WIDTH = 6, FONT_HEIGHT = 8 };
typedef enum { FONT_NORMAL, FONT_BOLD } Font;
/* Column bitmaps from the SDK's bundled libnspireio. */
extern const char MBCharSet8x6_definition[256][FONT_WIDTH];

static int text_width(const char *s) {
    return (int)strlen(s) * FONT_WIDTH;
}

static void text_at(const char *s, int x, int y, Font font) {
    int top = MAX(y, clip.top), bottom = MIN(y + FONT_HEIGHT, clip.bottom);
    for (; *s && x < clip.right; s++, x += FONT_WIDTH) {
        const char *glyph = MBCharSet8x6_definition[(uint8_t)*s];
        for (int col = MAX(0, clip.left - x); col < FONT_WIDTH && x + col < clip.right; col++) {
            unsigned bits = (uint8_t)glyph[col];
            if (font == FONT_BOLD && col > 0) bits |= (uint8_t)glyph[col - 1];
            for (int row = top; row < bottom; row++)
                if (bits & (1u << (row - y))) framebuffer[row][x + col] = draw_color;
        }
    }
}

static void text_center(const char *s, int y, Font font) {
    text_at(s, (SW - text_width(s)) / 2, y, font);
}

typedef struct { double x,y; } Point2;
typedef struct { int top, bottom, x, step; } RasterEdge;
enum { PIXEL_UNIT = 1 << 16, HALF_PIXEL = PIXEL_UNIT / 2 };

static void raster_polygon(const Point2 *points, int count, unsigned opacity) {
    RasterEdge edges[MAX_POLY];
    int edge_count = 0, first_row = clip.bottom, last_row = clip.top;
    int ax = (int)lround(points[count - 1].x), ay = (int)lround(points[count - 1].y);
    for (int i = 0; i < count; i++) {
        int bx = (int)lround(points[i].x), by = (int)lround(points[i].y);
        int low_x = ax, low_y = ay, high_x = bx, high_y = by;
        if (ay > by) {
            low_x = bx; low_y = by;
            high_x = ax; high_y = ay;
        }
        int top = MAX(low_y, clip.top), bottom = MIN(high_y, clip.bottom);
        if (top < bottom) {
            /* Start at the center of the first visible row, using 16.16 X coordinates. */
            int step = ((high_x - low_x) * PIXEL_UNIT) / (high_y - low_y);
            int x = low_x * PIXEL_UNIT + (top - low_y) * step + step / 2;
            edges[edge_count++] = (RasterEdge){top, bottom, x, step};
            first_row = MIN(first_row, top);
            last_row = MAX(last_row, bottom);
        }
        ax = bx;
        ay = by;
    }

    for (int row = first_row; row < last_row; row++) {
        int crossings[MAX_POLY], n = 0;
        for (int i = 0; i < edge_count; i++) {
            RasterEdge *edge = &edges[i];
            if (row < edge->top || row >= edge->bottom) continue;
            int pos = n++;
            while (pos > 0 && crossings[pos - 1] > edge->x) {
                crossings[pos] = crossings[pos - 1];
                pos--;
            }
            crossings[pos] = edge->x;
            edge->x += edge->step;
        }
        for (int i = 0; i + 1 < n; i += 2) {
            /* The span includes pixel centers from the left crossing up to the right. */
            int left = (crossings[i] + HALF_PIXEL - 1) / PIXEL_UNIT;
            int right = (crossings[i + 1] + HALF_PIXEL - 1) / PIXEL_UNIT;
            if (opacity == 16) {
                fill_span(row, left, right);
            } else {
                uint16_t *line = framebuffer[row];
                int end = MIN(right, clip.right);
                for (int x = MAX(left, clip.left); x < end; x++)
                    line[x] = mix565_rgb(line[x], draw_color, opacity);
            }
        }
    }
}

static void fill_polygon(const Point2 *points, int count) {
    raster_polygon(points, count, 16);
}

/* Camera coordinates: +X right, +Y up, +Z forward. */
static Vec3 cam_pos={0.0,5.0,-80.0};
static Vec3 cam_course;
static double cam_climb,cam_dist=26;
static double cyw=1,syw=0,cpt=1,spt=0;
static Vec3 cam_linear(Vec3 p) {
    double x=p.x*cyw-p.z*syw;
    double z=p.x*syw+p.z*cyw;
    return v3(x,p.y*cpt-z*spt,p.y*spt+z*cpt);
}
static Vec3 to_camera(Vec3 world) { return cam_linear(vsub(world,cam_pos)); }
static Point2 project(Vec3 point, double limit) {
    double scale = VFOCAL / point.z;
    return (Point2){clamp(VCX + point.x * scale, -limit, limit),
                    clamp(VCY - point.y * scale, -limit, limit)};
}

/* Clip a polygon (in camera space) to one side of a plane through the camera, keeping the points where
 * nx*x + ny*y + nz*z >= 0. */
static int clip_to_plane(const Vec3 *in, int count, Vec3 *out, double nx, double ny, double nz) {
    int n = 0;
    Vec3 a = in[count - 1];
    double da = nx*a.x + ny*a.y + nz*a.z;
    for (int i = 0; i < count; i++) {
        Vec3 b = in[i];
        double db = nx*b.x + ny*b.y + nz*b.z;
        if ((da >= 0) != (db >= 0)) out[n++] = vadd(a, vmul(vsub(b, a), da / (da - db)));
        if (db >= 0) out[n++] = b;
        a = b;
        da = db;
    }
    return n;
}

/* Corners this far off the screen would be thrown out of place by a coordinate clamp, which stretches
 * long flat polygons such as runways. Those polygons are clipped to the screen first instead. */
#define EXTREME_PIXELS 1500.0

static void render_camera_polygon(const Vec3 *vertices, int count, unsigned opacity) {
    /* Input polygons have at most 16 points. Near clipping adds at most one point per crossing. */
    Vec3 clipped[MAX_POLY + 8], scratch[MAX_POLY + 8];
    int n = 0;
    bool extreme = false;
    Vec3 a = vertices[count - 1];
    for (int i = 0; i < count; i++) {
        Vec3 b = vertices[i];
        if ((a.z >= NEAR_Z) != (b.z >= NEAR_Z)) {
            double t = (NEAR_Z - a.z) / (b.z - a.z);
            Vec3 intersection = vadd(a, vmul(vsub(b, a), t));
            intersection.z = NEAR_Z;
            clipped[n++] = intersection;
        }
        if (b.z >= NEAR_Z) clipped[n++] = b;
        a = b;
    }
    if (n < 3) return;
    for (int i = 0; i < n && !extreme; i++) {
        double scale = VFOCAL / clipped[i].z;
        if (fabs(clipped[i].x * scale) > EXTREME_PIXELS || fabs(clipped[i].y * scale) > EXTREME_PIXELS) extreme = true;
    }
    if (extreme) {   /* keep only what is on screen, with a small margin, so coordinates stay small */
        const double margin = 16;
        const double planes[4][3] = {
            {-1, 0, (VW + margin - VCX) / VFOCAL},      /* right edge */
            {1, 0, (VCX + margin) / VFOCAL},            /* left edge */
            {0, -1, (VCY + margin) / VFOCAL},           /* top edge */
            {0, 1, (VH + margin - VCY) / VFOCAL},       /* bottom edge */
        };
        for (int p = 0; p < 4 && n >= 3; p++) {
            if (n > MAX_POLY) return;
            n = clip_to_plane(clipped, n, scratch, planes[p][0], planes[p][1], planes[p][2]);
            memcpy(clipped, scratch, sizeof(Vec3) * (size_t)n);
        }
        if (n < 3) return;
    }
    if (n > MAX_POLY) return;
    Point2 projected[MAX_POLY];
    for (int i = 0; i < n; i++) projected[i] = project(clipped[i], 3000);
    raster_polygon(projected, n, opacity);
}
static void fill_camera(const Vec3 *vertices, int count) {
    render_camera_polygon(vertices, count, 16);
}
static double fog_amount(double d) {
    double q=d/9500.0, x=q*sqrt(q);
    return 1.0-1.0/(1.0+x+x*x*0.5);
}
static void draw_world_quad(Vec3 a,Vec3 b,Vec3 c,Vec3 d) {
    Vec3 v[4]={to_camera(a),to_camera(b),to_camera(c),to_camera(d)};
    fill_camera(v,4);
}

/* ------------------------- aircraft and flight data --------------------- */
typedef enum { FUEL_UNTRACKED, FUEL_LIMITED, FUEL_UNLIMITED } FuelMode;
enum { PLANE_PROP, PLANE_F18, PLANE_X43, PLANE_QUASAR, PLANE_DARKSTAR, PLANE_COUNT };

typedef struct {
    const char *name,*short_name,*note;
    FlightModel flight;
    double camera,scale,tail;
    bool prop;
    FuelMode fuel_mode;
    float fuel_capacity,start_alt,airborne_speed;
} PlaneDef;
static const PlaneDef planes[PLANE_COUNT]={
    [PLANE_PROP] = {
        .name = "SPORT PROP", .short_name = "PROP", .note = "Pull up at 160 km/h to take off.",
        .flight = {
            .engine = THRUST_PROP, .thrust = 10.5f, .spool_seconds = .32f, .wing_area_per_mass = .013f,
            .lift_slope = 4.9f, .incidence = .042f, .stall_sine = .25f,
            .parasitic_drag = .033f, .induced_drag = .065f, .wave_drag = .035f, .load_limit = 6,
            .pitch_rate = .98f, .roll_rate = 1.8f, .rotate_speed = 45,
            .gear = true, .wheel = 1.5f, .max_sink = 5.5f
        },
        .camera = 26, .scale = 1, .tail = 5.2, .prop = true, .airborne_speed = 51
    },
    [PLANE_F18] = {
        .name = "F/A-18 BLUE ANGELS", .short_name = "F/A-18", .note = "Rotate at 270 km/h. Top speed Mach 1.8",
        .flight = {
            .engine = THRUST_JET, .thrust = 18, .spool_seconds = 1.35f, .wing_area_per_mass = .003f,
            .lift_slope = 5.2f, .incidence = .04f, .stall_sine = .29f,
            .parasitic_drag = .029f, .induced_drag = .085f, .wave_drag = .051f, .load_limit = 7.5f,
            .pitch_rate = 1.1f, .roll_rate = 2.5f, .rotate_speed = 75, .max_mach = 1.8f,
            .gear = true, .wheel = 1.65f, .max_sink = 7.5f
        },
        .camera = 40, .scale = 1.7, .tail = 8.9, .airborne_speed = 90
    },
    [PLANE_X43] = {
        .name = "X-43A", .short_name = "X-43A", .note = "Air-launched at 12 km. + = boost. Mach 9.6",
        .flight = {
            .engine = THRUST_BOOST, .thrust = 35, .spool_seconds = .7f, .wing_area_per_mass = .0058f,
            .lift_slope = 4.3f, .incidence = .014f, .stall_sine = .27f,
            .parasitic_drag = .045f, .induced_drag = .10f, .wave_drag = .070f, .load_limit = 5,
            .pitch_rate = .55f, .roll_rate = 1.4f, .max_mach = 9.6f, .wheel = .3f
        },
        .camera = 11, .scale = .4, .tail = 1.9, .fuel_mode = FUEL_LIMITED, .fuel_capacity = 110,
        .start_alt = 12000, .airborne_speed = 240
    },
    [PLANE_QUASAR] = {
        .name = "QUASAR", .short_name = "QUASAR", .note = "Top speed Mach 3771. Infinite fuel.",
        .flight = {
            .engine = THRUST_VECTOR, .thrust = 240000, .spool_seconds = .55f,
            .pitch_rate = .16f, .roll_rate = .95f, .max_mach = 3771, .wheel = .7f
        },
        .camera = 41, .scale = 1, .tail = 8, .fuel_mode = FUEL_UNLIMITED,
        .start_alt = 120000, .airborne_speed = 1800
    },
    [PLANE_DARKSTAR] = {
        .name = "SR-72 DARKSTAR", .short_name = "DARKSTAR", .note = "Mach 10 at 50 km. 3 h of fuel.",
        .flight = {
            .engine = THRUST_COMBINED, .thrust = 27, .spool_seconds = 1.55f, .wing_area_per_mass = .0046f,
            .lift_slope = 4.7f, .incidence = .028f, .stall_sine = .26f,
            .parasitic_drag = .028f, .induced_drag = .073f, .wave_drag = .047f, .load_limit = 5.5f,
            .pitch_rate = .65f, .roll_rate = 1.45f, .rotate_speed = 79, .max_mach = 10,
            .peak_mach_altitude = 50000, .gear = true, .wheel = 2.36f, .max_sink = 6
        },
        .camera = 52, .scale = 1.45, .tail = 14.3, .fuel_mode = FUEL_LIMITED,
        .fuel_capacity = 3 * 60 * 60, .airborne_speed = 110
    }
};
static FlightMotion motion;
static FlightInput flight_input;
static struct { float throttle; double fuel; } player;

/* Graphics settings change texture detail only: level_offset is how many mip levels every patch moves
 * (negative = finer, positive = coarser). Draw distance is EARTH_DRAW_DISTANCE on all of them. */
typedef struct { const char *name; int level_offset; bool clouds; } Quality;
static const Quality qualities[] = {
    {"LOW",    +1, false},
    {"MED",     0, true},
    {"HIGH",   -1, true},
    {"ULTRA",  -2, true}
};
enum { DEFAULT_QUALITY = 1 };
enum { QUALITY_COUNT = sizeof(qualities) / sizeof(qualities[0]) };

typedef struct { double latitude, longitude, altitude, heading; } SpawnPoint;  /* degrees; altitude in meters */
/* A zero altitude selects the original training start at this runway. */
static const SpawnPoint training_spawn = {34.9054, -117.8847, 0, 0};
static SpawnPoint spawn;
static EarthFrame aircraft, runway;

/* ------------------------------ time of day ---------------------------- */
/* The selected time is solar time at the aircraft. As it changes longitude, its local time changes. */
enum { HOURS_PER_DAY = 24, MINUTES_PER_HOUR = 60, MINUTES_PER_DAY = HOURS_PER_DAY * MINUTES_PER_HOUR };
static const double day_seconds = MINUTES_PER_DAY * 60.0;
static int fixed_solar_minutes = MINUTES_PER_DAY / 2;
static bool time_cycle, atmosphere_haze = true, atmosphere_dithering;
static double sun_longitude, sun_declination = 0.2;
static Atmosphere frame_atmosphere;

static void set_local_solar_time(int minutes) {
    double latitude, longitude;
    earth_coordinates(&aircraft, &latitude, &longitude);
    sun_longitude = longitude + (MINUTES_PER_DAY / 2 - minutes) * (2 * EARTH_PI / MINUTES_PER_DAY);
    if (sun_longitude > EARTH_PI) sun_longitude -= 2 * EARTH_PI;
    if (sun_longitude < -EARTH_PI) sun_longitude += 2 * EARTH_PI;
}

static Vec3 sun_direction(void) {
    double flat = cos(sun_declination);
    return v3(flat * cos(sun_longitude), sin(sun_declination), flat * sin(sun_longitude));
}

static int local_solar_minutes(void) {
    double latitude, longitude;
    earth_coordinates(&aircraft, &latitude, &longitude);
    double minutes = MINUTES_PER_DAY / 2.0 + (longitude - sun_longitude) * (MINUTES_PER_DAY / (2 * EARTH_PI));
    int whole_minute = (int)floor(minutes + 1e-7);
    return (whole_minute + MINUTES_PER_DAY) % MINUTES_PER_DAY;
}

/* ----------------------------- airports and route ----------------------- */
/* Airports come from airports.tns (see make_airports.py). The route is two airport indices picked in
 * Plan Route; while both are set, flight shows a marker and the distance to the destination. */
static bool airports_loaded;
static int route_from = -1, route_to = -1;
static bool route_changed;  /* the origin was picked or changed, so Play starts the flight there */
#define ROUTE_ACTIVE (route_from >= 0 && route_to >= 0)

static Vec3 airport_unit(const AirportInfo *airport) {
    double flat = cos(airport->latitude);
    return v3(flat * cos(airport->longitude), sin(airport->latitude), flat * sin(airport->longitude));
}

/* Refresh everything that depends on where the sun is, once per frame before drawing. */
static void prepare_atmosphere(void) {
    atmosphere_init();
    frame_atmosphere.sun = sun_direction();
    frame_atmosphere.haze_rate = atmosphere_haze ? atmosphere_haze_rate(MAX(0, cam_pos.y)) : 0;
    frame_atmosphere.dither = atmosphere_dithering;
    Vec3 up = vnorm(earth_position(&aircraft, cam_pos));
    double sun_sin = vdot(frame_atmosphere.sun, up);
    double light[3];
    atmosphere_object_light(sun_sin, light);
    for (int i = 0; i < 3; i++) object_light_rgb[i] = MAX(light[i], 0.3);  /* the aircraft stays visible at night */
    AtmosphereColor horizon = atmosphere_horizon_color(sun_sin, 0.3);
    fog_rgb[0] = horizon.r;
    fog_rgb[1] = horizon.g;
    fog_rgb[2] = horizon.b;
}
enum { SPAWN_FIELDS = 3, SPAWN_FIELD_SIZE = 16 };
static struct {
    bool active, replace;
    int field;
    char input[SPAWN_FIELDS][SPAWN_FIELD_SIZE];
    const char *error;
} spawn_editor;

static int current_plane=PLANE_PROP, quality=DEFAULT_QUALITY, camera_distance=0;
static int crashed=0,paused=0,show_help=1;
static bool inverted, mouse_control, free_look_active, flight_arrows_locked;
static bool free_look_dragging;
static uint16_t free_look_last_x, free_look_last_y;
static double free_look_yaw, free_look_pitch;
static float touchpad_x_scale, touchpad_y_scale;
static unsigned int frame_no;
static const double camera_multipliers[3]={1.0,1.7,.6};
static double prop_angle=0,trail_clock=0;
static Vec3 trail[TRAIL_LEN]; static int trail_count=0;
static char crash_message[48]="";
static Vec3 plane_right, plane_up, plane_forward;

static Vec3 local_axis(FlightVector axis) {
    Vec3 world = flight_vector(axis);
    return v3(vdot(world, aircraft.east), vdot(world, aircraft.up), vdot(world, aircraft.north));
}

static double nose_bearing(Vec3 nose) {
    return nose.x * nose.x + nose.z * nose.z > .01 ? atan2(nose.x, nose.z) : atan2(syw, cyw);
}

static void update_view(double dt, bool snap) {
    plane_right = local_axis(motion.attitude.right);
    plane_up = local_axis(motion.attitude.up);
    plane_forward = local_axis(motion.attitude.forward);
    double nose_east = plane_forward.x, nose_north = plane_forward.z;
    double horizontal = nose_east * nose_east + nose_north * nose_north;
    double east = snap ? nose_east : vdot(cam_course, aircraft.east);
    double north = snap ? nose_north : vdot(cam_course, aircraft.north);
    /* Keep the previous bearing close to vertical, and pan gradually after a loop. */
    if (!snap && horizontal > .04) {
        double side = (north * nose_east - east * nose_north) / sqrt(horizontal);
        double along = north * nose_north + east * nose_east;
        if (along < 0 && fabs(side) < .55) side = copysign(.55, side);
        double turn = side * MIN(1, 5 * dt);
        double next_east = east + north * turn;
        north -= east * turn;
        east = next_east;
    }
    double length = sqrt(east * east + north * north);
    if (length > .001) {
        double reciprocal = 1 / length;
        syw = east * reciprocal;
        cyw = north * reciprocal;
    } else {
        syw = 0;
        cyw = 1;
    }
    cam_course = earth_direction(&aircraft, v3(syw, 0, cyw));

    double climb = clamp(plane_forward.y, -.88, .88);
    cam_climb += (climb - cam_climb) * (snap ? 1 : MIN(1, 3 * dt));
    double back = cam_dist * sqrt(1 - cam_climb * cam_climb);
    cam_pos = v3(-syw * back, MAX(motion.altitude + cam_dist * (.30 - cam_climb), 3), -cyw * back);
    double rise = motion.altitude - cam_pos.y;
    double reciprocal = 1 / sqrt(back * back + rise * rise);
    cpt = back * reciprocal;
    spt = rise * reciprocal;

    /* Free look rotates the view independently of the aircraft and chase-camera position. */
    if (free_look_active) {
        double yaw_cos = cos(free_look_yaw), yaw_sin = sin(free_look_yaw);
        double base_syw = syw, base_cyw = cyw;
        syw = base_syw * yaw_cos + base_cyw * yaw_sin;
        cyw = base_cyw * yaw_cos - base_syw * yaw_sin;
        double pitch = atan2(spt, cpt) + free_look_pitch;
        cpt = cos(pitch);
        spt = sin(pitch);
    }
}

static void reset_game(void) {
    const PlaneDef *pl = &planes[current_plane];
    aircraft = earth_frame(spawn.latitude * EARTH_PI / 180, spawn.longitude * EARTH_PI / 180);
    if (!time_cycle) set_local_solar_time(fixed_solar_minutes);
    bool custom_altitude = spawn.altitude > 0;
    bool grounded = pl->flight.gear && !custom_altitude;
    double altitude = custom_altitude ? spawn.altitude : grounded ? pl->flight.wheel : pl->start_alt;
    player.throttle = custom_altitude ? .5f : 0;
    player.fuel = pl->fuel_capacity;
    flight_reset(&motion, &pl->flight, &aircraft, altitude, grounded ? 0 : pl->airborne_speed,
                 spawn.heading * EARTH_PI / 180, player.throttle, grounded);
    cam_dist = pl->camera * camera_multipliers[camera_distance];
    crashed = paused = 0;
    show_help = !custom_altitude;
    crash_message[0] = '\0';
    trail_count = 0;
    trail_clock = 0;
    free_look_dragging = false;
    free_look_yaw = free_look_pitch = 0;
    update_view(0, true);
}
static void crash_game(const char *msg) {
    crashed=1;snprintf(crash_message,sizeof(crash_message),"%s",msg);
    motion.altitude_hold = false;
    motion.velocity = (FlightVector){0};
    motion.speed = motion.vertical_speed = motion.power = 0;
}

/* ------------------------------ physics -------------------------------- */
static void drop_oldest_trail_point(void) {
    if (trail_count > 0) {
        trail_count--;
        memmove(trail, trail + 1, (size_t)trail_count * sizeof(trail[0]));
    }
}

static void physics_step(float dt) {
    const PlaneDef *pl = &planes[current_plane];
    float throttle = player.throttle;
    if (pl->fuel_mode == FUEL_LIMITED) {
        double burned = (double)throttle * dt;
        if (player.fuel <= 0) {
            throttle = 0;
            motion.power = 0;
        } else if (burned > player.fuel) {
            throttle = (float)(player.fuel / dt);
            player.fuel = 0;
        } else {
            player.fuel -= burned;
        }
    }
    FlightContact contact = flight_step(&motion, &pl->flight, &aircraft, flight_input, throttle, dt);
    if ((contact != FLIGHT_CLEAR || (motion.grounded && motion.speed > 1)) &&
        earth_over_water(&aircraft)) {
        crash_game("Crashed into the water!");
        return;
    }
    if (contact == FLIGHT_HARD_CONTACT) {
        crash_game("CRASHED into the ground!");
        return;
    }
    if (pl->prop) {
        prop_angle += dt * (8 + motion.power * 70);
        if (prop_angle > 2 * EARTH_PI) prop_angle -= 2 * EARTH_PI;
    }
    trail_clock+=dt;
    if(trail_clock>.07) {
        trail_clock=0;
        if(motion.altitude>pl->flight.wheel+3 && motion.speed>20) {
            Vec3 tail = vmul(flight_vector(motion.attitude.forward), -pl->tail);
            if (trail_count == TRAIL_LEN) drop_oldest_trail_point();
            trail[trail_count++] = vadd(vmul(aircraft.up, EARTH_RADIUS + motion.altitude), tail);
        } else {
            drop_oldest_trail_point();
        }
    }
}
static void update_game(double dt) {
    if (time_cycle && !paused) {
        sun_longitude -= 2 * EARTH_PI * dt / day_seconds;
        if (sun_longitude < -EARTH_PI) sun_longitude += 2 * EARTH_PI;
    }
    if (!crashed && !paused) physics_step((float)dt);
}

/* ------------------------------ globe view ----------------------------- */
/* The sky is shaded against the planet's real horizon. The horizon is the circle of rays that just
 * graze the globe (angle below level = acos(R/r)); on screen it is a conic, so it bows with the planet
 * and becomes the full round limb from orbit. The atmosphere is a gradient hugging that curve. */
/* ---------------------- sky, sun and stars ----------------------------- */
/* The sky is shaded against the planet's real horizon. The horizon is the circle of rays that just
 * graze the globe (angle below level = acos(R/r)); on screen it is a conic, so it bows with the planet
 * and becomes the full round limb from orbit. The atmosphere is a gradient hugging that curve, colored
 * by the scattering model in atmosphere.c: the horizon takes the color of the sunlight (blue by day,
 * orange and red near sunset) and the sky overhead fades to the dark of space with altitude. */
enum { SKY_STEPS = 129, STAR_COUNT = 150, SUN_STEPS = 1024 };
#define ATMOSPHERE_HEIGHT 100000.0

static uint16_t sky_weight[SKY_STEPS], sun_core[SUN_STEPS];
static uint8_t sun_halo[SUN_STEPS];
static Vec3 star_dirs[STAR_COUNT];     /* fixed in space, so they turn with the planet's rotation */
static uint8_t star_brightness[STAR_COUNT];
static bool sky_ready;

static void init_sky(void) {
    sky_ready = true;
    for (int i = 0; i < SKY_STEPS; i++)
        sky_weight[i] = (uint16_t)(pow(i / (SKY_STEPS - 1.0), .7) * ATMO_BLEND_ONE + .5);
    for (int i = 0; i < SUN_STEPS; i++) {
        double radius = sqrt(i / (SUN_STEPS - 1.0));
        double edge = clamp((radius - .066) / .075, 0, 1);
        double wide = 1 - radius, inner = MAX(0, 1 - radius * 3.2);
        sun_core[i] = (uint16_t)((1 - edge * edge * (3 - 2 * edge)) * ATMO_BLEND_ONE + .5);
        sun_halo[i] = (uint8_t)(44 * wide * wide * wide + 36 * inner * inner + .5);
    }
    unsigned seed = 20250611u;
    double values[3];
    for (int i = 0; i < STAR_COUNT; i++) {
        for (int j = 0; j < 3; j++) {
            seed = seed * 1664525u + 1013904223u;
            values[j] = (seed >> 8) / 16777216.0;
        }
        double y = 2 * values[0] - 1, ring = sqrt(1 - y * y), phi = 2 * EARTH_PI * values[1];
        star_dirs[i] = v3(ring * cos(phi), y, ring * sin(phi));
        star_brightness[i] = (uint8_t)(110 + 145 * values[2] * values[2]);
    }
}

/* Horizon color along a screen direction (dx, dy). Seen from altitude the horizon is a circle on the
 * planet, so its sun elevation differs from the camera's: sin(e) = (sun.up + s * sun.d) / c, where s
 * and c are the sine and cosine of the horizon's dip angle. */
static AtmosphereColor limb_color(double dx, double dy, const Vec3 *sun_cam, double sun_up, double c, double s) {
    double toward = (sun_cam->x*dx + sun_cam->y*dy + sun_cam->z) / sqrt(1 + dx*dx + dy*dy);
    double elevation = clamp((sun_up + s*toward) / c, -1, 1);
    return atmosphere_horizon_color(elevation, toward);
}

static void draw_sun(Vec3 sun, double elevation, double dip) {
    double above_limb = elevation + dip;
    if (sun.z <= .05 || above_limb <= -.025) return;
    double x = VCX + VFOCAL * sun.x / sun.z, y = VCY - VFOCAL * sun.y / sun.z;
    double radius = (28 + 8 * (1 - clamp(elevation * 5, 0, 1))) * VFOCAL / FOCAL;
    if (x + radius < 0 || x - radius >= VW || y + radius < 0 || y - radius >= VH) return;

    unsigned core_fade = (unsigned)(clamp((above_limb + .009) / .018, 0, 1) * ATMO_BLEND_ONE + .5);
    unsigned halo_fade = (unsigned)(clamp((above_limb + .025) / .06, 0, 1) * ATMO_BLEND_ONE + .5);
    AtmosphereColor glow = atmosphere_sun_color(elevation);
    AtmosphereColor core = atmosphere_mix(glow, (AtmosphereColor){255, 251, 238}, 92);
    int cx = (int)floor(x * 16 + .5), cy = (int)floor(y * 16 + .5), extent = (int)(radius * 16 + .5);
    unsigned radius_squared = extent * extent;
    unsigned profile_scale = (SUN_STEPS << 16) / radius_squared;
    int left = MAX(0, (int)floor(x - radius)), right = MIN(VW, (int)ceil(x + radius));
    int top = MAX(0, (int)floor(y - radius)), bottom = MIN(VH, (int)ceil(y + radius));
    for (int row = top; row < bottom; row++) {
        int dy = row * 16 + 8 - cy;
        const uint8_t *thresholds = atmosphere_dithering ? atmosphere_dither[row & 3] : NULL;
        for (int col = left; col < right; col++) {
            int dx = col * 16 + 8 - cx;
            unsigned squared = dx * dx + dy * dy;
            if (squared >= radius_squared) continue;
            unsigned index = (squared * profile_scale) >> 16;
            unsigned halo_weight = (sun_halo[index] * halo_fade + 128) >> 8;
            unsigned core_weight = (sun_core[index] * core_fade + 128) >> 8;
            if (!(halo_weight | core_weight)) continue;
            AtmosphereColor sky = atmosphere_unpack565(framebuffer[row][col]);
            sky = atmosphere_mix(sky, glow, halo_weight);
            sky = atmosphere_mix(sky, core, core_weight);
            framebuffer[row][col] = atmosphere_pack565(sky, thresholds ? thresholds[col & 3] : ATMO_ROUND);
        }
    }
}

static void draw_background(void) {
    if(!sky_ready) init_sky();
    double ua=clamp(cam_pos.y/38000,0,1);

    /* Camera axes and the local vertical, all in the aircraft's east/up/north coordinates. */
    Vec3 eye=v3(cam_pos.x,EARTH_RADIUS+cam_pos.y,cam_pos.z);
    double r=vlen(eye), rise=r-EARTH_RADIUS;
    if(rise<1) rise=1;
    double s2=rise*(r+EARTH_RADIUS)/(r*r), s=sqrt(s2), c=sqrt(MAX(1e-12,1-s2));
    Vec3 up_world=vmul(eye,1/r);
    Vec3 axis_r=v3(cyw,0,-syw), axis_u=v3(-syw*spt,cpt,-cyw*spt), axis_f=v3(syw*cpt,spt,cyw*cpt);
    double ux=vdot(up_world,axis_r), uy=vdot(up_world,axis_u), uz=vdot(up_world,axis_f);

    /* Where the sun is, in the aircraft's frame and the camera's. */
    Vec3 sun=frame_atmosphere.sun;
    Vec3 sun_local=v3(vdot(sun,aircraft.east),vdot(sun,aircraft.up),vdot(sun,aircraft.north));
    Vec3 sun_cam=v3(vdot(sun_local,axis_r),vdot(sun_local,axis_u),vdot(sun_local,axis_f));
    double sun_up=vdot(sun_local,up_world);

    /* Sky overhead: scattered blue by day, dark at night, and black space as altitude grows. */
    AtmosphereColor zenith = atmosphere_mix(atmosphere_zenith_color(sun_up), (AtmosphereColor){3,4,12},
                                           (unsigned)(ua * ATMO_BLEND_ONE + .5));
    uint16_t zenith_pixels[4][4];
    for (int x = 0; x < 4; x++) {
        for (int y = 0; y < 4; y++) {
            unsigned threshold = atmosphere_dithering ? atmosphere_dither[y][x] : ATMO_ROUND;
            zenith_pixels[x][y] = atmosphere_pack565(zenith, threshold);
        }
    }

    /* Color behind the globe: the horizon haze, written two pixels at a time. */
    {
        uint32_t pair=(uint32_t)atmosphere_pack565(atmosphere_horizon_color(sun_up,.3), ATMO_ROUND)*0x10001u;
        for(int y=0;y<VH;y++) {
            uint32_t *words=(uint32_t *)&framebuffer[y][0];
            for(int i=0;i<VW/2;i++) words[i]=pair;
        }
    }

    /* Atmosphere depth in screen units (tan of angle). Near the ground it is the old fixed gradient;
     * above 10 km it narrows to the true angular gap between the planet and the top of the atmosphere. */
    double tan_planet=sqrt(fmax(0,r*r-EARTH_RADIUS*EARTH_RADIUS))/EARTH_RADIUS;
    double shell=EARTH_RADIUS+ATMOSPHERE_HEIGHT, tan_shell=r>shell?sqrt(r*r-shell*shell)/shell:0;
    double w=clamp((rise-10000)/90000,0,1);
    double depth=MAX(.02,.9*(1-w)+w*(tan_planet-tan_shell));
    int fade_pixels = (int)ceil(depth * VFOCAL);
    int slope=(int)((SKY_STEPS-1)*4096.0/(depth*VFOCAL));

    for(int x=0;x<VW;x++) {
        const uint16_t *zenith_column = zenith_pixels[x & 3];
        double dx=(x+.5-VCX)/VFOCAL;
        double a=ux*dx+uz, A=uy*uy-s2, B=2*a*uy;
        /* Discriminant of A*dy^2 + B*dy + C = 0, expanded so it stays accurate when s2 is tiny. */
        double disc=4*s2*(uy*uy*(1+dx*dx)+a*a-s2*(1+dx*dx));
        double edge[2]; int n=0;
        if(disc>=0) {
            double C=a*a-s2*(1+dx*dx), root=sqrt(disc);
            double cand[2]; int m=0;
            if(fabs(A)<1e-12) {
                if(fabs(B)>1e-12) cand[m++]=-C/B;
            } else {
                double q=-.5*(B+(B<0?-root:root));
                if(fabs(q)>1e-18) { cand[m++]=q/A; cand[m++]=C/q; }
                else { cand[m++]=-B/(2*A); }
            }
            for(int i=0;i<m;i++) {
                /* Keep the true horizon branch; the squared equation also admits the mirrored cone. */
                if(fabs(cand[i])<50 && a+uy*cand[i]<0) edge[n++]=cand[i];
            }
            if(n==2&&edge[0]>edge[1]) { double t=edge[0]; edge[0]=edge[1]; edge[1]=t; }
        }
        /* Split the column at the horizon crossings (in dy, bottom to top) and shade sky segments. */
        for(int seg=0;seg<=n;seg++) {
            double lo=seg>0?edge[seg-1]:-1e9, hi=seg<n?edge[seg]:1e9;
            double probe=n==0?0:(seg==0?edge[0]-1:(seg==n?edge[n-1]+1:(edge[seg-1]+edge[seg])*.5));
            if(a+uy*probe+s*sqrt(1+dx*dx+probe*probe)<0) continue;  /* This part shows the planet. */
            /* Color ramp for this stretch of sky: horizon color at the limb, zenith color above. */
            AtmosphereColor horizon_color = zenith;
            if(hi<1e8||lo>-1e8) horizon_color=limb_color(dx,seg>0?lo:hi,&sun_cam,sun_up,c,s);
            int top=0, bottom=VH, top_edge=-fade_pixels, bottom_edge=VH+fade_pixels;
            if(hi<1e8) { top_edge=(int)floor(VCY-hi*VFOCAL+.5); top=MAX(0,top_edge); }
            if(lo>-1e8) { bottom_edge=(int)floor(VCY-lo*VFOCAL+.5); bottom=MIN(VH,bottom_edge); }
            for(int y=top;y<bottom;y++) {
                int off = MIN(y - top_edge, bottom_edge - y);
                if (off >= fade_pixels) {
                    framebuffer[y][x] = zenith_column[y & 3];
                    continue;
                }
                unsigned index = (unsigned)(off * slope) >> 12;
                AtmosphereColor sky = atmosphere_mix(horizon_color, zenith, sky_weight[MIN(index,SKY_STEPS-1)]);
                unsigned threshold = atmosphere_dithering ? atmosphere_dither[y & 3][x & 3] : ATMO_ROUND;
                framebuffer[y][x] = atmosphere_pack565(sky, threshold);
            }
        }
    }

    /* Stars: fixed in space, so they swing with the planet's turn. Only drawn where the sky is dark. */
    {
        double turn_cos=cos(sun_longitude), turn_sin=sin(sun_longitude);
        for(int i=0;i<STAR_COUNT;i++) {
            Vec3 d=star_dirs[i];
            Vec3 planet=v3(d.x*turn_cos-d.z*turn_sin,d.y,d.x*turn_sin+d.z*turn_cos);
            Vec3 local=v3(vdot(planet,aircraft.east),vdot(planet,aircraft.up),vdot(planet,aircraft.north));
            double z=vdot(local,axis_f);
            if(z<.05) continue;
            int sx=(int)(VCX+VFOCAL*vdot(local,axis_r)/z), sy=(int)(VCY-VFOCAL*vdot(local,axis_u)/z);
            if(sx<0||sx>=VW||sy<0||sy>=VH) continue;
            if(((framebuffer[sy][sx]>>5)&63)>22) continue;  /* too bright a sky for stars */
            int v=star_brightness[i];
            framebuffer[sy][sx]=draw_color_for(v,v,v*15/16);
        }
    }

    draw_sun(sun_cam, sun_up, s);
}

static EarthCamera flight_camera(void) {
    return (EarthCamera){
        .eye = earth_position(&aircraft, cam_pos),
        .right = earth_direction(&aircraft, v3(cyw, 0, -syw)),
        .up = earth_direction(&aircraft, v3(-syw*spt, cpt, -cyw*spt)),
        .forward = earth_direction(&aircraft, v3(syw*cpt, spt, cyw*cpt))
    };
}

static void draw_globe(const EarthCamera *camera) {
    const Quality *settings = &qualities[quality];
    color(172,200,225);
    earth_draw(&framebuffer[0][0], SW, VW, VH, VFOCAL, camera, EARTH_DRAW_DISTANCE, settings->level_offset, draw_color,
               &frame_atmosphere);
}

static Vec3 camera_direction(const EarthCamera *camera, Vec3 direction) {
    return v3(vdot(camera->right, direction), vdot(camera->up, direction), vdot(camera->forward, direction));
}

static void draw_city_building(const CityBuilding *building, const EarthFrame *axes, Vec3 eye, double distance) {
    Vec3 ground[CITY_FOOTPRINT_VERTICES], roof[CITY_FOOTPRINT_VERTICES];
    for (unsigned i = 0; i < building->vertices; i++) {
        const CityVertex p = building->ground[i];
        ground[i] = earth_direction(axes, vsub(v3(p.x, p.y, p.z), eye));
        roof[i] = vadd(ground[i], vmul(axes->up, building->height));
    }
    double fog = fog_amount(distance);
    for (unsigned i = 0; i < building->vertices; i++) {
        unsigned next = (i + 1) % building->vertices;
        const CityVertex a = building->ground[i], b = building->ground[next];
        double dx = b.x - a.x, dz = b.z - a.z;
        /* Footprints run counterclockwise in east/north coordinates. Keep walls facing the eye. */
        if (dz * (eye.x - a.x) - dx * (eye.z - a.z) <= 0) continue;
        double shade = fabs(dz) > fabs(dx) ? .92 : .72;
        fog_color(153 * shade, 156 * shade, 163 * shade, fog);
        Vec3 wall[4] = {ground[i], ground[next], roof[next], roof[i]};
        fill_camera(wall, 4);
    }
    if (eye.y > building->center.y + building->height * .5) {
        fog_color(111, 117, 123, fog);
        fill_camera(roof, (int)building->vertices);
    }
}

static bool city_in_view(Vec3 center, double radius, double w, double h, double edge_padding) {
    double margin = edge_padding * radius;
    return center.z + radius >= NEAR_Z && fabs(center.x) <= w * center.z + margin &&
           fabs(center.y) <= h * center.z + margin;
}

static void draw_city(const EarthCamera *camera) {
    const CityScenery *scene = earth_city_scenery();
    if (!scene || cam_pos.y > 14000) return;
    Vec3 eye = earth_local(&scene->frame, camera->eye);
    if (fabs(eye.x) > 65000 || fabs(eye.z) > 65000) return;

    EarthFrame axes = {
        camera_direction(camera, scene->frame.east),
        camera_direction(camera, scene->frame.up),
        camera_direction(camera, scene->frame.north)
    };
    double w = VCX / VFOCAL, h = VCY / VFOCAL, padding = 1 + MAX(w, h);
    enum { MAX_DRAWN_CITY_BUILDINGS = 48 };
    struct { const CityBuilding *building; double squared; } visible[MAX_DRAWN_CITY_BUILDINGS];
    int count = 0, limit = quality == 0 || VW < SW ? 24 : MAX_DRAWN_CITY_BUILDINGS;
    for (unsigned group = 0; group < scene->cell_count; group++) {
        const CityCell *cell = &scene->cells[group];
        CityVertex c = cell->center;
        Vec3 delta = vsub(v3(c.x, c.y, c.z), eye);
        double reach = 18000 + cell->radius;
        if (vdot(delta, delta) > reach * reach ||
            !city_in_view(earth_direction(&axes, delta), cell->radius, w, h, padding)) continue;
        for (unsigned i = cell->first; i < cell->first + cell->count; i++) {
            const CityBuilding *building = &scene->buildings[i];
            CityVertex p = building->center;
            Vec3 shifted = vsub(v3(p.x, p.y, p.z), eye);
            double distance = vdot(shifted, shifted);
            if (distance > 18000.0 * 18000.0 || (count == limit && distance >= visible[count - 1].squared)) continue;
            Vec3 center = earth_direction(&axes, shifted);
            double radius = building->radius;
            if (!city_in_view(center, radius, w, h, padding)) continue;
            double size = MAX(building->height, 2 * radius);
            if (size * VFOCAL < 1.6 * (center.z - radius)) continue;

            int at = count < limit ? count++ : count - 1;
            while (at > 0 && visible[at - 1].squared > distance) {
                visible[at] = visible[at - 1];
                at--;
            }
            visible[at].building = building;
            visible[at].squared = distance;
        }
    }
    for (int i = count - 1; i >= 0; i--) {
        draw_city_building(visible[i].building, &axes, eye, sqrt(visible[i].squared));
    }
}

typedef struct { Vec3 origin; EarthFrame axes; } RunwayView;

static Vec3 runway_point(const RunwayView *view, double x, double z) {
    double sag = (x*x + z*z) / (2 * EARTH_RADIUS);
    return vadd(view->origin, earth_direction(&view->axes, v3(x, .05-sag, z)));
}

static void draw_runway_rect(const RunwayView *view, double x0, double z0, double x1, double z1) {
    draw_world_quad(runway_point(view, x0, z0), runway_point(view, x1, z0),
                    runway_point(view, x1, z1), runway_point(view, x0, z1));
}

static void draw_runway(void) {
    Vec3 origin = earth_local(&aircraft, vmul(runway.up, EARTH_RADIUS));
    double distance = vlen(vsub(origin, cam_pos));
    if (distance > 12000) return;
    RunwayView view = {.origin = origin, .axes = {
        v3(vdot(runway.east, aircraft.east), vdot(runway.east, aircraft.up), vdot(runway.east, aircraft.north)),
        v3(vdot(runway.up, aircraft.east), vdot(runway.up, aircraft.up), vdot(runway.up, aircraft.north)),
        v3(vdot(runway.north, aircraft.east), vdot(runway.north, aircraft.up), vdot(runway.north, aircraft.north))
    }};
    double fog = fog_amount(distance);
    fog_color(58,58,64,fog);
    draw_runway_rect(&view, -15, -50, 15, 1050);
    fog_color(225,225,225,fog);
    draw_runway_rect(&view, -14.2, -50, -13.4, 1050);
    draw_runway_rect(&view, 13.4, -50, 14.2, 1050);
    if (distance < 2200) {
        for (int z = -10; z <= 990; z += 50) draw_runway_rect(&view, -.8, z, .8, z+25);
        for (int x = -12; x <= 8; x += 4) {
            draw_runway_rect(&view, x, -42, x+2, -22);
            draw_runway_rect(&view, x, 1022, x+2, 1042);
        }
    }
}


/* ------------------------------ airports -------------------------------- */
/* Airports near the aircraft are drawn from the data: every runway, plus a small, medium or large
 * airport's buildings. Heights are clamped to the ground. The nearby set is gathered once and refreshed
 * as the aircraft moves, so each frame only draws the few closest airports. */
enum { NEAR_AIRPORTS = 48, DRAWN_AIRPORTS = 5, MAX_BUILDING_FACES = 120 };
static const double airport_reach[3] = {24000, 38000, 52000};     /* how far away each type is drawn */
static const double building_reach[3] = {7000, 11000, 16000};     /* and how far away its buildings are */

typedef struct {
    uint32_t id;
    AirportType type;
    unsigned seed;
    EarthFrame frame;
    int runway_count;
    struct { double x0, z0, x1, z1, width; bool lighted, hard; } runway[4];  /* meters from the airport point */
} NearAirport;
static NearAirport near_airports[NEAR_AIRPORTS];
static int near_airport_count;
static Vec3 near_airport_center;
static bool near_airports_valid;

static void gather_airports(void) {
    double latitude, longitude, spawn_latitude, spawn_longitude;
    earth_coordinates(&aircraft, &latitude, &longitude);
    earth_coordinates(&runway, &spawn_latitude, &spawn_longitude);
    near_airport_center = aircraft.up;
    near_airports_valid = true;
    near_airport_count = 0;
    uint32_t ids[256];
    unsigned found = airports_near(latitude, longitude, airport_reach[AIRPORT_LARGE] + 8000, ids, 256);
    for (int type = AIRPORT_LARGE; type >= AIRPORT_SMALL; type--) {  /* the big ones first if there are too many */
        for (unsigned i = 0; i < found && near_airport_count < NEAR_AIRPORTS; i++) {
            AirportInfo airport;
            airport_info(ids[i], &airport);
            if ((int)airport.type != type) continue;
            if (airport_distance(latitude, longitude, airport.latitude, airport.longitude) > airport_reach[type] + 8000) continue;
            if (airport_distance(spawn_latitude, spawn_longitude, airport.latitude, airport.longitude) < 4000) continue;  /* the built-in runway is here */
            NearAirport *near = &near_airports[near_airport_count++];
            near->id = airport.index;
            near->type = airport.type;
            near->seed = 0;
            for (const char *c = airport.ident; *c; c++) near->seed += (unsigned char)*c;
            near->frame = earth_frame(airport.latitude, airport.longitude);
            near->runway_count = (int)MIN(airport.runway_count, 4u);
            double scale = cos(airport.latitude) * EARTH_RADIUS;
            for (int r = 0; r < near->runway_count; r++) {
                AirportRunway rw;
                airport_runway(&airport, (unsigned)r, &rw);
                near->runway[r].x0 = remainder(rw.le_longitude - airport.longitude, 2 * EARTH_PI) * scale;
                near->runway[r].z0 = (rw.le_latitude - airport.latitude) * EARTH_RADIUS;
                near->runway[r].x1 = remainder(rw.he_longitude - airport.longitude, 2 * EARTH_PI) * scale;
                near->runway[r].z1 = (rw.he_latitude - airport.latitude) * EARTH_RADIUS;
                near->runway[r].width = rw.width;
                near->runway[r].lighted = rw.lighted;
                near->runway[r].hard = rw.hard;
            }
        }
    }
}

static Vec3 airport_point(const RunwayView *view, double x, double y, double z) {
    double sag = (x*x + z*z) / (2 * EARTH_RADIUS);
    return vadd(view->origin, earth_direction(&view->axes, v3(x, y - sag, z)));
}

/* A flat strip from (x0,z0) to (x1,z1), shifted sideways by offset and half_width wide on each side. */
static void ground_strip(const RunwayView *view, double x0, double z0, double x1, double z1, double offset, double half_width) {
    double dx = x1 - x0, dz = z1 - z0, length = sqrt(dx*dx + dz*dz);
    if (length < 1) return;
    double nx = -dz / length, nz = dx / length;
    double ax = x0 + nx*(offset + half_width), az = z0 + nz*(offset + half_width);
    double bx = x1 + nx*(offset + half_width), bz = z1 + nz*(offset + half_width);
    double cx = x1 + nx*(offset - half_width), cz = z1 + nz*(offset - half_width);
    double ex = x0 + nx*(offset - half_width), ez = z0 + nz*(offset - half_width);
    draw_world_quad(airport_point(view, ax, .05, az), airport_point(view, bx, .05, bz),
                    airport_point(view, cx, .05, cz), airport_point(view, ex, .05, ez));
}

/* A flat slab centered on (cx,cz) whose length runs along (ux,uz). */
static void ground_rect(const RunwayView *view, double cx, double cz, double ux, double uz, double length, double width) {
    ground_strip(view, cx - ux*length/2, cz - uz*length/2, cx + ux*length/2, cz + uz*length/2, 0, width/2);
}

typedef struct { Vec3 v[4]; double distance, shade, r, g, b; } BuildingFace;
static BuildingFace building_faces[MAX_BUILDING_FACES];
static int building_face_count;

static void add_building_face(const Vec3 v[4], double shade, const int color[3]) {
    if (building_face_count >= MAX_BUILDING_FACES) return;
    BuildingFace *face = &building_faces[building_face_count++];
    Vec3 center = vmul(vadd(vadd(v[0], v[1]), vadd(v[2], v[3])), .25);
    for (int i = 0; i < 4; i++) face->v[i] = v[i];
    face->distance = vlen(vsub(center, cam_pos));
    face->shade = shade;
    face->r = color[0]; face->g = color[1]; face->b = color[2];
}

/* A box standing on the ground (or on top of another box, with base > 0), length along (ux,uz). Only the
 * faces turned toward the camera are kept. */
static void add_box(const RunwayView *view, double cx, double cz, double ux, double uz,
                    double length, double width, double base, double height, const int wall[3], const int roof[3]) {
    static const double su[4] = {-1, 1, 1, -1}, sv[4] = {-1, -1, 1, 1};
    static const double out_u[4] = {0, 1, 0, -1}, out_v[4] = {-1, 0, 1, 0};
    static const double side_shade[4] = {.78, .62, .7, .52};
    double vx = -uz, vz = ux;
    Vec3 low[4], high[4];
    for (int k = 0; k < 4; k++) {
        double px = cx + ux*su[k]*length/2 + vx*sv[k]*width/2, pz = cz + uz*su[k]*length/2 + vz*sv[k]*width/2;
        low[k] = airport_point(view, px, base + .05, pz);
        high[k] = airport_point(view, px, base + height, pz);
    }
    Vec3 up = earth_direction(&view->axes, v3(0, 1, 0));
    Vec3 roof_center = vmul(vadd(vadd(high[0], high[1]), vadd(high[2], high[3])), .25);
    if (vdot(up, vsub(cam_pos, roof_center)) > 0) add_building_face(high, 1.0, roof);
    for (int k = 0; k < 4; k++) {
        int next = (k + 1) & 3;
        Vec3 quad[4] = {low[k], low[next], high[next], high[k]};
        Vec3 outward = earth_direction(&view->axes, v3(ux*out_u[k] + vx*out_v[k], 0, uz*out_u[k] + vz*out_v[k]));
        Vec3 center = vmul(vadd(vadd(quad[0], quad[1]), vadd(quad[2], quad[3])), .25);
        if (vdot(outward, vsub(cam_pos, center)) > 0) add_building_face(quad, side_shade[k], wall);
    }
}

static void draw_building_faces(void) {
    /* Painter's order: farthest first. */
    for (int i = 1; i < building_face_count; i++) {
        BuildingFace face = building_faces[i];
        int j = i - 1;
        while (j >= 0 && building_faces[j].distance < face.distance) { building_faces[j + 1] = building_faces[j]; j--; }
        building_faces[j + 1] = face;
    }
    for (int i = 0; i < building_face_count; i++) {
        const BuildingFace *face = &building_faces[i];
        fog_color(face->r * face->shade, face->g * face->shade, face->b * face->shade, fog_amount(face->distance * .45));
        draw_world_quad(face->v[0], face->v[1], face->v[2], face->v[3]);
    }
}

/* The buildings that make each size of airport look like one: a hangar or two; a terminal, apron,
 * tower and hangars; a big terminal with piers, a tall tower and cargo sheds. They sit beside the middle
 * of the longest runway, on a side chosen by the airport's name. */
static void draw_airport_buildings(const RunwayView *view, const NearAirport *airport) {
    if (airport->runway_count < 1) return;
    static const int terminal_wall[3] = {205, 205, 210}, terminal_roof[3] = {150, 156, 172};
    static const int hangar_wall[3] = {182, 184, 180}, hangar_roof[3] = {126, 112, 100};
    static const int tower_wall[3] = {218, 218, 222}, tower_cab[3] = {70, 100, 132};
    double x0 = airport->runway[0].x0, z0 = airport->runway[0].z0, x1 = airport->runway[0].x1, z1 = airport->runway[0].z1;
    double length = sqrt((x1-x0)*(x1-x0) + (z1-z0)*(z1-z0));
    if (length < 50) return;
    double ux = (x1-x0) / length, uz = (z1-z0) / length;
    double side = (airport->seed & 1) ? 1 : -1;
    double vx = -uz * side, vz = ux * side;               /* away from the runway, on the chosen side */
    double mx = (x0 + x1) / 2, mz = (z0 + z1) / 2;
    double half = airport->runway[0].width / 2;
    double along = ((int)((airport->seed >> 3) % 5) - 2) * length * .06;
#define AT_X(a, b) (mx + ux*(a) + vx*(b))
#define AT_Z(a, b) (mz + uz*(a) + vz*(b))
    building_face_count = 0;
    fog_color(66, 66, 70, fog_amount(vlen(vsub(view->origin, cam_pos)) * .45));
    switch (airport->type) {
    case AIRPORT_SMALL: {
        double edge = half + 55;
        ground_strip(view, AT_X(along, half), AT_Z(along, half), AT_X(along, edge), AT_Z(along, edge), 0, 5);
        int hangars = 1 + (int)((airport->seed >> 1) & 1);
        for (int k = 0; k < hangars; k++)
            add_box(view, AT_X(along + 34*k, edge + 14), AT_Z(along + 34*k, edge + 14), ux, uz, 24, 18, 0, 6, hangar_wall, hangar_roof);
        break;
    }
    case AIRPORT_MEDIUM: {
        double edge = half + 120;
        ground_strip(view, AT_X(along, half), AT_Z(along, half), AT_X(along, edge), AT_Z(along, edge), 0, 8);
        ground_rect(view, AT_X(along, edge + 40), AT_Z(along, edge + 40), ux, uz, 150, 70);
        add_box(view, AT_X(along, edge + 100), AT_Z(along, edge + 100), ux, uz, 86, 26, 0, 11, terminal_wall, terminal_roof);
        add_box(view, AT_X(along - 70, edge + 120), AT_Z(along - 70, edge + 120), ux, uz, 7, 7, 0, 26, tower_wall, tower_wall);
        add_box(view, AT_X(along - 70, edge + 120), AT_Z(along - 70, edge + 120), ux, uz, 11, 11, 26, 4, tower_cab, tower_cab);
        for (int k = -1; k <= 1; k += 2)
            add_box(view, AT_X(along + 95*k, edge + 150), AT_Z(along + 95*k, edge + 150), ux, uz, 32, 24, 0, 9, hangar_wall, hangar_roof);
        break;
    }
    default: {
        double edge = half + 170;
        ground_strip(view, AT_X(along, half), AT_Z(along, half), AT_X(along, edge), AT_Z(along, edge), 0, 12);
        ground_rect(view, AT_X(along, edge + 70), AT_Z(along, edge + 70), ux, uz, 300, 140);
        add_box(view, AT_X(along, edge + 165), AT_Z(along, edge + 165), ux, uz, 230, 38, 0, 20, terminal_wall, terminal_roof);
        for (int k = -1; k <= 1; k++)   /* piers reaching toward the apron */
            add_box(view, AT_X(along + 85*k, edge + 128), AT_Z(along + 85*k, edge + 128), vx, vz, 56, 14, 0, 12, terminal_wall, terminal_roof);
        add_box(view, AT_X(along - 150, edge + 210), AT_Z(along - 150, edge + 210), ux, uz, 11, 11, 0, 46, tower_wall, tower_wall);
        add_box(view, AT_X(along - 150, edge + 210), AT_Z(along - 150, edge + 210), ux, uz, 16, 16, 46, 5, tower_cab, tower_cab);
        for (int k = -1; k <= 1; k++)
            add_box(view, AT_X(along + 200*k, edge + 270), AT_Z(along + 200*k, edge + 270), ux, uz, 70, 40, 0, 14, hangar_wall, hangar_roof);
        break;
    }
    }
#undef AT_X
#undef AT_Z
    draw_building_faces();
}

static void draw_airport_runways(const RunwayView *view, const NearAirport *airport, double distance, bool night) {
    double fog = fog_amount(distance * .45);
    for (int r = 0; r < airport->runway_count; r++) {
        double x0 = airport->runway[r].x0, z0 = airport->runway[r].z0, x1 = airport->runway[r].x1, z1 = airport->runway[r].z1;
        double length = sqrt((x1-x0)*(x1-x0) + (z1-z0)*(z1-z0));
        if (length < 50) continue;
        double half = MAX(airport->runway[r].width, distance * .006) / 2;
        if (airport->runway[r].hard) fog_color(58, 58, 64, fog); else fog_color(104, 108, 72, fog);
        ground_strip(view, x0, z0, x1, z1, 0, half);
        double nearest = distance;
        if (airport->runway[r].hard && nearest < 3500) {
            double ux = (x1-x0) / length, uz = (z1-z0) / length;
            fog_color(225, 225, 225, fog);
            double edge = airport->runway[r].width / 2 - 1;
            ground_strip(view, x0, z0, x1, z1, edge, .35);
            ground_strip(view, x0, z0, x1, z1, -edge, .35);
            for (double t = 40; t + 30 < length - 40; t += 70)
                ground_strip(view, x0 + ux*t, z0 + uz*t, x0 + ux*(t + 30), z0 + uz*(t + 30), 0, .8);
            for (int k = -2; k <= 2; k++) {   /* threshold bars at both ends */
                ground_strip(view, x0 + ux*8, z0 + uz*8, x0 + ux*28, z0 + uz*28, k*airport->runway[r].width/6, 1.0);
                ground_strip(view, x1 - ux*28, z1 - uz*28, x1 - ux*8, z1 - uz*8, k*airport->runway[r].width/6, 1.0);
            }
        }
        if (night && airport->runway[r].lighted) {   /* edge lights, made wider with distance so they stay visible */
            color(255, 238, 190);
            double edge = airport->runway[r].width / 2 + 1, light = MAX(.9, distance * .0035);
            ground_strip(view, x0, z0, x1, z1, edge, light);
            ground_strip(view, x0, z0, x1, z1, -edge, light);
        }
    }
}

static void draw_airports(void) {
    if (!airports_loaded || cam_pos.y > 60000) return;
    Vec3 moved = vmul(vsub(aircraft.up, near_airport_center), EARTH_RADIUS);
    if (!near_airports_valid || vdot(moved, moved) > 6000.0 * 6000.0) gather_airports();
    int order[NEAR_AIRPORTS];
    double distance[NEAR_AIRPORTS];
    int count = 0;
    for (int i = 0; i < near_airport_count; i++) {
        double ground = vlen(vsub(near_airports[i].frame.up, aircraft.up)) * EARTH_RADIUS;
        double d = sqrt(ground*ground + cam_pos.y*cam_pos.y);
        if (d > airport_reach[near_airports[i].type]) continue;
        int at = count++;
        while (at > 0 && distance[at - 1] > d) { order[at] = order[at - 1]; distance[at] = distance[at - 1]; at--; }
        order[at] = i;
        distance[at] = d;
    }
    bool night = object_light_rgb[0] < .62;
    int drawn = MIN(count, DRAWN_AIRPORTS);
    for (int k = drawn - 1; k >= 0; k--) {   /* far to near */
        const NearAirport *airport = &near_airports[order[k]];
        Vec3 origin = earth_local(&aircraft, vmul(airport->frame.up, EARTH_RADIUS));
        RunwayView view = {.origin = origin, .axes = {
            v3(vdot(airport->frame.east, aircraft.east), vdot(airport->frame.east, aircraft.up), vdot(airport->frame.east, aircraft.north)),
            v3(vdot(airport->frame.up, aircraft.east), vdot(airport->frame.up, aircraft.up), vdot(airport->frame.up, aircraft.north)),
            v3(vdot(airport->frame.north, aircraft.east), vdot(airport->frame.north, aircraft.up), vdot(airport->frame.north, aircraft.north))
        }};
        draw_airport_runways(&view, airport, distance[k], night);
        if (distance[k] < building_reach[airport->type]) draw_airport_buildings(&view, airport);
    }
}

/* Nearby clouds are seeded by geographic cells and loaded separately from the ground image. */
enum { CLOUD_BANDS = 10000, CLOUD_RADIUS = 4, MAX_CLOUDS = 81 };
typedef struct { Vec3 position; double scale; } Cloud;
static double cloud_render_distance = 9000.0;
static Cloud clouds[MAX_CLOUDS];
static Vec3 cloud_center;
static int cloud_count;

static double cloud_random(int row, int col, int seed) {
    double x = sin(row*127.1 + col*311.7 + seed*74.7)*43758.5453;
    return x - floor(x);
}

static void gather_clouds(void) {
    double latitude, longitude;
    earth_coordinates(&aircraft, &latitude, &longitude);
    int band = (int)((latitude / EARTH_PI + .5) * CLOUD_BANDS);
    cloud_center = aircraft.up;
    cloud_count = 0;
    for (int row = MAX(0, band-CLOUD_RADIUS); row <= MIN(CLOUD_BANDS-1, band+CLOUD_RADIUS); row++) {
        double mid = ((row+.5) / CLOUD_BANDS - .5) * EARTH_PI;
        int columns = MAX(1, (int)(2*CLOUD_BANDS*cos(mid)+.5));
        int center = (int)((longitude / (2*EARTH_PI) + .5) * columns) % columns;
        int count = MIN(columns, 2*CLOUD_RADIUS+1);
        for (int i = 0; i < count; i++) {
            int col = (center - count/2 + i + columns) % columns;
            if (cloud_random(row,col,41) > .35) continue;
            double lat = ((row+cloud_random(row,col,42)) / CLOUD_BANDS - .5) * EARTH_PI;
            double lon = ((col+cloud_random(row,col,44)) / columns - .5) * (2*EARTH_PI);
            EarthFrame location = earth_frame(lat,lon);
            clouds[cloud_count++] = (Cloud){vmul(location.up, EARTH_RADIUS+420+350*cloud_random(row,col,43)),
                                             1+1.2*cloud_random(row,col,45)};
        }
    }
}

static void draw_clouds(void) {
    if (!qualities[quality].clouds || cam_pos.y >= 9000) return;
    Vec3 moved = vmul(vsub(aircraft.up, cloud_center), EARTH_RADIUS);
    if (vdot(moved, moved) > 400*400) gather_clouds();
    static const double blobs[][3] = {{0,0,1},{-1.3,-.1,.75},{1.3,-.05,.8},{.5,.45,.7},
                                      {-.6,.4,.65},{2.2,-.2,.5},{-2.1,-.15,.5}};
    for (int i = 0; i < cloud_count; i++) {
        Vec3 local = earth_local(&aircraft, clouds[i].position);
        Vec3 c = to_camera(local);
        if (c.z < 100 || c.z > cloud_render_distance) continue;
        double s = VFOCAL/c.z, sx = VCX+c.x*s, sy = VCY-c.y*s, r = clouds[i].scale*100*s;
        if (r < 1.5 || sx < -3.5*r || sx > VW+3.5*r || sy < -2*r || sy > VH+2*r) continue;
        double fog = fog_amount(vlen(c));
        fog_color(186,196,214,fog);
        fill_arc(sx,sy+.15*r,2.4*r,.55*r);
        fog_color(250,250,253,fog);
        for (unsigned j = 0; j < sizeof(blobs)/sizeof(blobs[0]); j++)
            fill_arc(sx+blobs[j][0]*r,sy-blobs[j][1]*r,blobs[j][2]*r,blobs[j][2]*r*.7);
    }
}

/* ---------------------------- aircraft meshes -------------------------- */
enum { FACE_CULL = 1, FACE_GEAR = 2 };
typedef struct {
    Vec3 v[MAX_VERT],normal,center;
    int n,r,g,b,alt_r,alt_g,alt_b;
    unsigned flags;
    double bias;
} Face;
typedef struct { Face f[MAX_FACE]; int count; } Model;
static Model models[PLANE_COUNT];
static void add_face(Model *m,const Vec3 *v,int n,int r,int g,int b,unsigned flags,int ar,int ag,int ab,double bias) {
    if(m->count>=MAX_FACE || n<3 || n>MAX_VERT) return;
    Face *f=&m->f[m->count++];memset(f,0,sizeof(*f));f->n=n;f->r=r;f->g=g;f->b=b;f->flags=flags;f->alt_r=ar;f->alt_g=ag;f->alt_b=ab;f->bias=bias;
    for(int i=0;i<n;i++) {f->v[i]=v[i];f->center=vadd(f->center,v[i]);}
    f->center=vmul(f->center,1.0/n);
    f->normal=vnorm(vcross(vsub(v[1],v[0]),vsub(v[2],v[0])));
}
static void face4(Model *m,int r,int g,int b,unsigned flags,Vec3 a,Vec3 c,Vec3 d,Vec3 e) {Vec3 v[4]={a,c,d,e};add_face(m,v,4,r,g,b,flags,0,0,0,0);}
static void face4_biased(Model *m, int r, int g, int b, double bias, Vec3 a, Vec3 c, Vec3 d, Vec3 e) {
    Vec3 points[] = {a, c, d, e};
    add_face(m, points, 4, r, g, b, 0, 0, 0, 0, bias);
}
static void add_mirror(Model *m,int r,int g,int b,unsigned flags,int ar,int ag,int ab,double bias,const Vec3 *v,int n) {
    add_face(m,v,n,r,g,b,flags,ar,ag,ab,bias);
    Vec3 w[MAX_VERT];for(int i=0;i<n;i++) {Vec3 q=v[n-1-i];w[i]=v3(-q.x,q.y,q.z);}add_face(m,w,n,r,g,b,flags,ar,ag,ab,bias);
}
typedef struct {double z,w,top,bottom;} Station;
typedef struct { int r, g, b; } RGB;
typedef struct { RGB top, sides; } NosePaint;

static void build_fuselage(Model *m, const Station *st, int n,
                           RGB top, RGB sides, RGB bottom, const NosePaint *nose) {
    for(int i=0;i<n-1;i++) {
        Station a=st[i], b=st[i+1];
        RGB upper = nose && i == 0 ? nose->top : top;
        RGB side = nose && i == 0 ? nose->sides : sides;
        face4(m, upper.r, upper.g, upper.b, FACE_CULL,
              v3(-a.w,a.top,a.z), v3(a.w,a.top,a.z), v3(b.w,b.top,b.z), v3(-b.w,b.top,b.z));
        face4(m, side.r, side.g, side.b, FACE_CULL,
              v3(a.w,a.top,a.z),v3(a.w,a.bottom,a.z),v3(b.w,b.bottom,b.z),v3(b.w,b.top,b.z));
        face4(m, bottom.r, bottom.g, bottom.b, FACE_CULL,
              v3(a.w,a.bottom,a.z),v3(-a.w,a.bottom,a.z),v3(-b.w,b.bottom,b.z),v3(b.w,b.bottom,b.z));
        face4(m, side.r, side.g, side.b, FACE_CULL,
              v3(-a.w,a.bottom,a.z),v3(-a.w,a.top,a.z),v3(-b.w,b.top,b.z),v3(-b.w,b.bottom,b.z));
    }
}
static void octagon(Model *m,double x,double y,double z,double r,int red,int green,int blue,double bias) {
    Vec3 v[8];for(int i=0;i<8;i++) {double a=i*(double)M_PI/4+.3927;v[i]=v3(x+r*cos(a),y+r*sin(a),z);}
    add_face(m,v,8,red,green,blue,0,0,0,0,bias);
}
static void build_prop_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{4,.35,.35,-.35},{2.2,.75,.75,-.65},{-.4,.70,.90,-.60},{-4.8,.20,.30,-.10}};
    const NosePaint nose={{205,45,40},{185,40,36}};
    build_fuselage(m,st,4,(RGB){238,238,244},(RGB){222,224,232},(RGB){150,155,165},&nose);
    Vec3 wing[]={{.7,-.15,1.8},{5,.05,.8},{5,.05,-.5},{.7,-.15,-.9}};add_mirror(m,215,52,46,0,0,0,0,0,wing,4);
    Vec3 tail[]={{.3,.1,-3.8},{2.4,.15,-4.6},{2.4,.15,-5.3},{.3,.1,-5}};add_mirror(m,215,52,46,0,0,0,0,0,tail,4);
    Vec3 fin[]={{0,.3,-3.2},{0,1.9,-4.7},{0,1.9,-5.3},{0,.1,-5}};add_face(m,fin,4,215,52,46,0,0,0,0,0);
    for(int s=1;s>=-1;s-=2) {
        double x=s*1.3;
        face4(m,95,95,100,0,v3(x-.06,-.1,.9),v3(x+.06,-.1,.9),v3(x+.06,-1.15,.9),v3(x-.06,-1.15,.9));
        face4(m,28,28,32,0,v3(x-.14,-1,.9),v3(x+.14,-1,.9),v3(x+.14,-1.5,.9),v3(x-.14,-1.5,.9));
    }
    face4_biased(m,80,125,195,4,v3(-.45,.78,1.7),v3(.45,.78,1.7),v3(.5,1.2,.5),v3(-.5,1.2,.5));
    face4_biased(m,60,100,170,4,v3(-.5,1.2,.5),v3(.5,1.2,.5),v3(.45,1.05,-1.5),v3(-.45,1.05,-1.5));
    face4_biased(m,226,229,236,4,v3(-.45,1.05,-1.5),v3(.45,1.05,-1.5),v3(.35,.7,-1.5),v3(-.35,.7,-1.5));
}
static void build_f18_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{8.6,.10,.12,-.12},{5.8,.50,.55,-.45},{3.2,.78,.92,-.70},{-.5,1.15,.88,-.78},{-4.8,1.10,.72,-.72},{-8.4,.90,.50,-.55}};
    build_fuselage(m,st,6,(RGB){10,55,160},(RGB){8,42,128},(RGB){235,188,28},NULL);
    face4(m,70,70,78,FACE_CULL,v3(-.9,.5,-8.4),v3(.9,.5,-8.4),v3(.9,-.55,-8.4),v3(-.9,-.55,-8.4));
    Vec3 wing[]={{1.1,-.1,1.8},{5.7,.15,-.6},{5.7,.15,-2.6},{1.1,-.1,-3.6}};add_mirror(m,14,60,170,0,235,188,28,0,wing,4);
    Vec3 tail[]={{1.3,-.1,-5.2},{4,0,-7.3},{4,0,-8.4},{1.3,-.1,-8.2}};add_mirror(m,14,60,170,0,235,188,28,0,tail,4);
    Vec3 fin[]={{.95,.7,-3.4},{1.8,3,-6},{1.8,3,-7.5},{.95,.7,-7.8}};add_mirror(m,12,52,150,0,0,0,0,0,fin,4);
    face4_biased(m,60,80,115,6,v3(-.5,.92,5.2),v3(.5,.92,5.2),v3(.42,1.48,3.6),v3(-.42,1.48,3.6));
    face4_biased(m,50,68,105,6,v3(-.42,1.48,3.6),v3(.42,1.48,3.6),v3(.36,1.32,1.3),v3(-.36,1.32,1.3));
    Vec3 canopy[]={{.5,.92,5.2},{.42,1.48,3.6},{.36,1.32,1.3},{.85,.9,1.3}};
    add_mirror(m,70,92,128,0,0,0,0,6,canopy,4);
    face4_biased(m,10,55,160,6,v3(-.36,1.32,1.3),v3(.36,1.32,1.3),v3(.8,.88,0),v3(-.8,.88,0));
    for(int s=-1;s<=1;s+=2) {
        double x=s*.5;
        octagon(m,x,0,-8.45,.46,60,60,66,.25);
        octagon(m,x,0,-8.48,.30,20,20,24,.35);
    }
    for(int s=1;s>=-1;s-=2) {
        double x=s*1.6;
        face4(m,95,95,100,FACE_GEAR,v3(x-.07,-.6,-.4),v3(x+.07,-.6,-.4),v3(x+.07,-1.4,-.4),v3(x-.07,-1.4,-.4));
        face4(m,28,28,32,FACE_GEAR,v3(x-.17,-1.15,-.4),v3(x+.17,-1.15,-.4),v3(x+.17,-1.65,-.4),v3(x-.17,-1.65,-.4));
    }
    face4(m,95,95,100,FACE_GEAR,v3(-.06,-.5,5),v3(.06,-.5,5),v3(.06,-1.3,5),v3(-.06,-1.3,5));
    face4(m,28,28,32,FACE_GEAR,v3(-.12,-1.15,5),v3(.12,-1.15,5),v3(.12,-1.65,5),v3(-.12,-1.65,5));
}
static void build_x43_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{1.9,.04,.06,-.06},{.2,.60,.13,-.26},{-1.85,.76,.13,-.26}};
    const NosePaint nose={{45,45,52},{38,38,45}};
    build_fuselage(m,st,3,(RGB){215,218,226},(RGB){180,183,192},(RGB){55,58,66},&nose);
    face4(m,60,60,68,FACE_CULL,v3(-.76,.13,-1.85),v3(.76,.13,-1.85),v3(.76,-.26,-1.85),v3(-.76,-.26,-1.85));
    Vec3 duct[]={{.4,-.26,.4},{.4,-.56,.4},{.4,-.56,-1.85},{.4,-.26,-1.85}};
    add_mirror(m,34,34,40,FACE_CULL,0,0,0,0,duct,4);
    face4(m,34,34,40,FACE_CULL,v3(-.4,-.56,-1.85),v3(.4,-.56,-1.85),v3(.4,-.56,.4),v3(-.4,-.56,.4));
    face4_biased(m,20,20,24,1,v3(-.4,-.26,-1.85),v3(.4,-.26,-1.85),v3(.4,-.56,-1.85),v3(-.4,-.56,-1.85));
    Vec3 fin[]={{.55,.13,-.9},{.62,.85,-1.55},{.62,.85,-1.85},{.55,.13,-1.85}};add_mirror(m,235,235,240,0,0,0,0,0,fin,4);
    Vec3 ctl[]={{.76,-.02,-.7},{1.05,-.02,-1.45},{1.05,-.02,-1.85},{.76,-.02,-1.85}};add_mirror(m,235,235,240,0,120,122,130,0,ctl,4);
    face4_biased(m,230,90,30,5,v3(-.09,.131,.6),v3(.09,.131,.6),v3(.09,.131,-1.7),v3(-.09,.131,-1.7));
}

static void build_quasar_model(Model *m) {
    memset(m, 0, sizeof(*m));
    const Station hull[] = {{11,.13,.08,-.08}, {5,.95,.70,-.45}, {-.8,1.65,.90,-.75}, {-8,1.9,.68,-.65}};
    const NosePaint nose = {{220,231,243}, {145,162,190}};
    build_fuselage(m, hull, sizeof(hull)/sizeof(hull[0]),
                   (RGB){181,199,226}, (RGB){93,117,159}, (RGB){43,56,84}, &nose);
    face4(m, 49, 62, 88, FACE_CULL, v3(-1.9,.68,-8), v3(1.9,.68,-8), v3(1.9,-.65,-8), v3(-1.9,-.65,-8));

    const Vec3 wing[] = {{.92,.05,3.8}, {9,.16,-4.8}, {8.6,.12,-7.8}, {1.45,.02,-6.1}};
    add_mirror(m, 122,153,201, 0, 52,70,101, 0, wing, 4);
    const Vec3 wing_tip[] = {{7.5,.15,-3.2}, {9,.19,-4.8}, {8.6,.15,-7.8}, {7.1,.14,-7.4}};
    add_mirror(m, 40,221,244, 0, 23,119,173, .25, wing_tip, 4);
    const Vec3 fin[] = {{1.42,.44,-3.4}, {2.6,2.35,-6}, {2.6,2.35,-7.25}, {1.6,.44,-7.9}};
    add_mirror(m, 87,127,183, 0, 0,0,0, 0, fin, 4);
    face4_biased(m, 41,170,222, 1, v3(-.57,.62,5.7), v3(.57,.62,5.7), v3(.98,1.06,1), v3(-.98,1.06,1));

    for (int side = -1; side <= 1; side += 2) {
        double x = side * .95;
        octagon(m, x,-.01,-8.05,.60, 100,125,164, .25);
        octagon(m, x,-.01,-8.10,.42, 26,43,65, .35);
    }
}

static void darkstar_wheel(Model *m, double x, double y, double z, double radius) {
    double axle = -planes[PLANE_DARKSTAR].flight.wheel + radius;
    face4(m, 145, 155, 161, FACE_GEAR, v3(x-.08,y,z), v3(x+.08,y,z),
          v3(x+.08,axle,z), v3(x-.08,axle,z));
    double shoulder = radius * .72;
    Vec3 tire[] = {
        v3(x-shoulder,axle+radius,z), v3(x+shoulder,axle+radius,z),
        v3(x+radius,axle,z), v3(x+shoulder,axle-radius,z),
        v3(x-shoulder,axle-radius,z), v3(x-radius,axle,z)
    };
    add_face(m, tire, 6, 33, 38, 45, FACE_GEAR, 0, 0, 0, 0);
}

static void build_darkstar_model(Model *m) {
    memset(m, 0, sizeof(*m));
    for (size_t i = 0; i < sizeof(darkstar_triangles) / sizeof(darkstar_triangles[0]); ++i) {
        const uint8_t *v = darkstar_triangles[i].vertex, *rgb = darkstar_triangles[i].color;
        Vec3 triangle[] = {darkstar_vertices[v[0]], darkstar_vertices[v[1]], darkstar_vertices[v[2]]};
        add_face(m, triangle, 3, rgb[0], rgb[1], rgb[2], FACE_CULL, 0, 0, 0, 0);
    }
    darkstar_wheel(m, 0, -.59, 7.8, .24);
    darkstar_wheel(m, -2.25, -.98, -3.1, .31);
    darkstar_wheel(m, 2.25, -.98, -3.1, .31);
}

typedef struct { double x, y, z, width, height; } ExhaustNozzle;
typedef struct {
    ExhaustNozzle nozzles[2];
    unsigned count;
    double length;
    RGB fringe, core;
} ExhaustStyle;

static const ExhaustStyle exhaust_styles[PLANE_COUNT] = {
    [PLANE_F18] = {
        .nozzles = {{-.5, 0, -8.55, .29, .29}, {.5, 0, -8.55, .29, .29}},
        .count = 2, .length = 8, .fringe = {255, 88, 27}, .core = {255, 242, 180}
    },
    [PLANE_X43] = {
        .nozzles = {{0, -.40, -1.90, .37, .125}},
        .count = 1, .length = 3.65, .fringe = {151, 99, 246}, .core = {240, 219, 255}
    },
    [PLANE_QUASAR] = {
        .nozzles = {{-.95, -.01, -8.18, .41, .41}, {.95, -.01, -8.18, .41, .41}},
        .count = 2, .length = 10.5, .fringe = {39, 127, 250}, .core = {177, 250, 255}
    },
    [PLANE_DARKSTAR] = {
        .nozzles = {{-2.59, -.55, -13.46, .83, .35}, {2.59, -.55, -13.46, .83, .35}},
        .count = 2, .length = 11.5, .fringe = {237, 84, 52}, .core = {255, 232, 194}
    }
};

enum {
    PLUME_SIDES = 6, PLUME_BANDS = 3, PLUME_DIAMONDS = 4,
    MAX_DRAW_FACES = MAX_FACE + 2 * (PLUME_SIDES * PLUME_BANDS + PLUME_DIAMONDS + 1) + 2
};
typedef struct {
    double z;
    Vec3 cam[MAX_VERT];
    int index;
    uint16_t tint;
    uint8_t n, opacity;
} FaceDraw;
static FaceDraw face_draws[MAX_DRAW_FACES];
static const FaceDraw *face_order[MAX_DRAW_FACES];

static int compare_faces(const void *aa, const void *bb) {
    const FaceDraw *a = *(const FaceDraw *const *)aa, *b = *(const FaceDraw *const *)bb;
    return a->z < b->z ? 1 : a->z > b->z ? -1 : 0;
}

static void queue_effect(int *count, const Vec3 *points, int n, uint16_t tint, unsigned opacity, double bias) {
    FaceDraw *draw = &face_draws[(*count)++];
    draw->index = -1;
    draw->n = n;
    draw->tint = tint;
    draw->opacity = opacity;
    double depth = 0;
    for (int j = 0; j < n; j++) {
        draw->cam[j] = points[j];
        depth += points[j].z;
    }
    draw->z = depth / n - bias;
}

static void queue_plume(int *count, const ExhaustNozzle *nozzle, const ExhaustStyle *style, double power,
                        unsigned nozzle_index, Vec3 origin, Vec3 right, Vec3 up, Vec3 forward, Vec3 eye) {
    static const Point2 hexagon[PLUME_SIDES] = {
        {1,0}, {.5,.8660254}, {-.5,.8660254}, {-1,0}, {-.5,-.8660254}, {.5,-.8660254}
    };
    static const double station[] = {0, .23, .59, 1};
    static const double radius[] = {.83, 1.18, .78, 0};
    static const unsigned shell_alpha[] = {9, 7, 4};
    static const double diamond_center[] = {.15, .38, .60, .79};
    static const double diamond_half[] = {.16, .125, .104, .080};
    static const double diamond_width[] = {.64, .62, .46, .29};
    static const unsigned diamond_alpha[] = {15, 14, 11, 8};

    bool afterburn = power >= .75;
    double boost = clamp((power - .66) / .34, 0, 1);
    unsigned phase = (frame_no + 5 * nozzle_index) & 15;
    double flicker = .94 + .016 * (phase < 8 ? phase : 15 - phase);
    double length = style->length * (.23 + .49 * power + .28 * boost) * flicker;
    double spread = .79 + .28 * power + .10 * boost;
    Vec3 root = vadd(origin, vadd(vmul(right, nozzle->x), vadd(vmul(up, nozzle->y), vmul(forward, nozzle->z))));
    Vec3 jet = vmul(forward, -length);
    Vec3 width = vmul(right, nozzle->width * spread);
    Vec3 height = vmul(up, nozzle->height * spread);

    Vec3 ring_direction[PLUME_SIDES], ring[PLUME_BANDS][PLUME_SIDES];
    double facing[PLUME_SIDES];
    double eye_x = (eye.x - nozzle->x) / (nozzle->width * spread);
    double eye_y = (eye.y - nozzle->y) / (nozzle->height * spread);
    double eye_aft = (nozzle->z - eye.z) / length;
    for (int k = 0; k < PLUME_SIDES; ++k) {
        Point2 a = hexagon[k], b = hexagon[(k + 1) % PLUME_SIDES];
        ring_direction[k] = vadd(vmul(width, a.x), vmul(height, a.y));
        facing[k] = eye_x * (a.x + b.x) + eye_y * (a.y + b.y);
    }
    for (int band = 0; band < PLUME_BANDS; ++band) {
        Vec3 center = vadd(root, vmul(jet, station[band]));
        for (int k = 0; k < PLUME_SIDES; ++k)
            ring[band][k] = vadd(center, vmul(ring_direction[k], radius[band]));
    }
    Vec3 tip = vadd(root, jet);
    uint16_t fringe = draw_color_for(style->fringe.r, style->fringe.g, style->fringe.b);
    uint16_t core = draw_color_for(style->core.r, style->core.g, style->core.b);
    uint16_t shell_tint[] = {mix565_rgb(fringe, core, 5), fringe, mix565_rgb(fringe, core, 3)};

    for (int band = 0; band < PLUME_BANDS; ++band) {
        double across = (eye_aft - station[band]) / (station[band + 1] - station[band]);
        /* Evaluate each hexagonal wall's plane at the eye to skip the far side. */
        double wall = 1.5 * (radius[band] + across * (radius[band + 1] - radius[band]));
        unsigned opacity = shell_alpha[band] + (afterburn ? 2 : 0);
        for (int k = 0; k < PLUME_SIDES; ++k) {
            if (facing[k] <= wall) continue;
            int next = (k + 1) % PLUME_SIDES;
            if (band + 1 == PLUME_BANDS) {
                Vec3 facet[] = {ring[band][k], tip, ring[band][next]};
                queue_effect(count, facet, 3, shell_tint[band], opacity, 0);
            } else {
                Vec3 facet[] = {ring[band][k], ring[band + 1][k], ring[band + 1][next], ring[band][next]};
                queue_effect(count, facet, 4, shell_tint[band], opacity, 0);
            }
        }
    }

    Vec3 glow[PLUME_SIDES];
    for (int k = 0; k < PLUME_SIDES; ++k) glow[k] = vadd(root, vmul(ring_direction[k], .73));
    queue_effect(count, glow, PLUME_SIDES, core, afterburn ? 16 : 13, .45);

    /* The bright core and pressure diamonds have a broad side facing the chase camera. */
    double eye_length = sqrt(eye_x * eye_x + eye_y * eye_y);
    Vec3 across = eye_length > .01
        ? vmul(vadd(vmul(width, -eye_y), vmul(height, eye_x)), 1 / eye_length) : width;
    int cells = afterburn ? PLUME_DIAMONDS : 2;
    for (int i = 0; i < cells; ++i) {
        double along = diamond_center[i];
        Vec3 middle = vadd(root, vmul(jet, along));
        Vec3 side = vmul(across, diamond_width[i] * flicker);
        Vec3 diamond[] = {
            vadd(root, vmul(jet, MAX(0, along - diamond_half[i]))), vadd(middle, side),
            vadd(root, vmul(jet, along + diamond_half[i])), vsub(middle, side)
        };
        uint16_t tint = mix565_rgb(core, fringe, (unsigned)i * 3);
        queue_effect(count, diamond, 4, tint, diamond_alpha[i], .04);
    }
}

static void draw_plane(void) {
    const PlaneDef *pl=&planes[current_plane];
    const Model *m=&models[current_plane];
    Vec3 ce1=cam_linear(plane_right),ce2=cam_linear(plane_up),ce3=cam_linear(plane_forward);
    Vec3 position=v3(0,motion.altitude,0),origin=to_camera(position);
    Vec3 dxp=vsub(cam_pos,position);
    Vec3 eye=v3(vdot(plane_right,dxp),vdot(plane_up,dxp),vdot(plane_forward,dxp));
    const Vec3 sun = {0.45, 0.8, 0.4};
    Vec3 light=v3(vdot(plane_right,sun),vdot(plane_up,sun),vdot(plane_forward,sun));
    bool gear_down=flight_gear_down(&motion,&pl->flight);
    int count=0;
    for(int i=0;i<m->count;i++) {
        const Face *f=&m->f[i];
        if((f->flags & FACE_GEAR) && !gear_down) continue;
        if ((f->flags & FACE_CULL) && vdot(f->normal,vsub(eye,f->center))<=0) {
            continue;
        }
        FaceDraw *d=&face_draws[count++];d->index=i;d->z=0;
        d->n = f->n;
        d->opacity = 16;
        for(int j=0;j<f->n;j++) {
            Vec3 v=f->v[j];
            Vec3 c=vadd(vadd(vadd(origin,vmul(ce1,v.x)),vmul(ce2,v.y)),vmul(ce3,v.z));
            d->cam[j]=c;d->z+=c.z;
        }
        d->z=d->z/f->n-f->bias;
    }
    const ExhaustStyle *exhaust = &exhaust_styles[current_plane];
    if (motion.power > .02 && !crashed) {
        for (unsigned side = 0; side < exhaust->count; ++side)
            queue_plume(&count, &exhaust->nozzles[side], exhaust, motion.power, side, origin, ce1, ce2, ce3, eye);
    }
    /* simple spinning propeller blades */
    if(pl->prop) for(int blade=0;blade<2;blade++) {
        double a=prop_angle+blade*(double)M_PI/2,c=cos(a),s=sin(a),r=1.25,w=.08;
        Vec3 v[4]={v3(-r*c+w*s,-r*s-w*c,4.15),v3(r*c+w*s,r*s-w*c,4.15),v3(r*c-w*s,r*s+w*c,4.15),v3(-r*c-w*s,-r*s+w*c,4.15)};
        for(int j=0;j<4;j++) v[j]=vadd(origin,vadd(vmul(ce1,v[j].x),vadd(vmul(ce2,v[j].y),vmul(ce3,v[j].z))));
        double shade = .55 + .45*fabs(light.z);
        set_color_f(35*shade*object_light_rgb[0], 35*shade*object_light_rgb[1], 40*shade*object_light_rgb[2]);
        queue_effect(&count, v, 4, draw_color, 16, 0);
    }
    for (int i = 0; i < count; ++i) face_order[i] = &face_draws[i];
    qsort(face_order,(size_t)count,sizeof(face_order[0]),compare_faces);
    for(int q=0;q<count;q++) {
        const FaceDraw *d=face_order[q];
        if(d->index<0) {
            draw_color = d->tint;
        } else {
            const Face *f=&m->f[d->index];
            double br=.55+.45*fabs(vdot(f->normal, light));
            int r=f->r,g=f->g,b=f->b;
            if((f->alt_r||f->alt_g||f->alt_b) && vdot(f->normal,vsub(eye,f->center))<0) {r=f->alt_r;g=f->alt_g;b=f->alt_b;}
            set_color_f(r*br*object_light_rgb[0],g*br*object_light_rgb[1],b*br*object_light_rgb[2]);
        }
        render_camera_polygon(d->cam, d->n, d->opacity);
    }
    if(crashed) {
        Vec3 c=to_camera(v3(0,motion.altitude+1.5*pl->scale,0));
        if(c.z>NEAR_Z) {double s=VFOCAL/c.z*MAX(.5,pl->scale),sx=VCX+c.x*VFOCAL/c.z,sy=VCY-c.y*VFOCAL/c.z,fl2=1+.15*sin(frame_no*.9);color(55,55,58);fill_arc(sx,sy-9*s,7*s*fl2,7*s*fl2);color(205,45,20);fill_arc(sx,sy-2*s,7*s*fl2,6*s*fl2);color(255,140,20);fill_arc(sx,sy-2*s,4.8*s*fl2,4.2*s*fl2);color(255,232,90);fill_arc(sx,sy-s,2.5*s*fl2,2.2*s*fl2);}
    }
}
static void draw_shadow(void) {
    const PlaneDef *pl=&planes[current_plane];
    if(motion.altitude-pl->flight.wheel>600) return;
    static const double wing[16][2]={{0,4.2},{.5,1.2},{4.6,.9},{4.6,-.4},{.6,-.6},{.6,-3},{1.9,-4.8},{1.9,-5.4},{0,-5.2},{-1.9,-5.4},{-1.9,-4.8},{-.6,-3},{-.6,-.6},{-4.6,-.4},{-4.6,.9},{-.5,1.2}};
    static const double darkstar[16][2] = {
        {0,14.3}, {2.1,5.8}, {3.3,1.7}, {6.79,-6.97}, {6.79,-11.03}, {3.62,-12.9}, {1.15,-14.2}, {.86,-14.3},
        {0,-9.9}, {-.86,-14.3}, {-1.15,-14.2}, {-3.62,-12.9}, {-6.79,-11.03}, {-6.79,-6.97}, {-3.3,1.7}, {-2.1,5.8}
    };
    const double (*shape)[2] = current_plane == PLANE_DARKSTAR ? darkstar : wing;
    double scale = current_plane == PLANE_DARKSTAR ? 1 : pl->scale;
    Vec3 v[16];
    for(int i=0;i<16;i++) {
        double x=shape[i][0]*scale,z=shape[i][1]*scale;
        v[i]=to_camera(v3(x*plane_right.x+z*plane_forward.x,.2,x*plane_right.z+z*plane_forward.z));
    }
    set_color_f(30*object_light_rgb[0],46*object_light_rgb[1],30*object_light_rgb[2]);fill_camera(v,16);
}
static void draw_trail(void) {
    const PlaneDef *pl=&planes[current_plane];
    for(int i=0;i<trail_count;i++) {Vec3 c=to_camera(earth_local(&aircraft,trail[i]));if(c.z>6) {double s=VFOCAL/c.z,age=trail_count-1-i,r=(.3+age*.07)*pl->scale*s;if(r>=.8) {fog_color(245,245,248,(age/14)*.8);fill_arc(VCX+c.x*s,VCY-c.y*s,r,r);}}}
}

/* -------------------------------- HUD ----------------------------------- */
static void draw_tape(void) {
    color(0,0,0);
    fill_rect(0,0,SW,15);
    double hdg = nose_bearing(plane_forward) * 180 / M_PI;
    if (hdg < 0) hdg += 360;
    int base = (int)floor(hdg/5)*5;
    color(255,255,255);
    for (int k = -11; k <= 11; k++) {
        int angle = base + k*5;
        double x = CX + (angle - hdg)*3.4;
        if (x <= 6 || x >= SW-6) continue;
        int mark = (angle + 360) % 360;
        line2(x, 0, x, mark % 10 == 0 ? 4 : 2);
        if (mark % 30 == 0) {
            char label[8];
            if (mark % 90 == 0) snprintf(label, sizeof(label), "%c", "NESW"[mark/90]);
            else snprintf(label, sizeof(label), "%d", mark/10);
            text_at(label, (int)(x - text_width(label)*.5), 4, FONT_NORMAL);
        }
    }
    color(255,220,0);
    Point2 marker[] = {{CX-4,15}, {CX+4,15}, {CX,10}};
    fill_polygon(marker, 3);
}
static void draw_adi(int x,int y,int s) {
    ClipRect previous_clip = clip;
    clip = (ClipRect){x, y, x + s, y + s};
    double horizontal=sqrt(plane_right.y*plane_right.y+plane_up.y*plane_up.y);
    double cx=x+s*.5,cy=y+s*.5;
    if (horizontal < .001 && plane_forward.y < 0) color(130,90,50);
    else color(90,150,225);
    fill_rect(x,y,s,s);
    if (horizontal >= .001) {
        double sr=-plane_right.y/horizontal,cr=plane_up.y/horizontal;
        double shift=plane_forward.y*s*.95,hx=cx+shift*sr,hy=cy+shift*cr,L=s*2;
        color(130,90,50);
        Point2 ground[] = {{hx-cr*L,hy+sr*L}, {hx+cr*L,hy-sr*L},
                           {hx+cr*L+sr*L,hy-sr*L+cr*L}, {hx-cr*L+sr*L,hy+sr*L+cr*L}};
        fill_polygon(ground, 4);
        color(255,255,255);line2(hx-cr*L,hy+sr*L,hx+cr*L,hy-sr*L);
    }
    color(255,220,0);line2(cx-14,cy,cx-5,cy);line2(cx+5,cy,cx+14,cy);line2(cx-1,cy,cx+1,cy);line2(cx,cy-1,cx,cy+1);
    clip = previous_clip;
    color(255,255,255);draw_rect(x,y,s,s);
}
static void draw_hud(void) {
    const PlaneDef *pl=&planes[current_plane];
    bool show_fuel = pl->fuel_mode != FUEL_UNTRACKED;
    draw_tape();
    draw_adi(6,SH-76,44);
    int bx=SW-16, by=34, bw=8, bh=70;
    int bar_center = bx + bw / 2;
    color(0,0,0);
    fill_rect(bar_center-12,by-12,24,bh+(show_fuel?35:14));
    color(255,255,255);
    text_at("THR",bar_center-text_width("THR")/2,by-11,FONT_NORMAL);
    draw_rect(bx,by,bw,bh);
    int fh=(int)floor((bh-1)*player.throttle);
    if (fh>0) {
        color(60,220,90);
        fill_rect(bx+1,by+bh-fh,bw-1,fh);
    }
    if (show_fuel) {
        char fuel[12] = "INF";
        if (pl->fuel_mode == FUEL_LIMITED)
            snprintf(fuel,sizeof(fuel),"%d%%",(int)floor(player.fuel/pl->fuel_capacity*100));
        color(255,255,255);
        text_at("FUEL",bar_center-text_width("FUEL")/2,by+bh+3,FONT_NORMAL);
        text_at(fuel,bar_center-text_width(fuel)/2,by+bh+13,FONT_NORMAL);
    }
    color(0,0,0);fill_rect(0,SH-28,SW,28);color(255,255,255);
    double agl=MAX(0,motion.altitude-pl->flight.wheel),mach=(double)motion.speed/motion.sound_speed;
    char a[120],b[90];
    if (pl->flight.engine == THRUST_VECTOR) {
        snprintf(a,sizeof(a),"SPD %.1f km/s  MACH %.2f  ALT %.1f km",motion.speed/1000,mach,motion.altitude/1000);
        snprintf(b,sizeof(b),"%s  VS %+.1f km/s  %s",pl->short_name,motion.vertical_speed/1000,qualities[quality].name);
    } else {
        snprintf(a,sizeof(a),"SPD %d km/h  MACH %.2f  ALT %d m  AGL %d m",
                 (int)floor(motion.speed*3.6),mach,(int)floor(motion.altitude),(int)floor(agl));
        snprintf(b,sizeof(b),"%s   VS %+d m/s   %s",pl->short_name,(int)floor(motion.vertical_speed+.5),qualities[quality].name);
    }
    text_at(a,6,SH-27,FONT_NORMAL);
    text_at(b,6,SH-15,FONT_NORMAL);
    double latitude, longitude;
    earth_coordinates(&aircraft, &latitude, &longitude);
    char coordinates[32];
    snprintf(coordinates, sizeof(coordinates), "%+.3f %+.3f", latitude*180/EARTH_PI, longitude*180/EARTH_PI);
    text_at(coordinates, SW-6-text_width(coordinates), SH-15, FONT_NORMAL);
    if (free_look_active || mouse_control) {
        const char *mode = free_look_active ? "FREE LOOK" : "TOUCHPAD";
        color(0,0,0);fill_rect(4,17,text_width(mode)+4,11);
        color(255,220,0);text_at(mode,6,18,FONT_NORMAL);
    }
    if (motion.altitude_hold || (motion.grounded && flight_input.brake)) {
        char status[32] = "BRAKES";
        if (motion.altitude_hold)
            snprintf(status, sizeof(status), "ALT HOLD %.0f m", motion.hold_altitude);
        color(0,0,0);fill_rect(4,30,text_width(status)+4,11);
        color(255,220,0);text_at(status,6,31,FONT_NORMAL);
    }
    if (earth_read_error()) {
        color(255,100,80);
        text_center("EARTH TILE READ ERROR", 18, FONT_BOLD);
    }
    if(!crashed&&!paused) {
        if(motion.stalled && frame_no%12<7) {color(255,60,60);text_center("STALL",24,FONT_BOLD);}
        else if(agl>.5 && agl<80+motion.speed*.5 && motion.vertical_speed<-12 && frame_no%12<7) {color(255,160,40);text_center("PULL UP",24,FONT_BOLD);}
        else if(pl->fuel_mode == FUEL_LIMITED && player.fuel<=0 && frame_no%16<8) {color(255,200,60);text_center("BURNOUT - GLIDING",24,FONT_BOLD);}
    }
    if(show_help) {
        color(0,0,0);fill_rect(24,26,SW-48,128);color(255,255,255);draw_rect(24,26,SW-48,128);
        text_center(pl->name,30,FONT_BOLD);text_at("+ / -  throttle     Up / Down  pitch",34,47,FONT_NORMAL);
        text_at("Left / Right  bank / steer   m touchpad",34,60,FONT_NORMAL);
        text_at("f free look   c altitude hold   hold b brake",34,73,FONT_NORMAL);
        text_at("v camera    g quality    esc menu",34,86,FONT_NORMAL);
        text_at("p change aircraft   l spawn location",34,99,FONT_NORMAL);
        text_at(pl->note,34,115,FONT_NORMAL);text_center("Press + to start",137,FONT_BOLD);
    }
    if(paused) {color(255,255,255);text_center("PAUSED",40,FONT_BOLD);}
    if(crashed) {color(0,0,0);fill_rect(40,60,SW-80,52);color(255,255,255);draw_rect(40,60,SW-80,52);color(255,80,80);text_center(crash_message,68,FONT_BOLD);color(255,255,255);text_center("Press r to try again",90,FONT_NORMAL);}
}

static void enter_spawn_editor(void) {
    double lat, lon;
    earth_coordinates(&aircraft, &lat, &lon);
    double altitude = motion.altitude < 50 ? 12000 : MIN(motion.altitude, 500000);
    snprintf(spawn_editor.input[0], SPAWN_FIELD_SIZE, "%.5f", lat*180/EARTH_PI);
    snprintf(spawn_editor.input[1], SPAWN_FIELD_SIZE, "%.5f", lon*180/EARTH_PI);
    snprintf(spawn_editor.input[2], SPAWN_FIELD_SIZE, "%.0f", altitude);
    spawn_editor.field = 0;
    spawn_editor.error = NULL;
    spawn_editor.replace = true;
    spawn_editor.active = true;
    flight_arrows_locked = true;
}

static void draw_spawn_editor(void) {
    static const char *const labels[] = {"Latitude (-90 to 90)", "Longitude (-180 to 180)", "Altitude (50 to 500000 m)"};
    color(11,23,38);
    fill_rect(0,0,SW,SH);
    color(235,245,255);
    text_center("SPAWN LOCATION", 20, FONT_BOLD);
    for (int i = 0; i < SPAWN_FIELDS; i++) {
        int y = 57+35*i;
        color(235,245,255);
        text_at(labels[i], 30, y, FONT_NORMAL);
        color(12,45,72);
        fill_rect(30, y+10, SW-60, 17);
        color(i == spawn_editor.field ? 255 : 100, i == spawn_editor.field ? 216 : 140, 100);
        draw_rect(30, y+10, SW-60, 17);
        color(255,255,255);
        text_at(spawn_editor.input[i], 37, y+15, FONT_NORMAL);
    }
    if (spawn_editor.error) {
        color(255,120,95);
        text_center(spawn_editor.error, 171, FONT_BOLD);
    }
    color(220,235,250);
    text_center("Tab / arrows select field. Type to replace.", 190, FONT_NORMAL);
    text_center("Del erases   Enter spawns   Esc cancels", 206, FONT_NORMAL);
}

static void submit_spawn(void) {
    static const double minimum[] = {-90, -180, 50}, maximum[] = {90, 180, 500000};
    static const char *const errors[] = {"Latitude must be -90 to 90.", "Longitude must be -180 to 180.",
                                        "Altitude must be 50 to 500000 m."};
    double values[SPAWN_FIELDS];
    for (int i = 0; i < SPAWN_FIELDS; i++) {
        const char *input = spawn_editor.input[i];
        char *end;
        values[i] = strtod(input, &end);
        if (end == input || *end || !isfinite(values[i]) || values[i] < minimum[i] || values[i] > maximum[i]) {
            spawn_editor.field = i;
            spawn_editor.replace = true;
            spawn_editor.error = errors[i];
            return;
        }
    }
    spawn = (SpawnPoint){values[0], values[1], values[2], 0};
    spawn_editor.active = false;
    reset_game();
}

/* ------------------------------- input ---------------------------------- */
static void configure_touchpad_scale(void) {
    const touchpad_info_t *info = touchpad_getinfo();
    if (info && info->width && info->height) {
        touchpad_x_scale = 2.0f / info->width;
        touchpad_y_scale = 2.0f / info->height;
    }
}

static void toggle_mouse_control(void) {
    if (mouse_control) {
        mouse_control = false;
        flight_arrows_locked = true;
        return;
    }
    configure_touchpad_scale();
    if (touchpad_x_scale > 0 && touchpad_y_scale > 0) mouse_control = true;
}

static void toggle_free_look(void) {
    free_look_active = !free_look_active;
    free_look_dragging = false;
    free_look_yaw = free_look_pitch = 0;
    if (free_look_active) {
        configure_touchpad_scale();
        /* Free look never consumes pilot arrow input. */
        flight_arrows_locked = false;
    }
}

static float touchpad_axis(uint16_t position, float scale) {
    /* Leave a neutral zone around the physical center of the pad. */
    const float dead_zone = .10f;
    float deflection = position * scale - 1.0f;
    float magnitude = fabsf(deflection) - dead_zone;
    return magnitude > 0 ? copysignf(MIN(1, magnitude * (1.0f / (1.0f - dead_zone))), deflection) : 0;
}

static void command_key(char key) {
    switch (key) {
    case '+':
    case '=':
        player.throttle = MIN(1, player.throttle + .1f);
        show_help = 0;
        break;
    case '-':
        player.throttle = MAX(0, player.throttle - .1f);
        break;
    case 'c':
        if (!paused && !crashed) flight_toggle_altitude_hold(&motion);
        break;
    case 'i':
        inverted = !inverted;
        break;
    case 'v':
        camera_distance = (camera_distance + 1) % 3;
        cam_dist = planes[current_plane].camera * camera_multipliers[camera_distance];
        break;
    case 'g':
        quality = (quality + 1) % QUALITY_COUNT;
        break;
    case 'p':
        current_plane = (current_plane + 1) % PLANE_COUNT;
        reset_game();
        break;
    case 'r':
        reset_game();
        break;
    case 'h':
        spawn = training_spawn;
        reset_game();
        break;
    case '\r':
        paused = !paused;
        break;
    }
}

typedef struct { int held; double until_repeat; } KeyState;

/* After changing screens, keys that are still down must not act on the new screen. While input_block
 * is counting down, pressed keys are marked as held (no event, no repeat) until they are released. */
static int input_block;
static void lock_input(void) { input_block = 2; }

static void poll_flight_axes(void) {
    static const FlightInput arrows[] = {
        [TPAD_ARROW_UP] = {.pitch = 1}, [TPAD_ARROW_UPRIGHT] = {.pitch = 1, .roll = 1},
        [TPAD_ARROW_RIGHT] = {.roll = 1}, [TPAD_ARROW_RIGHTDOWN] = {.pitch = -1, .roll = 1},
        [TPAD_ARROW_DOWN] = {.pitch = -1}, [TPAD_ARROW_DOWNLEFT] = {.pitch = -1, .roll = -1},
        [TPAD_ARROW_LEFT] = {.roll = -1}, [TPAD_ARROW_LEFTUP] = {.pitch = 1, .roll = -1},
        [TPAD_ARROW_CLICK] = {0}
    };
    if (paused || crashed) return;

    if (is_touchpad) {
        /* isKeyPressed would scan the same device again for each directional key. */
        touchpad_report_t report;
        if (touchpad_scan(&report)) return;
        if (free_look_active) {
            if (!input_block && report.contact && touchpad_x_scale > 0 && touchpad_y_scale > 0) {
                if (free_look_dragging) {
                    int dx = (int)report.x - (int)free_look_last_x;
                    int dy = (int)report.y - (int)free_look_last_y;
                    /* Ignore discontinuities from a finger lift/re-contact at the pad edge. */
                    if (abs(dx) < (int)(1.0f / touchpad_x_scale) / 2)
                        free_look_yaw = remainder(free_look_yaw - dx * touchpad_x_scale * 1.65, 2 * M_PI);
                    if (abs(dy) < (int)(1.0f / touchpad_y_scale) / 2)
                        free_look_pitch = clamp(free_look_pitch - dy * touchpad_y_scale * 1.35, -1.35, 1.35);
                }
                free_look_last_x = report.x;
                free_look_last_y = report.y;
                free_look_dragging = true;
            } else {
                free_look_dragging = false;
                if (!input_block && report.pressed && report.arrow < sizeof(arrows) / sizeof(arrows[0]))
                    flight_input = arrows[report.arrow];
            }
        } else if (mouse_control) {
            if (!input_block && report.contact) {
                flight_input.pitch = touchpad_axis(report.y, touchpad_y_scale);
                flight_input.roll = touchpad_axis(report.x, touchpad_x_scale);
            }
        } else if (report.pressed && report.arrow < sizeof(arrows) / sizeof(arrows[0])) {
            flight_input = arrows[report.arrow];
        }
    } else {
        flight_input.pitch = isKeyPressed(KEY_NSPIRE_UP) - isKeyPressed(KEY_NSPIRE_DOWN);
        flight_input.roll = isKeyPressed(KEY_NSPIRE_RIGHT) - isKeyPressed(KEY_NSPIRE_LEFT);
    }

    if (input_block || (!mouse_control && !free_look_active && flight_arrows_locked)) {
        flight_arrows_locked = flight_input.pitch != 0 || flight_input.roll != 0;
        flight_input = (FlightInput){0};
    }
    if (inverted) flight_input.pitch = -flight_input.pitch;
}

static int key_event(const t_key *key, KeyState *state, double repeat_period, double dt) {
    if (!isKeyPressed(*key)) {
        state->held = 0;
        return 0;
    }
    if (input_block) {
        state->held = 1;
        state->until_repeat = 1e9;
        return 0;
    }
    if (!state->held) {
        state->held = 1;
        state->until_repeat = 0.30;
        return 1;
    }
    if (repeat_period <= 0) return 0;
    state->until_repeat -= dt;
    if (state->until_repeat > 0) return 0;
    state->until_repeat += repeat_period;
    return 1;
}

/* ------------------------------- menus ---------------------------------- */
typedef enum { SCREEN_MAIN, SCREEN_GRAPHICS, SCREEN_TIME_OF_DAY, SCREEN_ROUTE,
               SCREEN_LANDMARKS, SCREEN_FLIGHT } Screen;
enum { AA_COUNT = 3 };
enum { MAIN_PLAY, MAIN_ROUTE, MAIN_LANDMARKS, MAIN_GRAPHICS, MAIN_EXIT, MAIN_BUTTONS };
enum {
    GRAPHICS_QUALITY, GRAPHICS_AA, GRAPHICS_FRAMESKIP, GRAPHICS_RESOLUTION,
    GRAPHICS_HAZE, GRAPHICS_DITHERING, GRAPHICS_CLOUD_DISTANCE, GRAPHICS_TIME_OF_DAY, GRAPHICS_BUTTONS
};
enum { TIME_HOUR, TIME_MINUTE, TIME_24H_CYCLE, TIME_APPLY, TIME_BUTTONS };
static Screen screen = SCREEN_MAIN;
static bool game_started, quit_requested, timer_paced, pacing_reset_needed = true;
static int menu_selection, graphics_selection;
static struct {
    int selected, row, target, direction, step;
    bool error;
} gallery;
static struct {
    int selection, hour, minute;
    bool cycle;
} time_editor;
static int aa_level = 0, frameskip = 1, low_res = 0;
static char cloud_distance_text[16] = "9000";
static bool cloud_distance_edit = false, cloud_distance_replace = true;  /* aa_level 0/1/2 = 1x/2x/4x */
static const char *const aa_names[AA_COUNT] = {"1x", "2x", "4x"};
static uint16_t menu_backdrop[SH][SW];

/* Plan Route: a helper globe looking straight down at (globe_latitude, globe_longitude) from
 * globe_altitude, north up. The crosshair in the middle picks the airport under it. */
static double globe_latitude = 0.6, globe_longitude = -1.6, globe_altitude = 9000000;
static bool route_dirty = true;
static int route_hover = -1;
static void draw_route_screen(void);

static void set_render_size(bool half) {
    view_w = half ? SW / 2 : SW;
    view_h = half ? SH / 2 : SH;
    view_cx = view_w / 2.0;
    view_cy = view_h / 2.0;
    view_focal = half ? FOCAL / 2 : FOCAL;
    clip = (ClipRect){0, 0, view_w, view_h};
}

static void full_clip(void) { clip = (ClipRect){0, 0, SW, SH}; }

static void text_scaled(const char *s, int x, int y, int scale, Font font) {
    for (; *s; s++, x += FONT_WIDTH * scale) {
        const char *glyph = MBCharSet8x6_definition[(uint8_t)*s];
        for (int col = 0; col < FONT_WIDTH; col++) {
            unsigned bits = (uint8_t)glyph[col];
            if (font == FONT_BOLD && col > 0) bits |= (uint8_t)glyph[col - 1];
            for (int row = 0; row < FONT_HEIGHT; row++)
                if (bits & (1u << row)) fill_rect(x + col * scale, y + row * scale, scale, scale);
        }
    }
}

/* The menu background is the planet seen from orbit, drawn once and kept. */
static void build_menu_backdrop(void) {
    Vec3 saved_pos = cam_pos;
    double saved_cyw = cyw, saved_syw = syw, saved_cpt = cpt, saved_spt = spt;
    int saved_quality = quality;
    quality = DEFAULT_QUALITY;
    set_render_size(false);
    cam_pos = v3(0, 1800000, 0);
    cyw = 1; syw = 0;
    cpt = cos(-0.55); spt = sin(-0.55);
    /* Light the planet from the side so the terminator and the atmosphere's glow show. */
    int saved_haze = atmosphere_haze;
    double saved_sun = sun_longitude;
    atmosphere_haze = 1;
    {
        double latitude, longitude;
        earth_coordinates(&aircraft, &latitude, &longitude);
        sun_longitude = longitude + 0.9;
    }
    prepare_atmosphere();
    draw_background();
    EarthCamera camera = flight_camera();
    draw_globe(&camera);
    atmosphere_haze = saved_haze;
    sun_longitude = saved_sun;
    /* Darken the left side so the title and buttons read clearly. */
    for (int y = 0; y < SH; y++)
        for (int x = 0; x < 260; x++) {
            unsigned weight = 13 - (unsigned)(x * 13 / 260);
            framebuffer[y][x] = mix565_rgb(framebuffer[y][x], draw_color_for(6, 12, 26), weight);
        }
    memcpy(menu_backdrop, framebuffer, sizeof(menu_backdrop));
    quality = saved_quality;
    cam_pos = saved_pos;
    cyw = saved_cyw; syw = saved_syw;
    cpt = saved_cpt; spt = saved_spt;
}

static void draw_button(int x, int y, int w, const char *label, const char *value, bool selected) {
    color(selected ? 24 : 10, selected ? 78 : 24, selected ? 130 : 44);
    fill_rect(x, y, w, 22);
    color(selected ? 255 : 80, selected ? 216 : 110, selected ? 100 : 140);
    draw_rect(x, y, w - 1, 21);
    if (selected) draw_rect(x + 1, y + 1, w - 3, 19);
    color(255, 255, 255);
    if (value) {
        text_at(label, x + 9, y + 7, FONT_NORMAL);
        text_at(value, x + w - 9 - text_width(value), y + 7, FONT_BOLD);
    } else {
        text_at(label, x + (w - text_width(label)) / 2, y + 7, FONT_BOLD);
    }
}

static void draw_title(const char *line1, const char *line2, int y) {
    const char *lines[2] = {line1, line2};
    for (int i = 0; i < 2 && lines[i]; i++) {
        color(0, 0, 0);
        text_scaled(lines[i], 22, y + 2 + 26 * i, 3, FONT_BOLD);
        color(255, 255, 255);
        text_scaled(lines[i], 20, y + 26 * i, 3, FONT_BOLD);
    }
}

static void graphics_value(int index, char *out, size_t size) {
    switch (index) {
    case GRAPHICS_QUALITY: snprintf(out, size, "%s", qualities[quality].name); break;
    case GRAPHICS_AA: snprintf(out, size, "%s", aa_names[aa_level]); break;
    case GRAPHICS_FRAMESKIP: snprintf(out, size, "%s", !timer_paced ? "N/A" : frameskip ? "On" : "Off"); break;
    case GRAPHICS_RESOLUTION: snprintf(out, size, "%s", low_res ? "160x120" : "320x240"); break;
    case GRAPHICS_HAZE: snprintf(out, size, "%s", atmosphere_haze ? "On" : "Off"); break;
    case GRAPHICS_DITHERING: snprintf(out, size, "%s", atmosphere_dithering ? "On" : "Off"); break;
    case GRAPHICS_CLOUD_DISTANCE: snprintf(out, size, "%.0f m", cloud_render_distance); break;
    case GRAPHICS_TIME_OF_DAY: {
        int minutes = local_solar_minutes();
        snprintf(out, size, "%02d:%02d >", minutes / MINUTES_PER_HOUR, minutes % MINUTES_PER_HOUR);
        break;
    }
    }
}

static void route_summary(char *out, size_t size);

static void draw_landmarks(void) {
    enum { TOP = 27, ROW_HEIGHT = 96, BOTTOM = TOP + 2 * ROW_HEIGHT };
    static const uint8_t easing[] = {0, 4, 15, 30, 48, 66, 81, 92, 96};
    unsigned count = earth_landmark_count();
    full_clip();
    color(8, 18, 33);
    fill_rect(0, 0, SW, SH);
    color(242, 248, 255);
    text_scaled("Landmarks", 10, 5, 2, FONT_BOLD);
    if (!count) {
        text_center("Copy landmarks.tns beside FlightSim", 105, FONT_NORMAL);
        text_center("Esc back", 225, FONT_NORMAL);
        return;
    }

    char position[26];
    snprintf(position, sizeof(position), "%d / %u", gallery.selected + 1, count);
    color(173, 194, 214);
    text_at(position, SW - 11 - text_width(position), 10, FONT_NORMAL);

    if (!gallery.direction && gallery.row != gallery.target) {
        gallery.direction = gallery.target > gallery.row ? 1 : -1;
        gallery.step = 0;
    }
    int scroll = gallery.row * ROW_HEIGHT + gallery.direction * easing[gallery.step];
    clip = (ClipRect){0, TOP, SW, BOTTOM};
    for (unsigned row = (unsigned)(scroll / ROW_HEIGHT); row * 2 < count; row++) {
        int y = TOP + (int)row * ROW_HEIGHT - scroll;
        if (y >= BOTTOM) break;
        for (unsigned col = 0; col < 2 && row * 2 + col < count; col++) {
            unsigned index = row * 2 + col;
            const LandmarkInfo *place = earth_landmark(index);
            int x = 9 + 154 * (int)col;
            color(16, 38, 61);
            fill_rect(x, y, 148, 90);
            for (int py = 0; py < LANDMARK_PREVIEW_H; py++) {
                int line = y + 2 + py;
                if (line >= TOP && line < BOTTOM)
                    memcpy(&framebuffer[line][x + 2], place->preview + py * LANDMARK_PREVIEW_W,
                           LANDMARK_PREVIEW_W * sizeof(uint16_t));
            }
            color(237, 246, 254);
            text_at(place->name, x + 5, y + 77, FONT_NORMAL);
            int country_x = x + 143 - text_width(place->country);
            if (country_x > x + 9 + text_width(place->name)) {
                color(156, 183, 210);
                text_at(place->country, country_x, y + 77, FONT_NORMAL);
            }
            bool selected = index == (unsigned)gallery.selected;
            color(selected ? 255 : 57, selected ? 223 : 87, selected ? 54 : 118);
            draw_rect(x, y, 147, 89);
        }
    }
    full_clip();
    if (gallery.direction && ++gallery.step == (int)(sizeof(easing) / sizeof(easing[0]))) {
        gallery.row += gallery.direction;
        gallery.direction = gallery.step = 0;
    }
    color(173, 194, 214);
    text_center(gallery.error ? "Unable to load this region   Esc back" :
                "Arrows select   Enter fly   Esc back", 225, FONT_NORMAL);
}

static void draw_cloud_distance_editor(void);
static void draw_menu(void) {
    if (screen == SCREEN_ROUTE) {  /* the planner redraws only when something changed */
        if (route_dirty) {
            draw_route_screen();
            route_dirty = false;
        }
        return;
    }
    if (screen == SCREEN_LANDMARKS) {
        draw_landmarks();
        return;
    }
    full_clip();
    memcpy(framebuffer, menu_backdrop, sizeof(framebuffer));
    if (screen == SCREEN_MAIN) {
        static const char *const names[MAIN_BUTTONS] = {"Play", "Plan Route", "Landmarks", "Graphics", "Exit"};
        draw_title("Ndless", "Flight", 16);
        for (int i = 0; i < MAIN_BUTTONS; i++)
            draw_button(20, 74 + 25 * i, 150, names[i], NULL, i == menu_selection);
        char route[48];
        route_summary(route, sizeof(route));
        color(255, 216, 100);
        text_at(route, 20, 205, FONT_NORMAL);
        color(200, 220, 240);
        text_at("Up/Down select   Enter OK", 20, 222, FONT_NORMAL);
    } else if (screen == SCREEN_GRAPHICS) {
        static const char *const names[GRAPHICS_BUTTONS] = {
            "Quality", "Anti Aliasing", "Frameskip", "Render Resolution", "Atmospheric Haze", "Dithering", "Cloud Distance", "Time of Day"
        };
        draw_title("Graphics", NULL, 12);
        for (int i = 0; i < GRAPHICS_BUTTONS; i++) {
            char value[16];
            graphics_value(i, value, sizeof(value));
            draw_button(20, 43 + 24 * i, 232, names[i], value, i == graphics_selection);
        }
        color(200, 220, 240);
        text_at("Up/Down select  Left/Right change", 20, 214, FONT_NORMAL);
        text_at("Enter edits Cloud Distance / Time  Esc back", 20, 226, FONT_NORMAL);
    } else {
        static const char *const names[TIME_BUTTONS] = {"Hour", "Minute", "24h Cycle", "Apply"};
        char hour[16], minute[16];
        snprintf(hour, sizeof(hour), "%02d", time_editor.hour);
        snprintf(minute, sizeof(minute), "%02d", time_editor.minute);
        const char *const values[TIME_BUTTONS] = {hour, minute, time_editor.cycle ? "On" : "Off", NULL};
        draw_title("Time of Day", NULL, 12);
        for (int i = 0; i < TIME_BUTTONS; i++) {
            draw_button(20, 46 + 26 * i, 232, names[i], values[i], i == time_editor.selection);
        }
        color(200, 220, 240);
        text_at("Up/Down select  Left/Right change", 20, 208, FONT_NORMAL);
        text_at("Enter on Apply  Esc cancel", 20, 220, FONT_NORMAL);
    }
}

static void open_main_menu(void) {
    screen = SCREEN_MAIN;
    menu_selection = 0;
    flight_arrows_locked = true;
    lock_input();
}

static void spawn_at_origin(void);

static void resume_flight(void) {
    if (route_changed && route_from >= 0) {   /* a route was planned: start at its origin airport */
        spawn_at_origin();
        route_changed = false;
    }
    screen = SCREEN_FLIGHT;
    game_started = true;
    pacing_reset_needed = true;
    flight_arrows_locked = true;
    lock_input();
    if (cloud_distance_edit) draw_cloud_distance_editor();
}

static void draw_cloud_distance_editor(void) {
    color(8, 20, 34); fill_rect(0, 0, SW, SH);
    color(240, 248, 255); text_center("CLOUD DISTANCE", 48, FONT_BOLD);
    text_center("Maximum cloud render distance (meters)", 82, FONT_NORMAL);
    color(12, 45, 72); fill_rect(45, 105, SW-90, 28);
    color(255, 216, 100); draw_rect(45, 105, SW-90, 28);
    color(255,255,255); text_center(cloud_distance_text, 113, FONT_BOLD);
    color(220,235,250); text_center("Type a number, then Enter to apply", 158, FONT_NORMAL);
    text_center("100 to 100000 m   Del erases   Esc cancels", 178, FONT_NORMAL);
}

static void poll_cloud_distance_editor(double dt, bool enter, bool escape) {
    if (escape) { cloud_distance_edit = false; lock_input(); return; }
    if (enter) {
        char *end = NULL; double value = strtod(cloud_distance_text, &end);
        if (end != cloud_distance_text && *end == '\0' && isfinite(value) && value >= 100 && value <= 100000) {
            cloud_render_distance = value; cloud_distance_edit = false; lock_input();
        }
        return;
    }
    static const t_key *const keys[] = {&KEY_NSPIRE_0,&KEY_NSPIRE_1,&KEY_NSPIRE_2,&KEY_NSPIRE_3,&KEY_NSPIRE_4,&KEY_NSPIRE_5,&KEY_NSPIRE_6,&KEY_NSPIRE_7,&KEY_NSPIRE_8,&KEY_NSPIRE_9,&KEY_NSPIRE_DEL};
    static const char chars[] = "0123456789\b";
    static KeyState states[sizeof(keys)/sizeof(keys[0])];
    for (unsigned i=0;i<sizeof(keys)/sizeof(keys[0]);i++) if (key_event(keys[i], &states[i], chars[i]=='\b'?.06:0, dt)) {
        size_t n=strlen(cloud_distance_text);
        if (chars[i]=='\b') { if(n) cloud_distance_text[n-1]='\0'; }
        else { if(cloud_distance_replace) { cloud_distance_text[0]='\0'; n=0; } if(n+1<sizeof(cloud_distance_text)) { cloud_distance_text[n]=chars[i]; cloud_distance_text[n+1]='\0'; } }
        cloud_distance_replace=false;
    }
}

static void change_graphics(int index, int direction) {
    switch (index) {
    case GRAPHICS_QUALITY: quality = (quality + direction + QUALITY_COUNT) % QUALITY_COUNT; break;
    case GRAPHICS_AA: aa_level = (aa_level + direction + AA_COUNT) % AA_COUNT; break;
    case GRAPHICS_FRAMESKIP: frameskip = !frameskip; break;
    case GRAPHICS_RESOLUTION: low_res = !low_res; break;
    case GRAPHICS_HAZE: atmosphere_haze = !atmosphere_haze; break;
    case GRAPHICS_DITHERING: atmosphere_dithering = !atmosphere_dithering; break;
    }
}

static void open_time_menu(void) {
    int minutes = local_solar_minutes();
    time_editor.selection = TIME_HOUR;
    time_editor.hour = minutes / MINUTES_PER_HOUR;
    time_editor.minute = minutes % MINUTES_PER_HOUR;
    time_editor.cycle = time_cycle;
    screen = SCREEN_TIME_OF_DAY;
    lock_input();
}


/* ------------------------------ route planner --------------------------- */
static void route_label(int index, char *out, size_t size) {
    AirportInfo airport;
    airport_info((uint32_t)index, &airport);
    snprintf(out, size, "%s %s", airport.ident, airport.name);
}

static double route_distance_km(void) {
    AirportInfo a, b;
    airport_info((uint32_t)route_from, &a);
    airport_info((uint32_t)route_to, &b);
    return airport_distance(a.latitude, a.longitude, b.latitude, b.longitude) / 1000;
}

static void route_summary(char *out, size_t size) {
    if (!ROUTE_ACTIVE) {
        snprintf(out, size, "No route planned");
        return;
    }
    AirportInfo a, b;
    airport_info((uint32_t)route_from, &a);
    airport_info((uint32_t)route_to, &b);
    snprintf(out, size, "%s > %s  %d km", a.ident, b.ident, (int)(route_distance_km() + .5));
}

/* Put the aircraft on the start of the origin airport's longest runway, pointing down it. */
static void spawn_at_origin(void) {
    AirportInfo airport;
    airport_info((uint32_t)route_from, &airport);
    double latitude = airport.latitude, longitude = airport.longitude, heading = 0;
    if (airport.runway_count > 0) {
        AirportRunway runway_end;
        airport_runway(&airport, 0, &runway_end);
        double dx = remainder(runway_end.he_longitude - runway_end.le_longitude, 2 * EARTH_PI) * cos(runway_end.le_latitude);
        double dz = runway_end.he_latitude - runway_end.le_latitude;
        heading = atan2(dx, dz);
        latitude = runway_end.le_latitude + cos(heading) * 30 / EARTH_RADIUS;
        longitude = runway_end.le_longitude + sin(heading) * 30 / (EARTH_RADIUS * MAX(.05, cos(runway_end.le_latitude)));
    }
    spawn = (SpawnPoint){latitude * 180 / EARTH_PI, longitude * 180 / EARTH_PI, 0, fmod(heading * 180 / EARTH_PI + 360, 360)};
    reset_game();
}

static void poll_route(double dt, bool enter, bool escape) {
    if (escape) {
        screen = SCREEN_MAIN;
        menu_selection = 1;
        lock_input();
        return;
    }
    if (input_block) return;
    bool changed = false;
    double speed = clamp(.5 * globe_altitude / EARTH_RADIUS, .003, .45) * dt;  /* radians per frame, faster when zoomed out */
    if (isKeyPressed(KEY_NSPIRE_LEFT))  { globe_longitude -= speed / MAX(cos(globe_latitude), .15); changed = true; }
    if (isKeyPressed(KEY_NSPIRE_RIGHT)) { globe_longitude += speed / MAX(cos(globe_latitude), .15); changed = true; }
    if (isKeyPressed(KEY_NSPIRE_UP))    { globe_latitude += speed; changed = true; }
    if (isKeyPressed(KEY_NSPIRE_DOWN))  { globe_latitude -= speed; changed = true; }
    if (isKeyPressed(KEY_NSPIRE_PLUS))  { globe_altitude /= 1.07; changed = true; }
    if (isKeyPressed(KEY_NSPIRE_MINUS)) { globe_altitude *= 1.07; changed = true; }
    globe_latitude = clamp(globe_latitude, -1.45, 1.45);
    globe_longitude = remainder(globe_longitude, 2 * EARTH_PI);
    globe_altitude = clamp(globe_altitude, 30000, 20000000);
    if (isKeyPressed(KEY_NSPIRE_DEL) && (route_from >= 0 || route_to >= 0)) {
        route_from = route_to = -1;
        changed = true;
    }
    if (enter && route_hover >= 0) {
        if (route_from < 0 || route_to >= 0) {  /* first pick, or starting over */
            route_from = route_hover;
            route_to = -1;
            route_changed = true;
        } else if (route_hover != route_from) {
            route_to = route_hover;
        }
        changed = true;
    }
    if (changed) route_dirty = true;
}

static void poll_menu(double dt, bool enter, bool escape) {
    static KeyState up_state, down_state, left_state, right_state;
    int up = key_event(&KEY_NSPIRE_UP, &up_state, 0.15, dt);
    int down = key_event(&KEY_NSPIRE_DOWN, &down_state, 0.15, dt);
    int left = key_event(&KEY_NSPIRE_LEFT, &left_state, 0.15, dt);
    int right = key_event(&KEY_NSPIRE_RIGHT, &right_state, 0.15, dt);
    if (screen == SCREEN_ROUTE) {
        poll_route(dt, enter, escape);
        return;
    }
    int move = down - up;
    int direction = right - left;

    switch (screen) {
    case SCREEN_MAIN:
        menu_selection = (menu_selection + move + MAIN_BUTTONS) % MAIN_BUTTONS;
        if (escape && game_started) {
            resume_flight();
        } else if (enter) {
            if (menu_selection == MAIN_PLAY) {
                resume_flight();
            } else if (menu_selection == MAIN_ROUTE) {
                screen = SCREEN_ROUTE;
                route_dirty = true;
                lock_input();
            } else if (menu_selection == MAIN_LANDMARKS) {
                screen = SCREEN_LANDMARKS;
                gallery.error = false;
                lock_input();
            } else if (menu_selection == MAIN_GRAPHICS) {
                screen = SCREEN_GRAPHICS;
                graphics_selection = 0;
            } else {
                quit_requested = true;
            }
        }
        break;
    case SCREEN_LANDMARKS: {
        if (escape) {
            screen = SCREEN_MAIN;
            menu_selection = MAIN_LANDMARKS;
            lock_input();
            break;
        }
        int count = (int)earth_landmark_count();
        if (!count) break;
        int row = gallery.selected / 2, col = gallery.selected & 1;
        int next = CLAMP(row + move, 0, (count - 1) / 2) * 2 + CLAMP(col + direction, 0, 1);
        next = MIN(next, count - 1);
        if (next != gallery.selected) gallery.error = false;
        gallery.selected = next;
        row = next / 2;
        if (row < gallery.target) gallery.target = row;
        if (row > gallery.target + 1) gallery.target = row - 1;
        if (enter) {
            const LandmarkInfo *place = earth_landmark((unsigned)next);
            if (!earth_select_landmark((unsigned)next)) {
                gallery.error = true;
                break;
            }
            spawn = (SpawnPoint){place->latitude, place->longitude, 1000, place->heading};
            route_changed = false;
            reset_game();
            resume_flight();
        }
        break;
    }
    case SCREEN_GRAPHICS:
        graphics_selection = (graphics_selection + move + GRAPHICS_BUTTONS) % GRAPHICS_BUTTONS;
        if (escape) {
            screen = SCREEN_MAIN;
        } else if (graphics_selection == GRAPHICS_TIME_OF_DAY) {
            if (enter) open_time_menu();
        } else if (graphics_selection == GRAPHICS_CLOUD_DISTANCE) {
            if (enter) { snprintf(cloud_distance_text, sizeof(cloud_distance_text), "%.0f", cloud_render_distance); cloud_distance_replace = true; cloud_distance_edit = true; lock_input(); }
        } else if (direction || enter) {
            change_graphics(graphics_selection, enter ? 1 : direction);
        }
        break;
    case SCREEN_TIME_OF_DAY:
        time_editor.selection = (time_editor.selection + move + TIME_BUTTONS) % TIME_BUTTONS;
        if (escape || (enter && time_editor.selection == TIME_APPLY)) {
            if (!escape) {
                fixed_solar_minutes = time_editor.hour * MINUTES_PER_HOUR + time_editor.minute;
                time_cycle = time_editor.cycle;
                set_local_solar_time(fixed_solar_minutes);
            }
            screen = SCREEN_GRAPHICS;
            lock_input();
        } else if (direction) {
            switch (time_editor.selection) {
            case TIME_HOUR: time_editor.hour = (time_editor.hour + direction + HOURS_PER_DAY) % HOURS_PER_DAY; break;
            case TIME_MINUTE:
                time_editor.minute = (time_editor.minute + direction + MINUTES_PER_HOUR) % MINUTES_PER_HOUR;
                break;
            case TIME_24H_CYCLE: time_editor.cycle = !time_editor.cycle; break;
            }
        }
        break;
    case SCREEN_ROUTE:   /* handled above */
    case SCREEN_FLIGHT:
        break;
    }
}

static void poll_spawn_editor(double dt, bool enter, bool escape) {
    if (escape) {
        spawn_editor.active = false;
        return;
    }
    if (enter) {
        submit_spawn();
        return;
    }

    static KeyState next, up, down;
    int tab = key_event(&KEY_NSPIRE_TAB, &next, 0, dt);
    int previous = key_event(&KEY_NSPIRE_UP, &up, 0, dt);
    int following = key_event(&KEY_NSPIRE_DOWN, &down, 0, dt);
    if (tab || previous || following) {
        int change = previous || (tab && isKeyPressed(KEY_NSPIRE_SHIFT)) ? -1 : 1;
        spawn_editor.field = (spawn_editor.field + change + SPAWN_FIELDS) % SPAWN_FIELDS;
        spawn_editor.replace = true;
        spawn_editor.error = NULL;
    }

    static const t_key *const input_keys[] = {
        &KEY_NSPIRE_0, &KEY_NSPIRE_1, &KEY_NSPIRE_2, &KEY_NSPIRE_3, &KEY_NSPIRE_4,
        &KEY_NSPIRE_5, &KEY_NSPIRE_6, &KEY_NSPIRE_7, &KEY_NSPIRE_8, &KEY_NSPIRE_9,
        &KEY_NSPIRE_PERIOD, &KEY_NSPIRE_NEGATIVE, &KEY_NSPIRE_MINUS, &KEY_NSPIRE_DEL
    };
    static const char characters[] = "0123456789.--\b";
    static KeyState states[sizeof(input_keys)/sizeof(input_keys[0])];
    char *input = spawn_editor.input[spawn_editor.field];
    for (unsigned i = 0; i < sizeof(input_keys)/sizeof(input_keys[0]); i++) {
        char key = characters[i];
        if (!key_event(input_keys[i], &states[i], key == '\b' ? .06 : 0, dt)) continue;
        size_t length = strlen(input);
        if (key == '\b') {
            if (length) input[length-1] = '\0';
        } else {
            if (spawn_editor.replace) input[length = 0] = '\0';
            if (length + 1 < SPAWN_FIELD_SIZE && (key != '-' || length == 0)) {
                input[length] = key;
                input[length+1] = '\0';
            }
        }
        spawn_editor.replace = false;
        spawn_editor.error = NULL;
    }
}

static void poll_controls_inner(double dt) {
    static KeyState location, enter_state, return_state, escape_state, mouse_state, free_look_state;
    bool open_location = key_event(&KEY_NSPIRE_L, &location, 0, dt);
    bool enter = key_event(&KEY_NSPIRE_ENTER, &enter_state, 0, dt);
    enter |= key_event(&KEY_NSPIRE_RET, &return_state, 0, dt);
    bool escape = key_event(&KEY_NSPIRE_ESC, &escape_state, 0, dt);
    bool toggle_mouse = key_event(&KEY_NSPIRE_M, &mouse_state, 0, dt);
    bool toggle_look = key_event(&KEY_NSPIRE_F, &free_look_state, 0, dt);
    if (cloud_distance_edit) { poll_cloud_distance_editor(dt, enter, escape); return; }
    if (screen != SCREEN_FLIGHT) {
        poll_menu(dt, enter, escape);
        return;
    }
    if (spawn_editor.active) {
        poll_spawn_editor(dt, enter, escape);
        return;
    }
    if (open_location) {
        enter_spawn_editor();
        return;
    }
    if (escape) {
        open_main_menu();
        return;
    }
    static const struct { const t_key *key; char command; double repeat; } commands[] = {
        {&KEY_NSPIRE_PLUS, '+', 0.06}, {&KEY_NSPIRE_EQU, '=', 0.06},
        {&KEY_NSPIRE_MINUS, '-', 0.06}, {&KEY_NSPIRE_C, 'c', 0},
        {&KEY_NSPIRE_I, 'i', 0}, {&KEY_NSPIRE_V, 'v', 0},
        {&KEY_NSPIRE_G, 'g', 0}, {&KEY_NSPIRE_P, 'p', 0},
        {&KEY_NSPIRE_R, 'r', 0}, {&KEY_NSPIRE_H, 'h', 0}
    };
    static KeyState command_states[sizeof(commands)/sizeof(commands[0])];
    for (size_t i = 0; i < sizeof(commands)/sizeof(commands[0]); i++)
        if (key_event(commands[i].key, &command_states[i], commands[i].repeat, dt))
            command_key(commands[i].command);
    if (enter) command_key('\r');
    if (toggle_mouse) toggle_mouse_control();
    if (toggle_look) toggle_free_look();
    poll_flight_axes();
    flight_input.brake = !input_block && !paused && !crashed && isKeyPressed(KEY_NSPIRE_B);
}

static void poll_controls(double dt) {
    flight_input = (FlightInput){0};
    poll_controls_inner(dt);
    if (input_block) input_block--;
}

/* -------------------------------- main ---------------------------------- */
static void initialize_game(void) {
    build_prop_model(&models[PLANE_PROP]);
    build_f18_model(&models[PLANE_F18]);
    build_x43_model(&models[PLANE_X43]);
    build_quasar_model(&models[PLANE_QUASAR]);
    build_darkstar_model(&models[PLANE_DARKSTAR]);
    quality = DEFAULT_QUALITY;
    current_plane = PLANE_PROP;
    spawn = training_spawn;
    runway = earth_frame(spawn.latitude*EARTH_PI/180, spawn.longitude*EARTH_PI/180);
    reset_game();
}

/* ------------------------------ post-processing ------------------------ */
/* Stretch the top-left (SW/2 x SH/2) image to the full screen, in place. Rows and columns are
 * processed from the end so no source pixel is overwritten before it is read. */
static void upscale_2x(void) {
    for (int y = SH / 2 - 1; y >= 0; y--) {
        const uint16_t *source = framebuffer[y];
        uint32_t *row0 = (uint32_t *)framebuffer[2 * y], *row1 = (uint32_t *)framebuffer[2 * y + 1];
        for (int x = SW / 2 - 1; x >= 0; x--) {
            uint32_t pair = source[x] * 0x10001u;
            row0[x] = pair;
            row1[x] = pair;
        }
    }
}

/* FXAA on the finished 3D view (the HUD is drawn afterwards so text stays sharp). It finds
 * edges from luminance, measures how far each stair-step runs along the edge, and blends the pixel
 * toward its neighbor across the edge by the matching amount, plus a small blur for lone
 * high-contrast pixels. Level 1 (2x) searches 4 pixels along an edge, level 2 (4x) searches 12
 * and reacts to lower contrast. */
static uint8_t aa_luma[SH][SW];
static uint16_t aa_rows[2][SW];
static int span_reciprocal[32], range_reciprocal[256];
enum {
    AA_BLOCK_WIDTH = 16, AA_BLOCK_HEIGHT = 8,
    AA_BLOCK_ROWS = (SH + AA_BLOCK_HEIGHT - 1) / AA_BLOCK_HEIGHT
};

static inline int luma565(unsigned c) {
    return (int)(((c >> 11) * 616 + ((c >> 5) & 63) * 600 + (c & 31) * 232) >> 8);
}

static inline int aa_threshold(int high, int min_contrast, int relative_shift) {
    return MAX(min_contrast, high >> relative_shift);
}

static unsigned aa_find_blocks(int top, int min_contrast, int relative_shift) {
    unsigned mask = 0;
    int first = MAX(0, top - 1), last = MIN(SH, top + AA_BLOCK_HEIGHT + 1);
    for (int left = 0, block = 0; left < SW; left += AA_BLOCK_WIDTH, block++) {
        int start = MAX(0, left - 1), end = MIN(SW, left + AA_BLOCK_WIDTH + 1);
        int low = 255, high = 0;
        for (int y = first; y < last; y++) {
            for (int x = start; x < end; x++) {
                int luma = aa_luma[y][x];
                low = MIN(low, luma);
                high = MAX(high, luma);
            }
            /* The border covers each pixel's four neighbors. Raising high cannot decrease
             * high minus the threshold, so the block test also bounds the relative cutoff. */
            if (high - low >= aa_threshold(high, min_contrast, relative_shift)) {
                mask |= 1u << block;
                break;
            }
        }
    }
    return mask;
}

static void fxaa(int level) {
    const int search = level == 1 ? 4 : 12;
    const int min_contrast = level == 1 ? 14 : 7;
    const int relative_shift = level == 1 ? 3 : 4;
    if (!span_reciprocal[1]) {
        for (int n = 1; n < 32; n++) span_reciprocal[n] = 65536 / n;
        for (int r = 1; r < 256; r++) range_reciprocal[r] = 65536 / r;
    }
    for (int y = 0; y < SH; y++)
        for (int x = 0; x < SW; x++) aa_luma[y][x] = (uint8_t)luma565(framebuffer[y][x]);

    unsigned blocks[AA_BLOCK_ROWS];
    for (int band = 0; band < AA_BLOCK_ROWS; band++)
        blocks[band] = aa_find_blocks(band * AA_BLOCK_HEIGHT, min_contrast, relative_shift);

    for (int y = 0; y < SH; y++) {
        unsigned mask = blocks[y / AA_BLOCK_HEIGHT];
        if (!mask) continue;
        /* Copy only rows that may be filtered. The previous row can still be in the framebuffer. */
        uint16_t *row = aa_rows[y & 1];
        memcpy(row, framebuffer[y], sizeof(aa_rows[0]));
        const uint16_t *above = row;
        if (y) above = blocks[(y - 1) / AA_BLOCK_HEIGHT] ? aa_rows[(y - 1) & 1] : framebuffer[y - 1];
        const uint16_t *below = y + 1 < SH ? framebuffer[y + 1] : row;
        const uint8_t *middle_luma = aa_luma[y];
        const uint8_t *north_luma = aa_luma[y ? y - 1 : y], *south_luma = aa_luma[y + 1 < SH ? y + 1 : y];
        for (int left = 0; mask; left += AA_BLOCK_WIDTH, mask >>= 1) {
            if (!(mask & 1)) continue;
            int right = MIN(SW, left + AA_BLOCK_WIDTH);
            for (int x = left; x < right; x++) {
                int west_x = x ? x - 1 : x, east_x = x + 1 < SW ? x + 1 : x;
                int m = middle_luma[x], n = north_luma[x], s = south_luma[x];
                int w = middle_luma[west_x], e = middle_luma[east_x];
                int high = MAX(MAX(m, n), MAX(MAX(s, w), e)), low = MIN(MIN(m, n), MIN(MIN(s, w), e));
                int range = high - low;
                if (range < aa_threshold(high, min_contrast, relative_shift)) continue;

                bool horizontal = abs(n + s - 2 * m) >= abs(w + e - 2 * m);
                int first_luma = horizontal ? n : w, second_luma = horizontal ? s : e;
                bool use_first = abs(first_luma - m) >= abs(second_luma - m);
                int opposite = use_first ? first_luma : second_luma;
                int gradient = abs(opposite - m);
                uint16_t opposite_color = horizontal ? (use_first ? above[x] : below[x])
                                                     : row[use_first ? west_x : east_x];
                int across_x = horizontal ? 0 : (use_first ? -1 : 1);
                int across_y = horizontal ? (use_first ? -1 : 1) : 0;
                int along_x = horizontal ? 1 : 0, along_y = horizontal ? 0 : 1;
                int sum = m + opposite;  /* twice the local average luminance */

                /* Walk both ways along the edge until the pair of pixels stops matching. */
                int distance[2] = {search, search}, end_delta[2] = {0, 0};
                for (int side = 0; side < 2; side++) {
                    int dir = side ? 1 : -1, px = x, py = y;
                    for (int k = 1; k <= search; k++) {
                        px += dir * along_x;
                        py += dir * along_y;
                        int ox = px + across_x, oy = py + across_y;
                        if (px < 0 || px >= SW || py < 0 || py >= SH || ox < 0 || ox >= SW || oy < 0 || oy >= SH) {
                            distance[side] = k;
                            break;
                        }
                        int delta = aa_luma[py][px] + aa_luma[oy][ox] - sum;
                        end_delta[side] = delta;
                        if (abs(delta) * 2 >= gradient) {
                            distance[side] = k;
                            break;
                        }
                    }
                }
                int near_side = distance[0] <= distance[1] ? 0 : 1;
                int nearest = distance[near_side], span = distance[0] + distance[1];
                int offset = 0;  /* in sixteenths of the way toward the opposite pixel */
                if ((end_delta[near_side] < 0) != (2 * m < sum))
                    offset = (8 * (span - 2 * nearest) * span_reciprocal[span]) >> 16;

                int diff = abs(n + s + w + e - 4 * m);
                int blur = (diff * 64 * range_reciprocal[range]) >> 16;
                if (blur > 256) blur = 256;
                int smooth = (blur * blur * (768 - 2 * blur)) >> 16;
                int subpixel = (((smooth * smooth) >> 8) * 3 >> 2) >> 4;
                if (subpixel > offset) offset = subpixel;
                if (offset > 0) framebuffer[y][x] = mix565_rgb(row[x], opposite_color, (unsigned)offset);
            }
        }
    }
}

/* ------------------------- route planner drawing ------------------------ */
static EarthCamera globe_camera(void) {
    EarthFrame frame = earth_frame(globe_latitude, globe_longitude);
    return (EarthCamera){.eye = vmul(frame.up, EARTH_RADIUS + globe_altitude), .right = frame.east,
                         .up = frame.north, .forward = vmul(frame.up, -1)};
}

/* Screen position of a point on the globe's surface; false if it is on the far side or behind the camera. */
static bool globe_project(const EarthCamera *camera, Vec3 unit, double *sx, double *sy) {
    Vec3 toward_eye = vmul(camera->forward, -1);
    if (vdot(unit, toward_eye) < EARTH_RADIUS / (EARTH_RADIUS + globe_altitude) + .0004) return false;
    Vec3 relative = vsub(vmul(unit, EARTH_RADIUS), camera->eye);
    double z = vdot(relative, camera->forward);
    if (z < 1) return false;
    *sx = SW / 2.0 + vdot(relative, camera->right) / z * FOCAL;
    *sy = SH / 2.0 - vdot(relative, camera->up) / z * FOCAL;
    return true;
}

static void globe_marker(double x, double y, int r, int g, int b, const char *label) {
    color(0, 0, 0);
    fill_arc(x, y, 6, 6);
    color(r, g, b);
    fill_arc(x, y, 4.5, 4.5);
    color(0, 0, 0);
    fill_arc(x, y, 2, 2);
    int width = text_width(label);
    int tx = (int)clamp(x - width / 2.0, 1, SW - width - 1), ty = (int)(y - 17);
    if (ty < 16) ty = (int)(y + 8);
    color(0, 0, 0);
    fill_rect(tx - 1, ty - 1, width + 2, FONT_HEIGHT + 1);
    color(r, g, b);
    text_at(label, tx, ty, FONT_BOLD);
}

static void draw_route_screen(void) {
    EarthCamera camera = globe_camera();
    set_render_size(low_res);
    {   /* space */
        uint32_t pair = (uint32_t)draw_color_for(2, 3, 9) * 0x10001u;
        for (int y = 0; y < VH; y++) {
            uint32_t *words = (uint32_t *)&framebuffer[y][0];
            for (int i = 0; i < VW / 2; i++) words[i] = pair;
        }
    }
    color(172, 200, 225);
    earth_draw(&framebuffer[0][0], SW, VW, VH, VFOCAL, &camera, EARTH_DRAW_DISTANCE, qualities[quality].level_offset, draw_color, NULL);
    full_clip();
    if (low_res) upscale_2x();

    /* Airports, with only the more important ones when zoomed out so the map stays readable. */
    route_hover = -1;
    if (airports_loaded) {
        AirportType minimum = globe_altitude > 4500000 ? AIRPORT_LARGE : globe_altitude > 900000 ? AIRPORT_MEDIUM : AIRPORT_SMALL;
        double distance = EARTH_RADIUS + globe_altitude;
        double alpha = atan(hypot(SW / 2.0, SH / 2.0) / FOCAL), ratio = distance * sin(alpha) / EARTH_RADIUS;
        double reach = (ratio >= 1 ? acos(EARTH_RADIUS / distance) : asin(ratio) - alpha) * 1.05;
        double half_longitude = cos(globe_latitude) < .05 ? EARTH_PI : MIN(EARTH_PI, reach / cos(globe_latitude));
        static uint32_t ids[2600];
        unsigned count = airports_in_box(globe_latitude, globe_longitude, reach, half_longitude, minimum, ids, 2600);
        double best = 14 * 14;
        for (int pass = 0; pass < 3; pass++) {   /* small first so large airports end up on top */
            for (unsigned i = 0; i < count; i++) {
                AirportInfo airport;
                airport_info(ids[i], &airport);
                if ((int)airport.type != pass) continue;
                double sx, sy;
                if (!globe_project(&camera, airport_unit(&airport), &sx, &sy)) continue;
                if (sx < 2 || sx > SW - 3 || sy < 15 || sy > SH - 3) continue;
                if (airport.type == AIRPORT_LARGE) {
                    color(0, 0, 0); fill_rect((int)sx - 2, (int)sy - 2, 5, 5);
                    color(255, 214, 64); fill_rect((int)sx - 1, (int)sy - 1, 3, 3);
                } else if (airport.type == AIRPORT_MEDIUM) {
                    color(0, 0, 0); fill_rect((int)sx - 1, (int)sy - 1, 3, 3);
                    color(96, 212, 255); fill_rect((int)sx, (int)sy, 1, 1);
                    fill_rect((int)sx - 1, (int)sy, 3, 1);
                } else {
                    color(255, 255, 255); fill_rect((int)sx, (int)sy, 1, 1);
                }
                double dx = sx - SW / 2.0, dy = sy - SH / 2.0, d2 = dx*dx + dy*dy;
                if (d2 < best) { best = d2; route_hover = (int)ids[i]; }
            }
        }
    }

    /* The route: a great-circle arc, then the two chosen airports. */
    if (airports_loaded && ROUTE_ACTIVE) {
        AirportInfo a, b;
        airport_info((uint32_t)route_from, &a);
        airport_info((uint32_t)route_to, &b);
        Vec3 pa = airport_unit(&a), pb = airport_unit(&b);
        double angle = acos(clamp(vdot(pa, pb), -1, 1)), px = 0, py = 0;
        bool have = false;
        color(70, 255, 255);
        for (int i = 0; i <= 64; i++) {
            double t = i / 64.0, sx, sy;
            Vec3 p = angle < 1e-6 ? pa : vadd(vmul(pa, sin((1 - t) * angle) / sin(angle)), vmul(pb, sin(t * angle) / sin(angle)));
            bool visible = globe_project(&camera, p, &sx, &sy);
            if (visible && have) line2(px, py, sx, sy);
            have = visible; px = sx; py = sy;
        }
    }
    if (airports_loaded) {
        double sx, sy;
        AirportInfo airport;
        if (route_from >= 0) {
            airport_info((uint32_t)route_from, &airport);
            if (globe_project(&camera, airport_unit(&airport), &sx, &sy)) globe_marker(sx, sy, 70, 230, 90, airport.ident);
        }
        if (route_to >= 0) {
            airport_info((uint32_t)route_to, &airport);
            if (globe_project(&camera, airport_unit(&airport), &sx, &sy)) globe_marker(sx, sy, 255, 90, 90, airport.ident);
        }
    }

    /* Crosshair. */
    color(255, 255, 255);
    fill_rect(SW / 2 - 9, SH / 2, 6, 1); fill_rect(SW / 2 + 4, SH / 2, 6, 1);
    fill_rect(SW / 2, SH / 2 - 9, 1, 6); fill_rect(SW / 2, SH / 2 + 4, 1, 6);

    /* Text: a bar on top, and a panel below with the picks and the distance. */
    color(0, 0, 0);
    fill_rect(0, 0, SW, 13);
    fill_rect(0, SH - 50, SW, 50);
    color(255, 255, 255);
    char line[80];
    if (globe_altitude >= 1000000) snprintf(line, sizeof(line), "PLAN ROUTE   HEIGHT %d km", (int)(globe_altitude / 1000));
    else snprintf(line, sizeof(line), "PLAN ROUTE   HEIGHT %.0f km", globe_altitude / 1000);
    text_at(line, 6, 3, FONT_NORMAL);
    if (!airports_loaded) {
        color(255, 120, 120);
        text_at("airports.tns not found (run make_airports.py)", 6, SH - 46, FONT_NORMAL);
    } else {
        char label[64];
        color(70, 230, 90);
        if (route_from >= 0) { route_label(route_from, label, sizeof(label)); snprintf(line, sizeof(line), "FROM %s", label); }
        else snprintf(line, sizeof(line), "FROM  (point at an airport, press Enter)");
        text_at(line, 6, SH - 48, FONT_NORMAL);
        color(255, 100, 100);
        if (route_to >= 0) { route_label(route_to, label, sizeof(label)); snprintf(line, sizeof(line), "TO   %s", label); }
        else snprintf(line, sizeof(line), "TO    %s", route_from >= 0 ? "(pick the destination)" : "(pick FROM first)");
        text_at(line, 6, SH - 37, FONT_NORMAL);
        color(70, 255, 255);
        if (ROUTE_ACTIVE) snprintf(line, sizeof(line), "DISTANCE %d km", (int)(route_distance_km() + .5));
        else if (route_hover >= 0) {
            AirportInfo hover;
            airport_info((uint32_t)route_hover, &hover);
            snprintf(line, sizeof(line), "%s%s%s, %s", hover.ident, hover.municipality[0] ? " - " : "", hover.municipality, hover.country);
        } else snprintf(line, sizeof(line), "Zoom in to see more airports");
        text_at(line, 6, SH - 26, FONT_NORMAL);
    }
    color(200, 220, 240);
    text_at("Arrows turn  +/- zoom  Enter pick  Del clear", 6, SH - 13, FONT_NORMAL);
    if (route_hover >= 0 && airports_loaded) {   /* name of the airport under the crosshair */
        AirportInfo hover;
        airport_info((uint32_t)route_hover, &hover);
        int width = text_width(hover.name);
        color(0, 0, 0);
        fill_rect(SW / 2 - width / 2 - 2, 15, width + 4, 11);
        color(255, 255, 255);
        text_at(hover.name, SW / 2 - width / 2, 17, FONT_BOLD);
    }
}

/* A marker for the route's destination, over the 3D view: a diamond on the airport, or an arrow at the
 * edge of the screen pointing toward it, with its code and the distance in kilometers. */
static void draw_route_marker(void) {
    if (!airports_loaded || !ROUTE_ACTIVE) return;
    AirportInfo destination;
    airport_info((uint32_t)route_to, &destination);
    Vec3 unit = airport_unit(&destination);
    double chord = vlen(vsub(unit, aircraft.up));
    double kilometers = 2 * asin(MIN(1.0, chord / 2)) * EARTH_RADIUS / 1000;

    Vec3 local = earth_local(&aircraft, vmul(unit, EARTH_RADIUS + 150));
    Vec3 c = cam_linear(vsub(local, cam_pos));
    const double left = 12, right = SW - 12, top = 22, bottom = SH - 36;
    double x, y;
    bool inside = false;
    if (c.z > 1) {
        x = CX + c.x / c.z * FOCAL;
        y = CY - c.y / c.z * FOCAL;
        inside = x >= left && x <= right && y >= top && y <= bottom;
    }
    double angle = 0;
    if (!inside) {   /* push the marker out to the edge of the screen, in the direction of the target */
        double dx = c.x, dy = -c.y;
        if (c.z <= 1 && fabs(dx) < 1e-9 && fabs(dy) < 1e-9) dy = -1;
        double length = sqrt(dx*dx + dy*dy);
        if (length < 1e-9) { dx = 0; dy = -1; length = 1; }
        dx /= length; dy /= length;
        double scale = MIN(fabs(dx) > 1e-6 ? (SW / 2.0 - 14) / fabs(dx) : 1e9, fabs(dy) > 1e-6 ? (SH / 2.0 - 46) / fabs(dy) : 1e9);
        x = CX + dx * scale;
        y = CY + dy * scale;
        angle = atan2(dy, dx);
    }
    Point2 shape[4];
    if (inside) {
        shape[0] = (Point2){x, y - 6}; shape[1] = (Point2){x + 5, y}; shape[2] = (Point2){x, y + 6}; shape[3] = (Point2){x - 5, y};
    } else {
        double ca = cos(angle), sa = sin(angle);
        shape[0] = (Point2){x + ca * 7, y + sa * 7};
        shape[1] = (Point2){x - ca * 5 - sa * 5, y - sa * 5 + ca * 5};
        shape[2] = (Point2){x - ca * 2, y - sa * 2};
        shape[3] = (Point2){x - ca * 5 + sa * 5, y - sa * 5 - ca * 5};
    }
    Point2 outline[4];
    for (int i = 0; i < 4; i++) outline[i] = (Point2){x + (shape[i].x - x) * 1.45, y + (shape[i].y - y) * 1.45};
    color(0, 0, 0);
    fill_polygon(outline, 4);
    color(255, 214, 64);
    fill_polygon(shape, 4);

    char text[40];
    if (kilometers < 10) snprintf(text, sizeof(text), "%s %.1f km", destination.ident, kilometers);
    else snprintf(text, sizeof(text), "%s %d km", destination.ident, (int)(kilometers + .5));
    int width = text_width(text);
    int tx = (int)clamp(x - width / 2.0, 2, SW - width - 2);
    int ty = (int)(y + (y > SH / 2 ? -22 : 10));
    color(0, 0, 0);
    fill_rect(tx - 2, ty - 1, width + 4, FONT_HEIGHT + 2);
    color(255, 214, 64);
    text_at(text, tx, ty, FONT_BOLD);
}

static void draw_frame(double dt) {
    if (spawn_editor.active) {
        draw_spawn_editor();
        return;
    }
    frame_no++;
    update_view(dt, false);
    set_render_size(low_res);
    prepare_atmosphere();
    draw_background();
    EarthCamera camera = flight_camera();
    draw_globe(&camera);
    draw_city(&camera);
    draw_clouds();
    draw_runway();
    draw_airports();
    draw_shadow();
    draw_trail();
    draw_plane();
    full_clip();
    if (low_res) upscale_2x();
    if (aa_level) fxaa(aa_level);
    draw_hud();
    draw_route_marker();
}

/* The CX OS leaves SP804 channel 2 at 0x900d0020 free-running at 32,768 Hz.
 * Read its low 16 bits without changing the OS timer or waiting for an IRQ. */
static const volatile uint32_t *const frame_timer = (const volatile uint32_t *)0x900d0020;
enum {
    TIMER_VALUE = 1, TIMER_CONTROL = 2,
    TIMER_MODE_MASK = 0xcd, TIMER_FREE_RUNNING = 0x80,
    FRAME_MS = 30, FRAME_TICKS = (32768 * FRAME_MS + 500) / 1000
};

static void wait_for_frame(uint16_t started) {
    uint16_t previous = started;
    unsigned unchanged_reads = 0;
    for (;;) {
        uint16_t now = (uint16_t)frame_timer[TIMER_VALUE];
        if ((uint16_t)(started - now) >= FRAME_TICKS) return;
        /* Keep running if this OS configuration stops the counter. */
        if (previous != now) {
            previous = now;
            unchanged_reads = 0;
        } else if (++unchanged_reads == 32768) {
            return;
        }
    }
}

/* Frameskip: the simulation advances in fixed 30 ms steps. When drawing is slower than that, run
 * several steps per drawn frame so the aircraft still moves in real time. */
enum { MAX_CATCH_UP_STEPS = 6 };
static uint16_t pace_last;
static unsigned pace_ticks;

static void reset_pacing(void) {
    pace_last = (uint16_t)frame_timer[TIMER_VALUE];
    pace_ticks = 0;
    pacing_reset_needed = false;
}

/* Blocks until at least one step is due and returns how many to run. */
static int wait_for_steps(void) {
    unsigned unchanged_reads = 0;
    for (;;) {
        uint16_t now = (uint16_t)frame_timer[TIMER_VALUE];
        pace_ticks += (uint16_t)(pace_last - now);
        if (now != pace_last) {
            unchanged_reads = 0;
        } else if (++unchanged_reads == 32768) {
            pace_ticks += FRAME_TICKS;  /* The counter looks stopped: assume a frame passed. */
            unchanged_reads = 0;
        }
        pace_last = now;
        if (pace_ticks >= FRAME_TICKS) break;
    }
    unsigned steps = pace_ticks / FRAME_TICKS;
    if (steps > MAX_CATCH_UP_STEPS) {
        steps = MAX_CATCH_UP_STEPS;
        pace_ticks = 0;
    } else {
        pace_ticks -= steps * FRAME_TICKS;
    }
    return (int)steps;
}

/* Files that live next to the program, such as earth_tiles.tns and airports.tns. */
static bool sibling_path(int argc, char **argv, const char *name, char *path, size_t size) {
    const char *program = argc > 0 ? argv[0] : "";
    const char *slash = strrchr(program, '/'), *backslash = strrchr(program, '\\');
    if (backslash && (!slash || backslash > slash)) slash = backslash;
    size_t prefix = slash ? (size_t)(slash - program) + 1 : 0, length = strlen(name) + 1;
    if (prefix + length > size) return false;
    memcpy(path, program, prefix);
    memcpy(path + prefix, name, length);
    return true;
}

static bool open_earth_atlas(int argc, char **argv) {
    char path[FILENAME_MAX];
    return sibling_path(argc, argv, "earth_tiles.tns", path, sizeof(path)) && earth_open(path);
}

static void open_city_pack(int argc, char **argv) {
    char path[FILENAME_MAX];
    if (sibling_path(argc, argv, "landmarks.tns", path, sizeof(path)) && earth_landmarks_open(path)) return;
    if (sibling_path(argc, argv, "nyc.tns", path, sizeof(path))) earth_city_open(path);
}

static bool open_airport_pack(int argc, char **argv) {
    char path[FILENAME_MAX];
    return sibling_path(argc, argv, "airports.tns", path, sizeof(path)) && airports_open(path);
}

int main(int argc, char **argv) {
    if (!open_earth_atlas(argc, argv)) {
        show_msgbox("FlightSim", "Cannot read earth_tiles.tns. Transfer both files from the same ZIP into one folder.");
        return 1;
    }
    open_city_pack(argc, argv);
    airports_loaded = open_airport_pack(argc, argv);   /* optional: without airports.tns the game still runs */
    if (!has_colors || !lcd_init(SCR_320x240_565)) {
        airports_close();
        earth_close();
        show_msgbox("FlightSim", "Could not initialize the color display.");
        return 1;
    }

    const bool paced = (frame_timer[TIMER_CONTROL] & TIMER_MODE_MASK) == TIMER_FREE_RUNNING;
    timer_paced = paced;
    const double dt = FRAME_MS / 1000.0;
    initialize_game();
    build_menu_backdrop();
    while (!quit_requested) {
        if (isKeyPressed(KEY_NSPIRE_CTRL) && isKeyPressed(KEY_NSPIRE_W)) break;
        uint16_t started = paced ? (uint16_t)frame_timer[TIMER_VALUE] : 0;

        if (screen != SCREEN_FLIGHT) {
            draw_menu();
            lcd_blit(framebuffer, SCR_320x240_565);
            if (paced) wait_for_frame(started);
            poll_controls(dt);
            continue;
        }

        if (paced && pacing_reset_needed) reset_pacing();
        if (paced && frameskip) {
            int steps = wait_for_steps();
            for (int i = 0; i < steps && screen == SCREEN_FLIGHT; i++) {
                poll_controls(dt);
                if (screen == SCREEN_FLIGHT && !spawn_editor.active) update_game(dt);
            }
            if (screen != SCREEN_FLIGHT) continue;
            draw_frame(steps * dt);
            lcd_blit(framebuffer, SCR_320x240_565);
        } else {
            draw_frame(dt);
            lcd_blit(framebuffer, SCR_320x240_565);
            if (paced) wait_for_frame(started);
            poll_controls(dt);
            if (screen == SCREEN_FLIGHT && !spawn_editor.active) update_game(dt);
        }
    }
    airports_close();
    earth_close();
    lcd_init(SCR_TYPE_INVALID);
    return 0;
}
