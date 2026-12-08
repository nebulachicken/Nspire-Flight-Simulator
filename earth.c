#include "atmosphere.h"
#include "earth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>

EarthFrame earth_frame(double latitude, double longitude) {
    double ca = cos(latitude), sa = sin(latitude), co = cos(longitude), so = sin(longitude);
    return (EarthFrame){v3(-so, 0, co), v3(ca * co, sa, ca * so), v3(-sa * co, ca, -sa * so)};
}

void earth_coordinates(const EarthFrame *frame, double *latitude, double *longitude) {
    *latitude = atan2(frame->up.y, sqrt(frame->up.x * frame->up.x + frame->up.z * frame->up.z));
    *longitude = atan2(-frame->east.x, frame->east.z);
}

double earth_move(EarthFrame *frame, double heading, double distance) {
    if (distance == 0) return heading;

    Vec3 course = vadd(vmul(frame->north, cos(heading)), vmul(frame->east, sin(heading)));
    double angle = distance / EARTH_RADIUS;
    double c = cos(angle), s = sin(angle);
    Vec3 direction = vsub(vmul(course, c), vmul(frame->up, s));
    frame->up = vnorm(vadd(vmul(frame->up, c), vmul(course, s)));

    /* Transport the course through the pole or the date line before measuring the new heading. */
    double horizontal = sqrt(frame->up.x * frame->up.x + frame->up.z * frame->up.z);
    if (horizontal > 1e-12)
        frame->east = v3(-frame->up.z / horizontal, 0, frame->up.x / horizontal);
    else
        frame->east = vnorm(vsub(frame->east, vmul(frame->up, vdot(frame->up, frame->east))));
    frame->north = vcross(frame->east, frame->up);
    return atan2(vdot(direction, frame->east), vdot(direction, frame->north));
}

enum {
    TILE_BITS = 6, TILE_EDGE = 1 << TILE_BITS,
    TILE_STRIDE = TILE_EDGE + 1, TILE_PIXELS = TILE_STRIDE * TILE_STRIDE,
    CACHE_TILES = 256, RESIDENT_MAX = 40, HINT_SLOTS = 2048,
    MAX_LEVELS = 16, HEADER_BYTES = 24, MASK_BYTES = 4, PALETTE_BYTES = 512, ENTRY_BYTES = 8,
    MAX_SCREEN_ROWS = 240, SCREEN_PATCH = 32, TEXEL_BITS = 12, TEXEL_UNIT = 1 << TEXEL_BITS,
    RECIPROCAL_BITS = 24
};

typedef struct { unsigned width, height, columns, first; bool present; } TextureLevel;
/* Tiles keep palette indices (one byte per texel); the palette is applied while sampling. */
typedef struct {
    unsigned id, stamp;
    int solid, solid_index;  /* solid >= 0: whole tile is one RGB565 color */
    uint8_t indices[TILE_PIXELS];
} Tile;

static FILE *atlas;
static uint8_t *tile_index;
static uint16_t palette[256];      /* brightened, used for drawing */
static uint16_t palette_raw[256];  /* as stored in the pack, used for water detection */
static TextureLevel levels[MAX_LEVELS];
static unsigned level_count, tile_clock;
/* Maps a requested level to the nearest level actually stored in the pack. */
static unsigned level_choice[MAX_LEVELS], finest_level;
static double footprint_limit[MAX_LEVELS], useful_footprint_limit[MAX_LEVELS], distance_limit[MAX_LEVELS];
static Tile cache[CACHE_TILES], resident[RESIDENT_MAX], *last_tile;
static bool resident_ready[RESIDENT_MAX];
static unsigned resident_first, resident_count;
static uint8_t cache_hint[HINT_SLOTS];
static int reciprocal[SCREEN_PATCH + 1];
static bool read_failed;

static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

void earth_close(void) {
    if (atlas) fclose(atlas);
    free(tile_index);
    atlas = NULL;
    tile_index = NULL;
    level_count = 0;
    resident_count = 0;
    last_tile = NULL;
}

static uint16_t brighten_channel(unsigned value, unsigned maximum, unsigned out_maximum) {
    double v = pow((double)value / maximum, EARTH_GAMMA) * EARTH_GAIN;
    if (v > 1) v = 1;
    return (uint16_t)(v * out_maximum + .5);
}

static void build_palettes(const uint8_t *stored) {
    for (unsigned i = 0; i < 256; i++) {
        uint16_t raw = stored[2 * i] | (uint16_t)stored[2 * i + 1] << 8;
        palette_raw[i] = raw;
        palette[i] = brighten_channel(raw >> 11, 31, 31) << 11 |
                     brighten_channel((raw >> 5) & 63, 63, 63) << 5 |
                     brighten_channel(raw & 31, 31, 31);
    }
}

bool earth_open(const char *path) {
    earth_close();
    atlas = fopen(path, "rb");
    if (!atlas) return false;
    /* FSEARTH1 stores every level. FSEARTH2 adds a mask of the levels present in the pack. */
    uint8_t header[HEADER_BYTES + MASK_BYTES], stored_palette[PALETTE_BYTES];
    if (fread(header, 1, HEADER_BYTES, atlas) != HEADER_BYTES) goto bad_atlas;
    bool v2 = !memcmp(header, "FSEARTH2", 8);
    if (!v2 && memcmp(header, "FSEARTH1", 8)) goto bad_atlas;
    unsigned header_bytes = HEADER_BYTES;
    unsigned mask = 0xffffffffu;
    if (v2) {
        if (fread(header + HEADER_BYTES, 1, MASK_BYTES, atlas) != MASK_BYTES) goto bad_atlas;
        mask = get_u32(header + HEADER_BYTES);
        header_bytes += MASK_BYTES;
    }
    if (fread(stored_palette, 1, PALETTE_BYTES, atlas) != PALETTE_BYTES) goto bad_atlas;

    unsigned width = get_u32(header + 8), height = get_u32(header + 12);
    level_count = get_u32(header + 16);
    if (width < 256 || width > 32768 || height != width / 2 || width % 2 ||
        level_count == 0 || level_count > MAX_LEVELS || get_u32(header + 20) != TILE_EDGE)
        goto bad_atlas;
    build_palettes(stored_palette);

    unsigned tile_count = 0;
    finest_level = MAX_LEVELS;
    for (unsigned i = 0; i < level_count; i++) {
        unsigned columns = (width + TILE_EDGE - 1) / TILE_EDGE;
        unsigned rows = (height + TILE_EDGE - 1) / TILE_EDGE;
        bool present = (mask >> i) & 1;
        levels[i] = (TextureLevel){width, height, columns, tile_count, present};
        if (present) {
            tile_count += columns * rows;
            if (finest_level == MAX_LEVELS) finest_level = i;
        }
        if ((width <= 256) != (i + 1 == level_count)) goto bad_atlas;
        width = (width + 1) / 2;
        height = (height + 1) / 2;
    }
    if (finest_level == MAX_LEVELS) goto bad_atlas;  /* A pack needs at least one level. */
    /* Missing levels fall back to the next coarser stored level, or the nearest finer one. */
    double range = EARTH_LOD_NEAR;
    for (unsigned i = 0; i < level_count; i++) {
        double scale = (double)levels[0].width / levels[i].width;
        footprint_limit[i] = 1.8 * scale;
        useful_footprint_limit[i] = EARTH_MAX_TEXELS_PER_PIXEL * scale;
        distance_limit[i] = range;
        range *= EARTH_LOD_STEP;
        unsigned pick = i;
        while (pick < level_count && !levels[pick].present) pick++;
        if (pick == level_count) {
            pick = i;
            while (!levels[pick].present) pick--;
        }
        level_choice[i] = pick;
    }
    /* The two coarsest stored levels are tiny and used everywhere far away: keep them in memory. */
    unsigned last = level_count - 1, before = last;
    while (!levels[last].present) last--;
    before = last;
    while (before > 0 && !levels[before - 1].present) before--;
    before = before > 0 ? before - 1 : last;
    resident_first = levels[before].first;
    resident_count = tile_count - resident_first;
    if (resident_count > RESIDENT_MAX) {
        resident_first = levels[last].first;
        resident_count = tile_count - resident_first;
        if (resident_count > RESIDENT_MAX) resident_count = 0;
    }
    for (unsigned i = 0; i < RESIDENT_MAX; i++) resident_ready[i] = false;
    for (int n = 1; n <= SCREEN_PATCH; n++) reciprocal[n] = (1 << RECIPROCAL_BITS) / n;

    size_t index_bytes = tile_count * ENTRY_BYTES;
    tile_index = malloc(index_bytes);
    if (!tile_index || fread(tile_index, 1, index_bytes, atlas) != index_bytes || fseek(atlas, 0, SEEK_END))
        goto bad_atlas;
    long length = ftell(atlas);
    uint32_t next_offset = header_bytes + PALETTE_BYTES + index_bytes;
    if (length < 0 || (unsigned long)length > 0x7fffffffUL || (uint32_t)length < next_offset)
        goto bad_atlas;
    for (unsigned i = 0; i < tile_count; i++) {
        const uint8_t *entry = tile_index + i * ENTRY_BYTES;
        uint32_t offset = get_u32(entry), size = get_u32(entry + 4);
        if (offset == 0) {
            if (size > 255) goto bad_atlas;
        } else {
            if (offset != next_offset || !size || size > TILE_PIXELS || size > (uint32_t)length - offset)
                goto bad_atlas;
            next_offset += size;
        }
    }
    if (next_offset != (uint32_t)length) goto bad_atlas;
    for (unsigned i = 0; i < CACHE_TILES; i++) cache[i].stamp = 0;
    for (unsigned i = 0; i < HINT_SLOTS; i++) cache_hint[i] = 0;
    tile_clock = 0;
    last_tile = NULL;
    read_failed = false;
    return true;

bad_atlas:
    earth_close();
    return false;
}

bool earth_read_error(void) { return read_failed; }

static void decode_tile(Tile *slot, unsigned id) {
    const uint8_t *entry = tile_index + id * ENTRY_BYTES;
    uint32_t offset = get_u32(entry), size = get_u32(entry + 4);
    slot->id = id;
    if (offset == 0) {
        slot->solid = palette[size];
        slot->solid_index = (int)size;
        return;
    }

    static uint8_t payload[TILE_PIXELS];
    slot->solid = -1;
    if (fseek(atlas, (long)offset, SEEK_SET)) goto unreadable;
    if (size == TILE_PIXELS) {
        if (fread(slot->indices, 1, size, atlas) != size) goto unreadable;
    } else {
        uLongf written = TILE_PIXELS;
        if (fread(payload, 1, size, atlas) != size ||
            uncompress(slot->indices, &written, payload, size) != Z_OK || written != TILE_PIXELS)
            goto unreadable;
    }
    return;

unreadable:
    read_failed = true;
    slot->solid = 0x742d;
    slot->solid_index = 0;
}

static Tile *load_tile(unsigned id) {
    if (last_tile && last_tile->id == id) return last_tile;
    unsigned slot_in_resident = id - resident_first;
    if (slot_in_resident < resident_count) {
        Tile *tile = &resident[slot_in_resident];
        if (!resident_ready[slot_in_resident]) {
            decode_tile(tile, id);
            resident_ready[slot_in_resident] = true;
        }
        return last_tile = tile;
    }

    unsigned hint = id & (HINT_SLOTS - 1);
    Tile *slot = &cache[cache_hint[hint]];
    if (slot->stamp && slot->id == id) {
        slot->stamp = ++tile_clock;
        return last_tile = slot;
    }
    slot = &cache[0];
    for (unsigned i = 0; i < CACHE_TILES; i++) {
        if (cache[i].stamp && cache[i].id == id) {
            cache_hint[hint] = (uint8_t)i;
            cache[i].stamp = ++tile_clock;
            return last_tile = &cache[i];
        }
        if (cache[i].stamp < slot->stamp) slot = &cache[i];
    }
    decode_tile(slot, id);
    slot->stamp = ++tile_clock;
    cache_hint[hint] = (uint8_t)(slot - cache);
    return last_tile = slot;
}

/* Interpolate separate RGB565 channels. The red and blue fields have enough space to share arithmetic. */
static inline uint16_t blend565(unsigned a, unsigned b, unsigned weight) {
    unsigned inverse = 16 - weight;
    unsigned red_blue = ((a & 0xf81f) * inverse + (b & 0xf81f) * weight + 0x4008) >> 4;
    unsigned green = ((a & 0x07e0) * inverse + (b & 0x07e0) * weight + 0x100) >> 4;
    return (red_blue & 0xf81f) | (green & 0x07e0);
}

/* The tile most recently used by a patch, so neighboring pixels skip the tile lookup. */
typedef struct { const Tile *tile; unsigned id; } TileRef;

static inline uint16_t sample(const TextureLevel *level, int period, int last_row, int x, int y,
                              bool nearest, TileRef *ref) {
    /* UV patches can straddle the date line by at most one wrap. */
    if (x < 0) x += period;
    else if (x >= period) x -= period;
    if (y < 0) y = 0;
    else if (y > last_row) y = last_row;
    unsigned u = x >> TEXEL_BITS, v = y >> TEXEL_BITS;
    unsigned id = level->first + (v >> TILE_BITS) * level->columns + (u >> TILE_BITS);
    if (id != ref->id) {
        ref->tile = load_tile(id);
        ref->id = id;
    }
    const Tile *tile = ref->tile;
    if (tile->solid >= 0) return tile->solid;

    unsigned within = (v & (TILE_EDGE - 1)) * TILE_STRIDE + (u & (TILE_EDGE - 1));
    const uint8_t *p = tile->indices + within;
    unsigned fx = (x >> (TEXEL_BITS - 4)) & 15, fy = (y >> (TEXEL_BITS - 4)) & 15;
    if (nearest) return palette[p[(fx >> 3) + (fy >> 3) * TILE_STRIDE]];
    uint16_t a = blend565(palette[p[0]], palette[p[1]], fx);
    uint16_t b = blend565(palette[p[TILE_STRIDE]], palette[p[TILE_STRIDE + 1]], fx);
    return blend565(a, b, fy);
}

bool earth_over_water(const EarthFrame *frame) {
    double latitude, longitude;
    earth_coordinates(frame, &latitude, &longitude);
    /* Use the finest level in the pack, and the stored colors rather than the brightened ones. */
    const TextureLevel *level = &levels[finest_level];
    int x = (int)(((longitude / (2 * EARTH_PI) + .5) * level->width - .5) * TEXEL_UNIT) + TEXEL_UNIT / 2;
    int y = (int)(((.5 - latitude / EARTH_PI) * level->height - .5) * TEXEL_UNIT) + TEXEL_UNIT / 2;
    int period = level->width << TEXEL_BITS;
    if (x < 0) x += period;
    else if (x >= period) x -= period;
    int last_row = (level->height - 1) << TEXEL_BITS;
    if (y < 0) y = 0;
    else if (y > last_row) y = last_row;
    unsigned u = x >> TEXEL_BITS, v = y >> TEXEL_BITS;
    const Tile *tile = load_tile(level->first + (v >> TILE_BITS) * level->columns + (u >> TILE_BITS));
    unsigned index = tile->solid >= 0 ? (unsigned)tile->solid_index :
        tile->indices[(v & (TILE_EDGE - 1)) * TILE_STRIDE + (u & (TILE_EDGE - 1))];
    uint16_t color = palette_raw[index];
    unsigned r = (color >> 11) * 8, g = ((color >> 5) & 63) * 4, b = (color & 31) * 8;
    /* The supplied photo uses dark blue for open water. A color image only gives an approximate shoreline. */
    return b > g + 3 && b > r + 7 && r < 32;
}

typedef struct { int begin, end; } Span;
typedef struct {
    double u, v, footprint, haze, distance;
    double sun_sin, cos_gamma;  /* sun elevation at the surface point; angle between view ray and sun */
} SurfacePoint;
typedef struct {
    uint16_t *pixels, haze_color;
    int stride, level_bias;
    const Atmosphere *atmo;
    double screen_cx, screen_cy, inverse_focal, footprint_scale, excess;
    double altitude_squared, cutoff, fade_scale, sun_at_eye;
    Vec3 center, sun_camera;
    const EarthCamera *camera;
    Span spans[MAX_SCREEN_ROWS];
} Projection;

/* Polynomial arctangent (error about 1e-5 rad, a few hundredths of a full-size texel). The
 * calculator has no FPU, so single precision here is much cheaper than libm's atan2. */
static inline float fast_atan2(double y_in, double x_in) {
    float x = (float)x_in, y = (float)y_in;
    float ax = fabsf(x), ay = fabsf(y);
    float high = ax > ay ? ax : ay, low = ax > ay ? ay : ax;
    if (high == 0) return 0;
    float t = low / high, t2 = t * t;
    float angle = t * (0.9998660f + t2 * (-0.3302995f + t2 * (0.1801410f + t2 * (-0.0851330f + t2 * 0.0208351f))));
    if (ay > ax) angle = 1.5707963f - angle;
    if (x < 0) angle = 3.1415927f - angle;
    return y < 0 ? -angle : angle;
}

static SurfacePoint trace_surface(const Projection *view, double x, double y) {
    double dx = (x - view->screen_cx) * view->inverse_focal;
    double dy = (view->screen_cy - y) * view->inverse_focal;
    double toward = view->center.x * dx + view->center.y * dy + view->center.z;
    double squared = 1 + dx * dx + dy * dy;
    double discriminant = toward * toward - squared * view->excess;
    double root = discriminant > 0 ? sqrt(discriminant) : 0;
    /* Stable near-surface root of the ray/sphere intersection. */
    double depth = view->excess / (toward + root);
    const EarthCamera *camera = view->camera;
    Vec3 ray = vadd(camera->forward, vadd(vmul(camera->right, dx), vmul(camera->up, dy)));
    Vec3 point = vadd(camera->eye, vmul(ray, depth));
    double horizontal = sqrt(point.x * point.x + point.z * point.z);
    double ray_length = sqrt(squared);
    double distance = depth * ray_length;
    double edge = root > 1 ? root : 1;
    double parallel_radius = horizontal > EARTH_RADIUS * .02 ? horizontal : EARTH_RADIUS * .02;
    double footprint = distance * view->footprint_scale / (edge * parallel_radius);
    double sun_sin = 0, cos_gamma = 0, haze = 0;
    if (view->atmo) {
        double sun_ray = view->sun_camera.x * dx + view->sun_camera.y * dy + view->sun_camera.z;
        sun_sin = view->sun_at_eye + depth * sun_ray * (1 / EARTH_RADIUS);
        if (view->atmo->haze_rate > 0) cos_gamma = sun_ray / ray_length;
    } else {
        double surface_squared = depth * depth * squared - view->altitude_squared;
        haze = fmax(0.0, fmin(1.0, (surface_squared - view->cutoff * .64) * view->fade_scale));
    }
    return (SurfacePoint){.u = fast_atan2(point.z, point.x) * (1 / (2 * EARTH_PI)) + .5,
                          .v = .5 - fast_atan2(point.y, horizontal) * (1 / EARTH_PI),
                          .footprint = footprint, .haze = haze, .distance = distance,
                          .sun_sin = sun_sin, .cos_gamma = cos_gamma};
}

static double unwrap(double u, double reference) {
    if (u - reference > .5) return u - 1;
    if (reference - u > .5) return u + 1;
    return u;
}

typedef struct { unsigned base, mip; } TextureDetail;

/* The selected level can only stay the same or get coarser as footprint or distance increases. */
static TextureDetail texture_detail(double footprint, double distance, int bias) {
    unsigned natural = 0;
    while (natural + 1 < level_count && footprint > footprint_limit[natural]) natural++;

    unsigned base = natural;
    while (base + 1 < level_count && distance > distance_limit[base]) base++;

    int target = (int)base + bias;
    if (bias < 0) {
        /* Finer presets stop at the detail a pixel can represent. */
        unsigned finest = natural;
        while (finest < base && footprint > useful_footprint_limit[finest]) finest++;
        if (target < (int)finest) target = (int)finest;
    }
    if (target < 0) target = 0;
    if (target >= (int)level_count) target = level_count - 1;
    return (TextureDetail){base, level_choice[target]};
}

#define DIVIDE(delta, scale) ((int)(((long long)(delta) * (scale)) >> RECIPROCAL_BITS))

static inline uint16_t light_pixel(uint16_t rgb, const AtmosphereLight *light) {
    return light ? light->r[rgb >> 11] | light->g[(rgb >> 5) & 63] | light->b[rgb & 31] : rgb;
}

static inline void put_sample(uint16_t *dest, int col, int w, int stride, uint16_t out) {
    dest[col] = out;
    if (stride == 2 && col + 1 < w) dest[col + 1] = out;
}

static void texture_patch(const Projection *view, int x, int y, int w, int h, unsigned mip,
                          const SurfacePoint corners[4], const AtmosphereLight *light, bool far_away) {
    const TextureLevel *level = &levels[mip];
    int u[4], v[4];
    for (int i = 0; i < 4; i++) {
        u[i] = (int)((corners[i].u * level->width - .5) * TEXEL_UNIT);
        v[i] = (int)((corners[i].v * level->height - .5) * TEXEL_UNIT);
    }
    int rows = h > 1 ? h - 1 : 1, cols = w > 1 ? w - 1 : 1;
    int row_scale = reciprocal[rows], col_scale = reciprocal[cols];  /* No divides in the loops. */
    int lu = u[0], lv = v[0], ru = u[1], rv = v[1];
    int left_du = DIVIDE(u[2] - u[0], row_scale), left_dv = DIVIDE(v[2] - v[0], row_scale);
    int right_du = DIVIDE(u[3] - u[1], row_scale), right_dv = DIVIDE(v[3] - v[1], row_scale);

    /* Texels per pixel decides the filter: one texel or more per pixel needs no interpolation, and
     * far away, where each pixel moves a fraction of a texel, every other pixel can be repeated. */
    int first_du = DIVIDE(ru - lu, col_scale), first_dv = DIVIDE(rv - lv, col_scale);
    int step = abs(first_du) > abs(first_dv) ? abs(first_du) : abs(first_dv);
    int left_step = abs(left_du) > abs(left_dv) ? abs(left_du) : abs(left_dv);
    if (left_step > step) step = left_step;
    bool nearest = step >= TEXEL_UNIT;
    int stride = far_away && step < TEXEL_UNIT / 2 ? 2 : 1;

    const int period = level->width << TEXEL_BITS, last_row = (level->height - 1) << TEXEL_BITS;
    const int tile_span = TILE_EDGE << TEXEL_BITS, tile_mask = TILE_EDGE - 1;
    TileRef ref = {NULL, ~0u};
    for (int row = 0; row < h; row++) {
        int tx = lu, ty = lv;
        int du = DIVIDE(ru - lu, col_scale), dv = DIVIDE(rv - lv, col_scale);
        int du_s = du * stride, dv_s = dv * stride;
        uint16_t *dest = view->pixels + (y + row) * view->stride + x;
        int col = 0;
        while (col < w) {
            /* UV patches can straddle the date line by at most one wrap; shifting tx keeps the row going. */
            if (tx < 0) tx += period;
            else if (tx >= period) tx -= period;
            int left = (w - col + stride - 1) / stride;  /* samples still to draw in this row */
            if (ty < 0 || ty > last_row || left < 3) {
                /* Rare cases (past the poles, last couple of pixels) take the plain per-pixel path. */
                uint16_t rgb = sample(level, period, last_row, tx, ty, nearest, &ref);
                put_sample(dest, col, w, stride, light_pixel(rgb, light));
                tx += du_s;
                ty += dv_s;
                col += stride;
                continue;
            }

            /* Count how many samples stay inside the current tile, then run them with no per-pixel checks. */
            int n = left;
            int x0 = tx & ~(tile_span - 1), x1 = x0 + tile_span < period ? x0 + tile_span : period;
            int y0 = ty & ~(tile_span - 1), y1 = y0 + tile_span < last_row + 1 ? y0 + tile_span : last_row + 1;
            if (du_s > 0) { int k = (x1 - tx + du_s - 1) / du_s; if (k < n) n = k; }
            else if (du_s < 0) { int k = (tx - x0) / -du_s + 1; if (k < n) n = k; }
            if (dv_s > 0) { int k = (y1 - ty + dv_s - 1) / dv_s; if (k < n) n = k; }
            else if (dv_s < 0) { int k = (ty - y0) / -dv_s + 1; if (k < n) n = k; }

            unsigned id = level->first + (unsigned)(ty >> (TEXEL_BITS + TILE_BITS)) * level->columns +
                          (unsigned)(tx >> (TEXEL_BITS + TILE_BITS));
            if (id != ref.id) {
                ref.tile = load_tile(id);
                ref.id = id;
            }
            const Tile *tile = ref.tile;
            if (tile->solid >= 0) {
                uint16_t out = light_pixel(tile->solid, light);
                for (int i = 0; i < n; i++) put_sample(dest, col + i * stride, w, stride, out);
            } else if (nearest) {
                for (int i = 0; i < n; i++) {
                    unsigned uu = (tx >> TEXEL_BITS) & tile_mask, vv = (ty >> TEXEL_BITS) & tile_mask;
                    unsigned fx = (tx >> (TEXEL_BITS - 4)) & 8, fy = (ty >> (TEXEL_BITS - 4)) & 8;
                    uint16_t rgb = palette[tile->indices[vv * TILE_STRIDE + uu + (fx >> 3) + (fy >> 3) * TILE_STRIDE]];
                    put_sample(dest, col + i * stride, w, stride, light_pixel(rgb, light));
                    tx += du_s;
                    ty += dv_s;
                }
                col += n * stride;
                continue;
            } else {
                for (int i = 0; i < n; i++) {
                    unsigned uu = (tx >> TEXEL_BITS) & tile_mask, vv = (ty >> TEXEL_BITS) & tile_mask;
                    unsigned fx = (tx >> (TEXEL_BITS - 4)) & 15, fy = (ty >> (TEXEL_BITS - 4)) & 15;
                    const uint8_t *p = tile->indices + vv * TILE_STRIDE + uu;
                    uint16_t top = blend565(palette[p[0]], palette[p[1]], fx);
                    uint16_t bottom = blend565(palette[p[TILE_STRIDE]], palette[p[TILE_STRIDE + 1]], fx);
                    uint16_t rgb = blend565(top, bottom, fy);
                    put_sample(dest, col + i * stride, w, stride, light_pixel(rgb, light));
                    tx += du_s;
                    ty += dv_s;
                }
                col += n * stride;
                continue;
            }
            tx += du_s * n;
            ty += dv_s * n;
            col += n * stride;
        }
        lu += left_du;
        lv += left_dv;
        ru += right_du;
        rv += right_dv;
    }
}

/* Use the same reciprocals as the texture sampler. Truncate toward zero so that a gradient
 * stays between its endpoints, including when it fades to fully transparent. */
static inline int haze_step(int delta, int scale) {
    return delta < 0 ? -DIVIDE(-delta, scale) : DIVIDE(delta, scale);
}

/* Interpolate opacity and premultiplied tint at full resolution. Scale the tint to fractional
 * RGB565 channel values at the corners, so the pixels already in the buffer can blend directly. */
static void blend_patch_haze(const Projection *view, int x, int y, int w, int h,
                             const SurfacePoint corners[4], const unsigned weights[4]) {
    if (!(weights[0] | weights[1] | weights[2] | weights[3])) return;
    enum {
        ALPHA, RED, GREEN, BLUE, CHANNELS,
        BLEND_BITS = 20, OPAQUE = 1 << BLEND_BITS, FRACTION = OPAQUE / ATMO_BLEND_ONE
    };
    const int axes = (w > 1 ? 1 : 0) | (h > 1 ? 2 : 0);
    int values[4][CHANNELS];
    for (int i = 0; i < 4; i++) {
        int source = i & axes;
        if (source != i) {
            memcpy(values[i], values[source], sizeof(values[i]));
            continue;
        }
        AtmosphereColor tint = view->atmo ? atmosphere_horizon_color(corners[i].sun_sin, corners[i].cos_gamma)
                                          : atmosphere_unpack565(view->haze_color);
        values[i][ALPHA] = weights[i] * FRACTION;
        values[i][RED] = ((tint.r * 31 * FRACTION + 127) / 255) * weights[i];
        values[i][GREEN] = ((tint.g * 63 * FRACTION + 127) / 255) * weights[i];
        values[i][BLUE] = ((tint.b * 31 * FRACTION + 127) / 255) * weights[i];
    }

    int row_scale = reciprocal[h > 1 ? h - 1 : 1];
    int col_scale = reciprocal[w > 1 ? w - 1 : 1];
    int *left = values[0], *right = values[1], left_step[CHANNELS], right_step[CHANNELS];
    for (int channel = 0; channel < CHANNELS; channel++) {
        left_step[channel] = haze_step(values[2][channel] - left[channel], row_scale);
        right_step[channel] = haze_step(values[3][channel] - right[channel], row_scale);
    }
    for (int row = 0; row < h; row++) {
        int sample[CHANNELS], step[CHANNELS];
        for (int channel = 0; channel < CHANNELS; channel++) {
            sample[channel] = left[channel];
            step[channel] = haze_step(right[channel] - left[channel], col_scale);
            left[channel] += left_step[channel];
            right[channel] += right_step[channel];
        }
        uint16_t *dest = view->pixels + (y + row) * view->stride + x;
        const uint8_t *thresholds = view->atmo && view->atmo->dither ? atmosphere_dither[(y + row) & 3] : NULL;
        for (int col = 0; col < w; col++) {
            unsigned rgb = dest[col];
            int transmission = OPAQUE - sample[ALPHA];
            int rounding = thresholds ? thresholds[(x + col) & 3] * (OPAQUE / 255) : OPAQUE / 2;
            unsigned r = ((rgb >> 11) * transmission + sample[RED] + rounding) >> BLEND_BITS;
            unsigned g = (((rgb >> 5) & 63) * transmission + sample[GREEN] + rounding) >> BLEND_BITS;
            unsigned b = ((rgb & 31) * transmission + sample[BLUE] + rounding) >> BLEND_BITS;
            dest[col] = (uint16_t)((r << 11) | (g << 5) | b);
            for (int channel = 0; channel < CHANNELS; channel++) sample[channel] += step[channel];
        }
    }
}

static void draw_patch(const Projection *view, int x, int y, int w, int h) {
    int x1 = x + w - 1, y1 = y + h - 1;
    int a = w > 1 ? w / 2 : w, b = h > 1 ? h / 2 : h;
    Span top = view->spans[y], bottom = view->spans[y1];
    if (x >= top.begin && x1 < top.end && x >= bottom.begin && x1 < bottom.end) {
        /* The visible region is convex, so four visible corners cover the entire patch. */
        SurfacePoint corners[4];
        corners[0] = trace_surface(view, x, y);
        corners[1] = w > 1 ? trace_surface(view, x1, y) : corners[0];
        corners[2] = h > 1 ? trace_surface(view, x, y1) : corners[0];
        corners[3] = w > 1 && h > 1 ? trace_surface(view, x1, y1) : w > 1 ? corners[1] : corners[2];
        SurfacePoint center = w > 1 || h > 1 ? trace_surface(view, (x + x1) * .5, (y + y1) * .5) : corners[0];

        /* Choose one texture level using the widest footprint and the patch center's distance. */
        double footprint = center.footprint;
        for (int i = 0; i < 4; i++) {
            if (corners[i].footprint > footprint) footprint = corners[i].footprint;
        }
        TextureDetail detail = texture_detail(footprint, center.distance, view->level_bias);

        corners[1].u = unwrap(corners[1].u, corners[0].u);
        corners[2].u = unwrap(corners[2].u, corners[0].u);
        corners[3].u = unwrap(corners[3].u, (corners[1].u + corners[2].u) * .5);
        double u = (corners[0].u + corners[1].u + corners[2].u + corners[3].u) * .25;
        double v = (corners[0].v + corners[1].v + corners[2].v + corners[3].v) * .25;
        double u_error = fabs(unwrap(center.u, u) - u) * levels[detail.base].width;
        double v_error = fabs(center.v - v) * levels[detail.base].height;
        bool near_pole = fabs(corners[1].u - corners[0].u) > .2 || fabs(corners[2].u - corners[0].u) > .2;
        /* Where the sun's light changes quickly (the terminator and twilight), small patches keep the
         * shading smooth instead of showing one flat step per patch. */
        bool lighting_ok = true;
        if (view->atmo && (w > 4 || h > 4)) {
            double low = fmin(fmin(corners[0].sun_sin, corners[1].sun_sin), fmin(corners[2].sun_sin, corners[3].sun_sin));
            double high = fmax(fmax(corners[0].sun_sin, corners[1].sun_sin), fmax(corners[2].sun_sin, corners[3].sun_sin));
            if (high > -0.31 && low < 0.62 && high - low > 0.06) lighting_ok = false;
        }
        if ((w == 1 && h == 1) || (!near_pole && u_error < .75 && v_error < .75 && lighting_ok)) {
            unsigned weights[4] = {0};
            if (view->atmo) {
                double rate = view->atmo->haze_rate;
                if (rate > 0) {
                    int axes = (w > 1 ? 1 : 0) | (h > 1 ? 2 : 0);
                    unsigned sum = 0;
                    for (int i = 0; i < 4; i++) {
                        int source = i & axes;
                        weights[i] = source == i ? atmosphere_haze_weight(corners[i].distance * rate) : weights[source];
                        sum += weights[i];
                    }
                    if (w > 4 || h > 4) {
                        /* Subdivide only where a linear gradient misses curvature in the haze. */
                        int center_weight = atmosphere_haze_weight(center.distance * rate);
                        if (abs(center_weight - (int)((sum + 2) / 4)) > 4) goto subdivide;
                    }
                }
            } else {
                for (int i = 0; i < 4; i++) weights[i] = (unsigned)(corners[i].haze * ATMO_BLEND_ONE + .5);
            }
            const AtmosphereLight *light = view->atmo ? atmosphere_ground_light(center.sun_sin) : NULL;
            texture_patch(view, x, y, w, h, detail.mip, corners, light, center.distance > EARTH_HALF_RES_DISTANCE);
            blend_patch_haze(view, x, y, w, h, corners, weights);
            return;
        }
    } else {
        int row = y;
        while (row <= y1 && (view->spans[row].begin > x1 || view->spans[row].end <= x ||
                              view->spans[row].begin == view->spans[row].end)) row++;
        if (row > y1) return;
    }

subdivide:
    draw_patch(view, x, y, a, b);
    if (w > a) draw_patch(view, x + a, y, w - a, b);
    if (h > b) draw_patch(view, x, y + b, a, h - b);
    if (w > a && h > b) draw_patch(view, x + a, y + b, w - a, h - b);
}

void earth_draw(uint16_t *pixels, int stride, int width, int height, double focal, const EarthCamera *camera,
                double draw_distance, int level_bias, uint16_t haze_color,
                const Atmosphere *atmosphere) {
    if (!atlas || height <= 0 || height > MAX_SCREEN_ROWS || width <= 0) return;
    double radius_squared = vdot(camera->eye, camera->eye);
    double radius = sqrt(radius_squared), altitude = radius - EARTH_RADIUS;
    double excess = radius_squared - EARTH_RADIUS * EARTH_RADIUS;
    if (excess <= 0) return;

    /* The draw limit is surface arc length. Its edge defines a tighter viewing cone than the horizon. */
    double angle = draw_distance / EARTH_RADIUS;
    double half_sin = sin(angle * .5);
    double cutoff = 4 * radius * EARTH_RADIUS * half_sin * half_sin;
    double cone = excess;
    if (radius * cos(angle) > EARTH_RADIUS) {
        double down = altitude + 2 * EARTH_RADIUS * half_sin * half_sin;
        cone = radius_squared * down * down / (altitude * altitude + cutoff);
    }
    Projection view = {
        .pixels = pixels, .stride = stride, .haze_color = haze_color,
        .level_bias = level_bias,
        .atmo = atmosphere,
        .screen_cx = (width - 1) * .5, .screen_cy = (height - 1) * .5, .inverse_focal = 1 / focal,
        .footprint_scale = levels[0].width * EARTH_RADIUS / (2 * EARTH_PI * focal),
        .excess = excess, .altitude_squared = altitude * altitude,
        .cutoff = cutoff, .fade_scale = 1.0 / (cutoff * .36), .camera = camera,
        .center = {-vdot(camera->eye, camera->right), -vdot(camera->eye, camera->up),
                   -vdot(camera->eye, camera->forward)}
    };
    if (atmosphere) {
        Vec3 sun = atmosphere->sun;
        view.sun_at_eye = vdot(sun, camera->eye) * (1 / EARTH_RADIUS);
        view.sun_camera = v3(vdot(sun, camera->right), vdot(sun, camera->up), vdot(sun, camera->forward));
    }

    /* Intersect the viewing cone with each row before casting any texture rays. */
    double qa = cone - view.center.x * view.center.x;
    if (qa <= 0) return;  /* The chase camera is horizontally centered over the globe. */
    for (int y = 0; y < height; y++) {
        double dy = (view.screen_cy - y) * view.inverse_focal;
        double toward = view.center.y * dy + view.center.z;
        double qb = view.center.x * toward;
        double qc = toward * toward - cone * (1 + dy * dy);
        double span_discriminant = qb * qb + qa * qc;
        if (toward <= 0 || span_discriminant < 0) continue;
        double extent = sqrt(span_discriminant);
        double left = width * .5 + focal * (qb - extent) / qa - .5;
        double right = width * .5 + focal * (qb + extent) / qa - .5;
        view.spans[y].begin = (int)ceil(fmin(width, fmax(0, left)));
        view.spans[y].end = (int)fmin(width, fmax(0, floor(right) + 1));
    }
    for (int y = 0; y < height; y += SCREEN_PATCH) {
        int h = height - y < SCREEN_PATCH ? height - y : SCREEN_PATCH;
        for (int x = 0; x < width; x += SCREEN_PATCH) {
            int w = width - x < SCREEN_PATCH ? width - x : SCREEN_PATCH;
            draw_patch(&view, x, y, w, h);
        }
    }
}
