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
    /* Transport the course through the pole or the date line before measuring the new heading. */
    earth_set_up(frame, vnorm(vadd(vmul(frame->up, c), vmul(course, s))));
    return atan2(vdot(direction, frame->east), vdot(direction, frame->north));
}

enum {
    TILE_BITS = 6, TILE_EDGE = 1 << TILE_BITS,
    TILE_STRIDE = TILE_EDGE + 1, TILE_PIXELS = TILE_STRIDE * TILE_STRIDE,
    CACHE_TILES = 256, RESIDENT_MAX = 40, HINT_SLOTS = 2048,
    MAX_LEVELS = 16, HEADER_BYTES = 24, MASK_BYTES = 4, PALETTE_BYTES = 512, ENTRY_BYTES = 8,
    MAX_SCREEN_ROWS = 240, SCREEN_PATCH = 32, TEXEL_BITS = 12, TEXEL_UNIT = 1 << TEXEL_BITS,
    RECIPROCAL_BITS = 24, CITY_HEADER_BYTES = 48, CITY_TILE_BASE = 1 << 20,
    MAX_CITY_BUILDINGS = 1000, CITY_CELL_METERS = 2048,
    MAX_LANDMARKS = 64, LANDMARK_HEADER = 24, LANDMARK_RECORD = 52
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
static struct {
    double *values;
    double focal;
    int width, height;
} ray_lengths;
static bool read_failed;
static const double city_view_distance = 240000.0;

static struct {
    FILE *file;
    bool owns_file;
    uint8_t *index;
    uint16_t colors[256];
    TextureLevel levels[MAX_LEVELS];
    unsigned level_count;
    double west, north, east, south, u_scale, v_scale, footprint_scale;
    Vec3 center;
    CityScenery scene;
} city;

typedef struct {
    LandmarkInfo info;
    CityVertex center;
    uint32_t start, end;
    bool failed;
} Landmark;

static struct {
    FILE *file;
    uint16_t *previews;
    Landmark places[MAX_LANDMARKS];
    unsigned count;
    int active;
} landmarks = {.active = -1};

static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static unsigned get_u16(const uint8_t *p) {
    return (unsigned)p[0] | (unsigned)p[1] << 8;
}

static void city_close(void) {
    if (!city.file) return;
    if (city.owns_file) fclose(city.file);
    free(city.index);
    free(city.scene.buildings);
    free(city.scene.cells);
    for (unsigned i = 0; i < CACHE_TILES; i++) {
        if (cache[i].id & CITY_TILE_BASE) cache[i].stamp = 0;
    }
    if (last_tile && (last_tile->id & CITY_TILE_BASE)) last_tile = NULL;
    memset(&city, 0, sizeof(city));
    landmarks.active = -1;
}

static void landmarks_close(void) {
    if (city.file && city.file == landmarks.file) city_close();
    if (landmarks.file) fclose(landmarks.file);
    free(landmarks.previews);
    landmarks.file = NULL;
    landmarks.previews = NULL;
    landmarks.count = 0;
}

void earth_close(void) {
    city_close();
    landmarks_close();
    if (atlas) fclose(atlas);
    free(tile_index);
    atlas = NULL;
    tile_index = NULL;
    level_count = 0;
    resident_count = 0;
    last_tile = NULL;
    free(ray_lengths.values);
    ray_lengths.values = NULL;
    ray_lengths.width = 0;
}

static uint16_t brighten_channel(unsigned value, unsigned maximum, unsigned out_maximum) {
    double v = pow((double)value / maximum, EARTH_GAMMA) * EARTH_GAIN;
    if (v > 1) v = 1;
    return (uint16_t)(v * out_maximum + .5);
}

static void build_palette(const uint8_t *stored, uint16_t *colors, uint16_t *raw_colors) {
    for (unsigned i = 0; i < 256; i++) {
        uint16_t raw = get_u16(stored + 2 * i);
        if (raw_colors) raw_colors[i] = raw;
        colors[i] = brighten_channel(raw >> 11, 31, 31) << 11 |
                     brighten_channel((raw >> 5) & 63, 63, 63) << 5 |
                     brighten_channel(raw & 31, 31, 31);
    }
}

static uint8_t *read_tile_index(FILE *input, unsigned count, uint32_t end) {
    size_t bytes = count * ENTRY_BYTES;
    long start = ftell(input);
    if (start < 0 || end < (uint32_t)start || bytes > end - (uint32_t)start) return NULL;
    uint8_t *index = malloc(bytes);
    if (!index) return NULL;
    if (fread(index, 1, bytes, input) != bytes) goto invalid;
    uint32_t next_offset = start + bytes;
    for (unsigned i = 0; i < count; i++) {
        const uint8_t *entry = index + i * ENTRY_BYTES;
        uint32_t offset = get_u32(entry), size = get_u32(entry + 4);
        if (offset == 0) {
            if (size > 255) goto invalid;
        } else {
            if (offset != next_offset || !size || size > TILE_PIXELS || size > end - offset)
                goto invalid;
            next_offset += size;
        }
    }
    if (next_offset != end) goto invalid;
    return index;

invalid:
    free(index);
    return NULL;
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
    build_palette(stored_palette, palette, palette_raw);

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

    if (fseek(atlas, 0, SEEK_END)) goto bad_atlas;
    long length = ftell(atlas);
    if (length < 0 || (unsigned long)length > 0x7fffffffUL ||
        fseek(atlas, header_bytes + PALETTE_BYTES, SEEK_SET))
        goto bad_atlas;
    tile_index = read_tile_index(atlas, tile_count, (uint32_t)length);
    if (!tile_index) goto bad_atlas;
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

static bool read_building(FILE *input, CityBuilding *building, int units) {
    uint8_t record[4], points[CITY_FOOTPRINT_VERTICES * 4];
    if (fread(record, 1, sizeof(record), input) != sizeof(record)) return false;
    unsigned count = get_u16(record), height = get_u16(record + 2);
    if (count < 3 || count > CITY_FOOTPRINT_VERTICES || height == 0 || height > 8000 ||
        fread(points, 4, count, input) != count) return false;

    building->vertices = count;
    building->height = height * .1f;
    for (unsigned i = 0; i < count; i++) {
        int x = (int16_t)get_u16(points + 4 * i) * units;
        int z = (int16_t)get_u16(points + 4 * i + 2) * units;
        float y = -(float)((double)x * x + (double)z * z) * (float)(.5 / EARTH_RADIUS);
        building->ground[i] = (CityVertex){x, y, z};
        building->center.x += x;
        building->center.y += y;
        building->center.z += z;
    }
    building->center.x /= count;
    building->center.y = building->center.y / count + building->height * .5f;
    building->center.z /= count;
    float radius_squared = 0;
    for (unsigned i = 0; i < count; i++) {
        const CityVertex p = building->ground[i];
        float x = p.x - building->center.x, z = p.z - building->center.z;
        float base = fabsf(p.y - building->center.y);
        float roof = fabsf(p.y + building->height - building->center.y);
        float y = base > roof ? base : roof;
        float squared = x * x + y * y + z * z;
        if (squared > radius_squared) radius_squared = squared;
    }
    building->radius = sqrtf(radius_squared);
    return true;
}

static unsigned city_cell_key(const CityBuilding *building) {
    unsigned x = (unsigned)(building->center.x + 65536) / CITY_CELL_METERS;
    unsigned z = (unsigned)(building->center.z + 65536) / CITY_CELL_METERS;
    return (z << 6) + x;
}

/* Regional data is stored in groups of 2 km cells. Legacy packs can contain shorter runs. */
static bool build_city_cells(CityScenery *scene) {
    scene->cells = malloc(scene->count * sizeof(*scene->cells));
    if (!scene->cells) return false;
    for (unsigned first = 0; first < scene->count;) {
        const CityBuilding *initial = &scene->buildings[first];
        unsigned key = city_cell_key(initial), next = first;
        float radius = initial->radius;
        CityVertex c = initial->center;
        float left = c.x - radius, bottom = c.y - radius, near = c.z - radius;
        float right = c.x + radius, top = c.y + radius, far = c.z + radius;
        do {
            const CityBuilding *building = &scene->buildings[next++];
            c = building->center;
            radius = building->radius;
            left = fminf(left, c.x - radius); right = fmaxf(right, c.x + radius);
            bottom = fminf(bottom, c.y - radius); top = fmaxf(top, c.y + radius);
            near = fminf(near, c.z - radius); far = fmaxf(far, c.z + radius);
        } while (next < scene->count && city_cell_key(&scene->buildings[next]) == key);
        float dx = right - left, dy = top - bottom, dz = far - near;
        scene->cells[scene->cell_count++] = (CityCell){
            .center = {(left + right) * .5f, (bottom + top) * .5f, (near + far) * .5f},
            .radius = sqrtf(dx * dx + dy * dy + dz * dz) * .5f,
            .first = first, .count = next - first
        };
        first = next;
    }
    return true;
}

static bool load_city(FILE *input, bool owns_file, uint32_t start, uint32_t end) {
    city_close();
    city.file = input;
    city.owns_file = owns_file;
    if (end < start || end - start < CITY_HEADER_BYTES + PALETTE_BYTES ||
        fseek(city.file, (long)start, SEEK_SET)) goto invalid;
    uint8_t header[CITY_HEADER_BYTES], stored_palette[PALETTE_BYTES];
    if (fread(header, 1, sizeof(header), city.file) != sizeof(header) ||
        fread(stored_palette, 1, sizeof(stored_palette), city.file) != sizeof(stored_palette)) goto invalid;
    bool v2 = !memcmp(header, "FSCITY02", 8);
    if (!v2 && memcmp(header, "FSCITY01", 8)) goto invalid;

    unsigned width = get_u32(header + 8), height = get_u32(header + 12);
    city.level_count = get_u32(header + 16);
    int32_t west = (int32_t)get_u32(header + 24), south = (int32_t)get_u32(header + 28);
    int32_t east = (int32_t)get_u32(header + 32), north = (int32_t)get_u32(header + 36);
    uint32_t building_offset = get_u32(header + 40);
    unsigned count = get_u32(header + 44);
    if (width < 32 || width > 4096 || height < 32 || height > 4096 || !city.level_count ||
        city.level_count > MAX_LEVELS || get_u32(header + 20) != TILE_EDGE ||
        west < -180000000 || east > 180000000 || south < -90000000 || north > 90000000 ||
        west >= east || south >= north || building_offset >= end ||
        !count || count > MAX_CITY_BUILDINGS || count > (end - building_offset) / 16) goto invalid;

    unsigned tiles = 0;
    for (unsigned i = 0; i < city.level_count; i++) {
        unsigned columns = (width + TILE_EDGE - 1) / TILE_EDGE;
        unsigned rows = (height + TILE_EDGE - 1) / TILE_EDGE;
        city.levels[i] = (TextureLevel){width, height, columns, CITY_TILE_BASE + tiles, true};
        tiles += columns * rows;
        if ((width <= 16 && height <= 16) != (i + 1 == city.level_count)) goto invalid;
        width = (width + 1) / 2;
        height = (height + 1) / 2;
    }
    city.index = read_tile_index(city.file, tiles, building_offset);
    if (!city.index || fseek(city.file, (long)building_offset, SEEK_SET)) goto invalid;
    city.scene.buildings = calloc(count, sizeof(CityBuilding));
    if (!city.scene.buildings) goto invalid;
    for (unsigned i = 0; i < count; i++) {
        if (!read_building(city.file, &city.scene.buildings[i], v2 ? 2 : 1)) goto invalid;
    }
    if (ftell(city.file) != (long)end) goto invalid;

    city.scene.count = count;
    if (!build_city_cells(&city.scene)) goto invalid;
    city.scene.frame = earth_frame(((double)south + north) * (EARTH_PI / 360000000),
                                  ((double)west + east) * (EARTH_PI / 360000000));
    city.center = vmul(city.scene.frame.up, EARTH_RADIUS);
    city.west = .5 + west / 360000000.0;
    city.east = .5 + east / 360000000.0;
    city.north = .5 - north / 180000000.0;
    city.south = .5 - south / 180000000.0;
    city.u_scale = 1 / (city.east - city.west);
    city.v_scale = 1 / (city.south - city.north);
    city.footprint_scale = fmax(city.levels[0].width * city.u_scale,
                                2 * city.levels[0].height * city.v_scale) / levels[0].width;
    build_palette(stored_palette, city.colors, NULL);
    return true;

invalid:
    city_close();
    return false;
}

bool earth_city_open(const char *path) {
    city_close();
    if (!atlas) return false;
    FILE *input = fopen(path, "rb");
    if (!input) return false;
    long length = fseek(input, 0, SEEK_END) ? -1 : ftell(input);
    if (length < 0 || (unsigned long)length > 0x7fffffffUL) {
        fclose(input);
        return false;
    }
    return load_city(input, true, 0, (uint32_t)length);
}

const CityScenery *earth_city_scenery(void) {
    return city.file ? &city.scene : NULL;
}

bool earth_landmarks_open(const char *path) {
    landmarks_close();
    if (!atlas) return false;
    landmarks.file = fopen(path, "rb");
    if (!landmarks.file) return false;
    FILE *input = landmarks.file;
    long length = fseek(input, 0, SEEK_END) ? -1 : ftell(input);
    if (length < LANDMARK_HEADER || (unsigned long)length > 0x7fffffffUL ||
        fseek(input, 0, SEEK_SET)) goto invalid;
    uint8_t header[LANDMARK_HEADER], record[LANDMARK_RECORD];
    if (fread(header, 1, sizeof(header), input) != sizeof(header) || memcmp(header, "FSLAND01", 8))
        goto invalid;
    unsigned count = get_u32(header + 8), preview_start = get_u32(header + 20);
    if (!count || count > MAX_LANDMARKS || get_u32(header + 12) != LANDMARK_PREVIEW_W ||
        get_u32(header + 16) != LANDMARK_PREVIEW_H ||
        preview_start != LANDMARK_HEADER + count * LANDMARK_RECORD) goto invalid;

    unsigned pixels = count * LANDMARK_PREVIEW_W * LANDMARK_PREVIEW_H;
    uint32_t next_offset = preview_start + pixels * 2;
    if (next_offset >= (uint32_t)length) goto invalid;
    for (unsigned i = 0; i < count; i++) {
        if (fread(record, 1, sizeof(record), input) != sizeof(record)) goto invalid;
        Landmark *place = &landmarks.places[i];
        int32_t lat = (int32_t)get_u32(record + 32), lon = (int32_t)get_u32(record + 36);
        unsigned heading = get_u32(record + 40);
        uint32_t start = get_u32(record + 44), bytes = get_u32(record + 48);
        if (!memchr(record, 0, 28) || !record[0] || !memchr(record + 28, 0, 4) ||
            lat < -90000000 || lat > 90000000 || lon < -180000000 || lon > 180000000 ||
            heading >= 360000 || start != next_offset || bytes < CITY_HEADER_BYTES ||
            bytes > (uint32_t)length - start) goto invalid;
        memcpy(place->info.name, record, 28);
        memcpy(place->info.country, record + 28, 4);
        place->info.latitude = lat / 1000000.0;
        place->info.longitude = lon / 1000000.0;
        place->info.heading = heading / 1000.0;
        Vec3 center = vmul(earth_frame(lat * (EARTH_PI / 180000000),
                                      lon * (EARTH_PI / 180000000)).up, EARTH_RADIUS);
        place->center = (CityVertex){center.x, center.y, center.z};
        place->start = start;
        place->end = next_offset = start + bytes;
        place->failed = false;
    }
    if (next_offset != (uint32_t)length) goto invalid;
    landmarks.previews = malloc(pixels * sizeof(uint16_t));
    if (!landmarks.previews || fread(landmarks.previews, sizeof(uint16_t), pixels, input) != pixels)
        goto invalid;
    for (unsigned i = 0; i < count; i++)
        landmarks.places[i].info.preview = landmarks.previews + i * LANDMARK_PREVIEW_W * LANDMARK_PREVIEW_H;
    landmarks.count = count;
    return true;

invalid:
    landmarks_close();
    return false;
}

unsigned earth_landmark_count(void) { return landmarks.count; }

const LandmarkInfo *earth_landmark(unsigned index) {
    return index < landmarks.count ? &landmarks.places[index].info : NULL;
}

bool earth_select_landmark(unsigned index) {
    if (index >= landmarks.count) return false;
    if (landmarks.active == (int)index) return true;
    Landmark *place = &landmarks.places[index];
    if (place->failed) return false;
    if (!load_city(landmarks.file, false, place->start, place->end)) {
        place->failed = true;
        read_failed = true;
        return false;
    }
    landmarks.active = (int)index;
    return true;
}

static void select_near_landmark(Vec3 eye) {
    CityVertex camera = {eye.x, eye.y, eye.z};
    float best = 160000.0f * 160000.0f;
    int index = -1;
    for (unsigned i = 0; i < landmarks.count; i++) {
        const Landmark *place = &landmarks.places[i];
        if (place->failed) continue;
        float x = camera.x - place->center.x, y = camera.y - place->center.y, z = camera.z - place->center.z;
        float distance = x*x + y*y + z*z;
        if (landmarks.active == (int)i) distance *= .86f; /* Keep the loaded region near a tie. */
        if (distance < best) {
            index = (int)i;
            best = distance;
        }
    }
    if (index >= 0) earth_select_landmark((unsigned)index);
}

bool earth_read_error(void) { return read_failed; }

static void decode_tile(Tile *slot, unsigned id) {
    bool regional = id & CITY_TILE_BASE;
    FILE *input = regional ? city.file : atlas;
    const uint16_t *colors = regional ? city.colors : palette;
    const uint8_t *entry = regional ? city.index + (id - CITY_TILE_BASE) * ENTRY_BYTES
                                   : tile_index + id * ENTRY_BYTES;
    uint32_t offset = get_u32(entry), size = get_u32(entry + 4);
    slot->id = id;
    if (offset == 0) {
        slot->solid = colors[size];
        slot->solid_index = (int)size;
        return;
    }

    static uint8_t payload[TILE_PIXELS];
    slot->solid = -1;
    if (fseek(input, (long)offset, SEEK_SET)) goto unreadable;
    if (size == TILE_PIXELS) {
        if (fread(slot->indices, 1, size, input) != size) goto unreadable;
    } else {
        uLongf written = TILE_PIXELS;
        if (fread(payload, 1, size, input) != size ||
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

static inline uint16_t sample(const TextureLevel *level, const uint16_t *colors,
                              int last_row, int x, int y, bool nearest, TileRef *ref) {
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
    if (nearest) return colors[p[(fx >> 3) + (fy >> 3) * TILE_STRIDE]];
    uint16_t a = blend565(colors[p[0]], colors[p[1]], fx);
    uint16_t b = blend565(colors[p[TILE_STRIDE]], colors[p[TILE_STRIDE + 1]], fx);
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
typedef struct { double u, v; } TexturePoint;
enum {
    DRAW_TEXTURE = 1, DRAW_HAZE = 2,
    HAZE_ALPHA = 0, HAZE_RED, HAZE_GREEN, HAZE_BLUE, HAZE_CHANNELS,
    HAZE_BITS = 20, HAZE_ONE = 1 << HAZE_BITS, HAZE_UNIT = HAZE_ONE / ATMO_BLEND_ONE
};
typedef struct {
    TexturePoint uv;
    double footprint, distance, sun_sin;
    double sunlight, ray_length;
    int haze[HAZE_CHANNELS];
    bool has_haze_tint;
} SurfacePoint;
typedef struct {
    Vec3 ray;
    double norm, toward, sunlight;
} RayAxis;

/* A patch samples integer corners and integer or half-integer midpoints. Rows are
 * reused across the frame and columns across a strip of patches. */
static RayAxis ray_rows[2 * MAX_SCREEN_ROWS - 1], ray_columns[2 * SCREEN_PATCH - 1];
static uint8_t ray_row_ready[2 * MAX_SCREEN_ROWS - 1], ray_column_ready[2 * SCREEN_PATCH - 1];

typedef struct {
    uint16_t *pixels;
    double *ray_lengths;
    int stride, width, height, level_bias, column_origin;
    bool city_near;
    const Atmosphere *atmo;
    AtmosphereColor flat_haze;
    double screen_cx, screen_cy, inverse_focal, footprint_scale, excess;
    double altitude_squared, fade_start, fade_scale, sun_at_eye;
    Vec3 center, sun_camera;
    const EarthCamera *camera;
    Span spans[MAX_SCREEN_ROWS];
    unsigned haze_rounding[4][4];
} Projection;

static double *prepare_ray_lengths(int width, int height, double focal) {
    if (width != ray_lengths.width || height != ray_lengths.height || focal != ray_lengths.focal) {
        free(ray_lengths.values);
        ray_lengths.width = width;
        ray_lengths.height = height;
        ray_lengths.focal = focal;
        ray_lengths.values = (size_t)width <= SIZE_MAX / sizeof(double) / (size_t)height
            ? calloc((size_t)width * height, sizeof(double)) : NULL;
    }
    return ray_lengths.values;
}

static inline double surface_ray_length(const Projection *view, int x2, int y2, double squared) {
    if (!view->ray_lengths) return sqrt(squared);
    /* Mirroring around the viewport center changes the signs of dx and dy only.
     * Fill entries as patches need them, including their half-pixel midpoints. */
    int x = abs(x2 - (view->width - 1)), y = abs(y2 - (view->height - 1));
    double *cached = view->ray_lengths + (size_t)y * view->width + x;
    if (*cached == 0) *cached = sqrt(squared);
    return *cached;
}

/* The original polynomial is sized for the globe. Near the city use a few more terms
 * so the aerial image and building footprints line up within a small part of a texel. */
static inline float fast_atan2(double y_in, double x_in, bool precise) {
    float x = (float)x_in, y = (float)y_in;
    float ax = fabsf(x), ay = fabsf(y);
    float high = ax > ay ? ax : ay, low = ax > ay ? ay : ax;
    if (high == 0) return 0;
    float t = low / high, t2 = t * t;
    float polynomial;
    if (precise) {
        float tail = 0.098688655f + t2 * (-0.058829755f + t2 * (0.023780519f - t2 * 0.004559792f));
        polynomial = 0.999999881f + t2 * (-0.333318114f + t2 * (0.199669614f + t2 * (-0.140032902f + t2 * tail)));
    } else {
        polynomial = 0.9998660f + t2 * (-0.3302995f + t2 * (0.1801410f + t2 * (-0.0851330f + t2 * 0.0208351f)));
    }
    float angle = t * polynomial;
    if (ay > ax) angle = 1.5707963f - angle;
    if (x < 0) angle = 3.1415927f - angle;
    return y < 0 ? -angle : angle;
}

static const RayAxis *ray_column(const Projection *view, int x2) {
    int i = x2 - view->column_origin;
    if (!ray_column_ready[i]) {
        double dx = (x2 * .5 - view->screen_cx) * view->inverse_focal;
        ray_columns[i] = (RayAxis){vmul(view->camera->right, dx), 1 + dx * dx,
                                  view->center.x * dx, view->sun_camera.x * dx};
        ray_column_ready[i] = 1;
    }
    return &ray_columns[i];
}

static const RayAxis *ray_row(const Projection *view, int y2) {
    if (!ray_row_ready[y2]) {
        double dy = (view->screen_cy - y2 * .5) * view->inverse_focal;
        ray_rows[y2] = (RayAxis){vmul(view->camera->up, dy), dy * dy,
                                view->center.y * dy, view->sun_camera.y * dy};
        ray_row_ready[y2] = 1;
    }
    return &ray_rows[y2];
}

static void trace_surface(const Projection *view, int x2, int y2, unsigned layers, SurfacePoint *sample) {
    const RayAxis *column = ray_column(view, x2), *row = ray_row(view, y2);
    double toward = column->toward + row->toward + view->center.z;
    double squared = column->norm + row->norm;
    double discriminant = toward * toward - squared * view->excess;
    double root = discriminant > 0 ? sqrt(discriminant) : 0;
    /* Stable near-surface root of the ray/sphere intersection. */
    double depth = view->excess / (toward + root);
    double ray_length = (layers & DRAW_TEXTURE) || view->atmo ? surface_ray_length(view, x2, y2, squared) : 0;
    double distance = depth * ray_length;
    double sun_ray = 0;
    if (view->atmo) {
        sun_ray = column->sunlight + row->sunlight + view->sun_camera.z;
        sample->sun_sin = view->sun_at_eye + depth * sun_ray * (1 / EARTH_RADIUS);
    }
    if (layers & DRAW_TEXTURE) {
        const EarthCamera *camera = view->camera;
        Vec3 ray = vadd(camera->forward, vadd(column->ray, row->ray));
        Vec3 point = vadd(camera->eye, vmul(ray, depth));
        double horizontal = sqrt(point.x * point.x + point.z * point.z);
        double edge = root > 1 ? root : 1;
        double parallel_radius = horizontal > EARTH_RADIUS * .02 ? horizontal : EARTH_RADIUS * .02;
        sample->distance = distance;
        sample->footprint = distance * view->footprint_scale / (edge * parallel_radius);
        sample->uv = (TexturePoint){fast_atan2(point.z, point.x, view->city_near) * (1 / (2 * EARTH_PI)) + .5,
                                    .5 - fast_atan2(point.y, horizontal, view->city_near) * (1 / EARTH_PI)};
    }
    if (layers & DRAW_HAZE) {
        unsigned weight;
        if (view->atmo) {
            weight = atmosphere_haze_weight(distance * view->atmo->haze_rate);
        } else {
            double fade = (depth * depth * squared - view->altitude_squared - view->fade_start) * view->fade_scale;
            weight = fade <= 0 ? 0 : fade >= 1 ? ATMO_BLEND_ONE : (unsigned)(fade * ATMO_BLEND_ONE + .5);
        }
        sample->haze[HAZE_ALPHA] = (int)weight * HAZE_UNIT;
        sample->sunlight = sun_ray;
        sample->ray_length = ray_length;
        sample->has_haze_tint = false;
    }
}

static double unwrap(double u, double reference) {
    if (u - reference > .5) return u - 1;
    if (reference - u > .5) return u + 1;
    return u;
}

typedef struct { unsigned natural, base; } TextureDetail;

/* The selected level can only stay the same or get coarser as footprint or distance increases. */
static TextureDetail texture_detail(double footprint, double distance) {
    unsigned natural = 0;
    while (natural + 1 < level_count && footprint > footprint_limit[natural]) natural++;

    unsigned base = natural;
    while (base + 1 < level_count && distance > distance_limit[base]) base++;

    return (TextureDetail){natural, base};
}

static const TextureLevel *global_texture_level(TextureDetail detail, double footprint, int bias) {
    int target = (int)detail.base + bias;
    if (bias < 0) {
        /* Finer presets stop at the detail a pixel can represent. */
        unsigned finest = detail.natural;
        while (finest < detail.base && footprint > useful_footprint_limit[finest]) finest++;
        if (target < (int)finest) target = (int)finest;
    }
    if (target < 0) target = 0;
    if (target >= (int)level_count) target = level_count - 1;
    return &levels[level_choice[target]];
}

static bool inside_city(double u, double v) {
    return u >= city.west && u <= city.east && v >= city.north && v <= city.south;
}

static const TextureLevel *city_texture_level(double footprint, int bias) {
    unsigned mip = 0;
    double limit = bias > 0 ? 1.0 : bias < 0 ? 2.0 : 1.6;
    footprint *= city.footprint_scale;
    while (mip + 1 < city.level_count && footprint > limit) {
        footprint *= .5;
        mip++;
    }
    return &city.levels[mip];
}

#define DIVIDE(delta, scale) ((int)(((long long)(delta) * (scale)) >> RECIPROCAL_BITS))

static inline uint16_t light_pixel(uint16_t rgb, const AtmosphereLight *light) {
    return light ? light->r[rgb >> 11] | light->g[(rgb >> 5) & 63] | light->b[rgb & 31] : rgb;
}

static inline void put_sample(uint16_t *dest, int col, int w, int stride, uint16_t out) {
    dest[col] = out;
    if (stride == 2 && col + 1 < w) dest[col + 1] = out;
}

static void texture_patch(const Projection *view, int x, int y, int w, int h, const TextureLevel *level,
                          const TexturePoint corners[4], const AtmosphereLight *light, bool far_away, bool regional) {
    const uint16_t *colors = regional ? city.colors : palette;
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
    int half_step = far_away && step < TEXEL_UNIT / 2;
    int stride = 1 << half_step;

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
            if (tx < 0) tx = regional ? 0 : tx + period;
            else if (tx >= period) tx = regional ? period - 1 : tx - period;
            int left = (w - col + stride - 1) >> half_step;  /* samples still to draw in this row */
            if (ty < 0 || ty > last_row || left < 3) {
                /* Rare cases (past the poles, last couple of pixels) take the plain per-pixel path. */
                uint16_t rgb = sample(level, colors, last_row, tx, ty, nearest, &ref);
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
            /* Most runs stay on one tile. Only divide on an axis when the run crosses an edge. */
            int end_x = tx + du_s * (n - 1);
            if (end_x >= x1) n = (x1 - tx + du_s - 1) / du_s;
            else if (end_x < x0) n = (tx - x0) / -du_s + 1;
            int end_y = ty + dv_s * (n - 1);
            if (end_y >= y1) n = (y1 - ty + dv_s - 1) / dv_s;
            else if (end_y < y0) n = (ty - y0) / -dv_s + 1;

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
                    uint16_t rgb = colors[tile->indices[vv * TILE_STRIDE + uu + (fx >> 3) + (fy >> 3) * TILE_STRIDE]];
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
                    uint16_t top = blend565(colors[p[0]], colors[p[1]], fx);
                    uint16_t bottom = blend565(colors[p[TILE_STRIDE]], colors[p[TILE_STRIDE + 1]], fx);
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

static void haze_tint(const Projection *view, SurfacePoint *sample) {
    if (sample->has_haze_tint) return;
    int weight = sample->haze[HAZE_ALPHA] / HAZE_UNIT;
    AtmosphereColor tint = view->flat_haze;
    if (weight && view->atmo) {
        double glow = sample->sunlight > 0 ? sample->sunlight / sample->ray_length : 0;
        tint = atmosphere_horizon_color(sample->sun_sin, glow);
    }
    sample->haze[HAZE_RED] = ((tint.r * 31 * HAZE_UNIT + 127) / 255) * weight;
    sample->haze[HAZE_GREEN] = ((tint.g * 63 * HAZE_UNIT + 127) / 255) * weight;
    sample->haze[HAZE_BLUE] = ((tint.b * 31 * HAZE_UNIT + 127) / 255) * weight;
    sample->has_haze_tint = true;
}

/* The haze grid follows its own opacity and color error at the center of the cell. */
static bool haze_smooth_enough(const Projection *view, int w, int h, SurfacePoint *const corners[4], SurfacePoint *center) {
    if (w <= 2 && h <= 2) return true;
    int sum = corners[0]->haze[HAZE_ALPHA] + corners[1]->haze[HAZE_ALPHA] +
              corners[2]->haze[HAZE_ALPHA] + corners[3]->haze[HAZE_ALPHA];
    int mean = (sum / HAZE_UNIT + 2) >> 2;
    if (abs(center->haze[HAZE_ALPHA] / HAZE_UNIT - mean) > 4) return false;
    if (!sum) return true;

    /* A cell already split by opacity needs no tint lookup at its center. */
    haze_tint(view, center);
    for (int i = 0; i < 4; i++) haze_tint(view, corners[i]);
    for (int channel = HAZE_RED; channel < HAZE_CHANNELS; channel++) {
        int sum = corners[0]->haze[channel] + corners[1]->haze[channel] +
                  corners[2]->haze[channel] + corners[3]->haze[channel];
        if (abs(center->haze[channel] - ((sum + 2) >> 2)) > 3 * HAZE_ONE / 4) return false;
    }
    return true;
}

/* Interpolate opacity and premultiplied tint over the finished terrain. */
static void blend_patch_haze(const Projection *view, int x, int y, int w, int h,
                             SurfacePoint *const corners[4]) {
    const int *tl = corners[0]->haze, *tr = corners[1]->haze, *bl = corners[2]->haze, *br = corners[3]->haze;
    if (!(tl[HAZE_ALPHA] | tr[HAZE_ALPHA] | bl[HAZE_ALPHA] | br[HAZE_ALPHA])) return;
    for (int i = 0; i < 4; i++) haze_tint(view, corners[i]);
    int row_scale = reciprocal[h > 1 ? h - 1 : 1];
    int col_scale = reciprocal[w > 1 ? w - 1 : 1];
    int left[HAZE_CHANNELS], right[HAZE_CHANNELS], left_step[HAZE_CHANNELS], right_step[HAZE_CHANNELS];
    for (int channel = 0; channel < HAZE_CHANNELS; channel++) {
        left[channel] = tl[channel];
        right[channel] = tr[channel];
        left_step[channel] = haze_step(bl[channel] - left[channel], row_scale);
        right_step[channel] = haze_step(br[channel] - right[channel], row_scale);
    }
    for (int row = 0; row < h; row++) {
        int sample[HAZE_CHANNELS], step[HAZE_CHANNELS];
        for (int channel = 0; channel < HAZE_CHANNELS; channel++) {
            sample[channel] = left[channel];
            step[channel] = haze_step(right[channel] - left[channel], col_scale);
            left[channel] += left_step[channel];
            right[channel] += right_step[channel];
        }
        uint16_t *dest = view->pixels + (y + row) * view->stride + x;
        const unsigned *thresholds = view->atmo && view->atmo->dither ? view->haze_rounding[(y + row) & 3] : NULL;
        for (int col = 0; col < w; col++) {
            unsigned rgb = dest[col];
            int transmission = HAZE_ONE - sample[HAZE_ALPHA];
            unsigned rounding = thresholds ? thresholds[(x + col) & 3] : HAZE_ONE / 2;
            unsigned r = ((rgb >> 11) * transmission + sample[HAZE_RED] + rounding) >> HAZE_BITS;
            unsigned g = (((rgb >> 5) & 63) * transmission + sample[HAZE_GREEN] + rounding) >> HAZE_BITS;
            unsigned b = ((rgb & 31) * transmission + sample[HAZE_BLUE] + rounding) >> HAZE_BITS;
            dest[col] = (uint16_t)((r << 11) | (g << 5) | b);
            sample[HAZE_ALPHA] += step[HAZE_ALPHA];
            sample[HAZE_RED] += step[HAZE_RED];
            sample[HAZE_GREEN] += step[HAZE_GREEN];
            sample[HAZE_BLUE] += step[HAZE_BLUE];
        }
    }
}

/* These coordinates come from finite ray intersections. They need no library NaN handling. */
static inline double lower(double a, double b) { return a < b ? a : b; }
static inline double higher(double a, double b) { return a > b ? a : b; }

static bool draw_texture_patch(const Projection *view, int x, int y, int w, int h,
                               SurfacePoint *const corners[4], const SurfacePoint *center) {
    TexturePoint uv[4] = {corners[0]->uv, corners[1]->uv, corners[2]->uv, corners[3]->uv};
    uv[1].u = unwrap(uv[1].u, uv[0].u);
    uv[2].u = unwrap(uv[2].u, uv[0].u);
    if (fabs(uv[1].u - uv[0].u) > .2 || fabs(uv[2].u - uv[0].u) > .2) return false;
    uv[3].u = unwrap(uv[3].u, (uv[1].u + uv[2].u) * .5);
    bool regional = view->city_near && inside_city(center->uv.u, center->uv.v);
    if (view->city_near && (w > 8 || h > 8)) {
        double west = lower(lower(uv[0].u, uv[1].u), lower(uv[2].u, uv[3].u));
        double east = higher(higher(uv[0].u, uv[1].u), higher(uv[2].u, uv[3].u));
        double north = lower(lower(uv[0].v, uv[1].v), lower(uv[2].v, uv[3].v));
        double south = higher(higher(uv[0].v, uv[1].v), higher(uv[2].v, uv[3].v));
        bool intersects = east >= city.west && west <= city.east && south >= city.north && north <= city.south;
        if ((regional || intersects) && !(inside_city(west, north) && inside_city(east, south))) return false;
    }

    /* Stop spending time on detail selection as soon as a patch needs to split. */
    if (view->atmo && (w > 4 || h > 4)) {
        double low = lower(lower(corners[0]->sun_sin, corners[1]->sun_sin), lower(corners[2]->sun_sin, corners[3]->sun_sin));
        double high = higher(higher(corners[0]->sun_sin, corners[1]->sun_sin), higher(corners[2]->sun_sin, corners[3]->sun_sin));
        if (high > -0.31 && low < 0.62 && high - low > 0.06) return false;
    }
    double footprint = center->footprint;
    for (int i = 0; i < 4; i++) footprint = higher(footprint, corners[i]->footprint);
    const TextureLevel *level;
    TextureDetail detail = {0, 0};
    if (regional) {
        level = city_texture_level(footprint, view->level_bias);
    } else {
        detail = texture_detail(footprint, center->distance);
        level = &levels[detail.base];
    }
    if (w > 1 || h > 1) {
        double u = (uv[0].u + uv[1].u + uv[2].u + uv[3].u) * .25;
        double v = (uv[0].v + uv[1].v + uv[2].v + uv[3].v) * .25;
        double u_error = fabs(unwrap(center->uv.u, u) - u);
        double v_error = fabs(center->uv.v - v);
        if (regional) {
            u_error *= city.u_scale * level->width;
            v_error *= city.v_scale * level->height;
        } else {
            u_error *= level->width;
            v_error *= level->height;
        }
        if (u_error >= .75 || v_error >= .75) return false;
    }
    if (regional) {
        for (int i = 0; i < 4; i++) {
            uv[i].u = (uv[i].u - city.west) * city.u_scale;
            uv[i].v = (uv[i].v - city.north) * city.v_scale;
        }
    } else {
        level = global_texture_level(detail, footprint, view->level_bias);
    }
    const AtmosphereLight *light = view->atmo ? atmosphere_ground_light(center->sun_sin) : NULL;
    texture_patch(view, x, y, w, h, level, uv, light, center->distance > EARTH_HALF_RES_DISTANCE, regional);
    return true;
}

static void draw_patch(const Projection *view, int x, int y, int w, int h, unsigned layers,
                       SurfacePoint *inherited, unsigned inherited_corner) {
    int x1 = x + w - 1, y1 = y + h - 1;
    Span top = view->spans[y], bottom = view->spans[y1];
    /* The visible region is convex. A fully visible parent guarantees its children are visible. */
    bool full = inherited || (x >= top.begin && x1 < top.end && x >= bottom.begin && x1 < bottom.end);
    SurfacePoint samples[4];
    SurfacePoint *corners[4] = {NULL, NULL, NULL, NULL};
    bool blend_here = false;
    if (full) {
        unsigned axes = (w > 1 ? 1 : 0) | (h > 1 ? 2 : 0);
        inherited_corner &= axes;
        for (unsigned i = 0; i < 4; i++) {
            unsigned unique = i & axes;
            if (unique != i) {
                corners[i] = corners[unique];
            } else if (inherited && i == inherited_corner) {
                corners[i] = inherited;
            } else {
                trace_surface(view, 2 * (i & 1 ? x1 : x), 2 * (i & 2 ? y1 : y), layers, &samples[i]);
                corners[i] = &samples[i];
            }
        }
        SurfacePoint middle;
        SurfacePoint *center = corners[0];
        if (axes && ((layers & DRAW_TEXTURE) || w > 2 || h > 2)) {
            trace_surface(view, x + x1, y + y1, layers, &middle);
            center = &middle;
        }
        if ((layers & DRAW_HAZE) && haze_smooth_enough(view, w, h, corners, center)) {
            layers &= ~DRAW_HAZE;
            blend_here = true;
            /* Fully opaque haze hides any terrain work in this cell. */
            if ((corners[0]->haze[HAZE_ALPHA] & corners[1]->haze[HAZE_ALPHA] &
                 corners[2]->haze[HAZE_ALPHA] & corners[3]->haze[HAZE_ALPHA]) == HAZE_ONE)
                layers &= ~DRAW_TEXTURE;
        }
        if ((layers & DRAW_TEXTURE) && draw_texture_patch(view, x, y, w, h, corners, center))
            layers &= ~DRAW_TEXTURE;
    } else {
        int row = y;
        while (row <= y1 && (view->spans[row].begin > x1 || view->spans[row].end <= x ||
                              view->spans[row].begin == view->spans[row].end)) row++;
        if (row > y1) return;
    }
    if (layers) {
        int a = w > 1 ? w / 2 : w, b = h > 1 ? h / 2 : h;
        draw_patch(view, x, y, a, b, layers, corners[0], 0);
        if (w > a) draw_patch(view, x + a, y, w - a, b, layers, corners[1], 1);
        if (h > b) draw_patch(view, x, y + b, a, h - b, layers, corners[2], 2);
        if (w > a && h > b)
            draw_patch(view, x + a, y + b, w - a, h - b, layers, corners[3], 3);
    }
    if (blend_here) blend_patch_haze(view, x, y, w, h, corners);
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
        .pixels = pixels, .stride = stride, .width = width, .height = height,
        .flat_haze = atmosphere_unpack565(haze_color),
        .level_bias = level_bias,
        .atmo = atmosphere,
        .screen_cx = (width - 1) * .5, .screen_cy = (height - 1) * .5, .inverse_focal = 1 / focal,
        .footprint_scale = levels[0].width * EARTH_RADIUS / (2 * EARTH_PI * focal),
        .excess = excess, .altitude_squared = altitude * altitude,
        .fade_start = cutoff * .64, .fade_scale = 1.0 / (cutoff * .36), .camera = camera,
        .center = {-vdot(camera->eye, camera->right), -vdot(camera->eye, camera->up),
                   -vdot(camera->eye, camera->forward)}
    };
    if (landmarks.count && altitude < 160000) select_near_landmark(camera->eye);
    if (city.file && altitude < city_view_distance) {
        Vec3 relative = vsub(camera->eye, city.center);
        view.city_near = vdot(relative, relative) <= city_view_distance * city_view_distance;
    }
    if (atmosphere) {
        Vec3 sun = atmosphere->sun;
        view.sun_at_eye = vdot(sun, camera->eye) * (1 / EARTH_RADIUS);
        view.sun_camera = v3(vdot(sun, camera->right), vdot(sun, camera->up), vdot(sun, camera->forward));
    }
    unsigned layers = DRAW_TEXTURE;
    /* In the plain route view the farthest visible ray may fall short of the distance fade. */
    if (atmosphere ? atmosphere->haze_rate > 0 : excess - view.altitude_squared > view.fade_start) {
        layers |= DRAW_HAZE;
        if (atmosphere && atmosphere->dither) {
            for (int y = 0; y < 4; y++)
                for (int x = 0; x < 4; x++)
                    view.haze_rounding[y][x] = atmosphere_dither[y][x] * (HAZE_ONE / 255);
        }
    }

    /* Intersect the viewing cone with each row before casting any texture rays. */
    double qa = cone - view.center.x * view.center.x;
    if (qa <= 0) return;  /* The chase camera is horizontally centered over the globe. */
    double scale = focal / qa;
    int first_x = width, first_y = height, last_x = 0, last_y = 0;
    memset(ray_row_ready, 0, (size_t)(2 * height - 1));
    for (int y = 0; y < height; y++) {
        double dy = (view.screen_cy - y) * view.inverse_focal;
        double norm = dy * dy, row_toward = view.center.y * dy;
        double toward = row_toward + view.center.z;
        if (toward <= 0) continue;
        double qb = view.center.x * toward;
        double qc = toward * toward - cone * (1 + norm);
        double span_discriminant = qb * qb + qa * qc;
        if (span_discriminant < 0) continue;
        double extent = sqrt(span_discriminant);
        double left = view.screen_cx + scale * (qb - extent);
        double right = view.screen_cx + scale * (qb + extent);
        if (right < 0 || left > width - 1) continue;
        int begin = left > 0 ? (int)left : 0;
        begin += left > begin;
        int end = right >= width - 1 ? width : (int)right + 1;
        if (begin >= end) continue;
        view.spans[y] = (Span){begin, end};
        ray_rows[2 * y] = (RayAxis){vmul(camera->up, dy), norm, row_toward, view.sun_camera.y * dy};
        ray_row_ready[2 * y] = 1;
        if (begin < first_x) first_x = begin;
        if (end > last_x) last_x = end;
        if (y < first_y) first_y = y;
        last_y = y + 1;
    }
    if (first_y == height) return;
    view.ray_lengths = prepare_ray_lengths(width, height, focal);
    for (int x = first_x / SCREEN_PATCH * SCREEN_PATCH; x < last_x; x += SCREEN_PATCH) {
        int w = width - x < SCREEN_PATCH ? width - x : SCREEN_PATCH;
        view.column_origin = 2 * x;
        memset(ray_column_ready, 0, (size_t)(2 * w - 1));
        for (int y = first_y / SCREEN_PATCH * SCREEN_PATCH; y < last_y; y += SCREEN_PATCH) {
            int h = height - y < SCREEN_PATCH ? height - y : SCREEN_PATCH;
            draw_patch(&view, x, y, w, h, layers, NULL, 0);
        }
    }
}
