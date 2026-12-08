#include "airports.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { HEADER_SIZE = 32, AIRPORT_SIZE = 20, RUNWAY_SIZE = 20 };
#define UNITS 100000.0
#define RADIANS (3.14159265358979323846 / 180.0)
#define EARTH_METERS 6371000.0

static uint8_t *data;
static uint32_t airport_total, runway_total, cell_rows, cell_columns;
static const uint8_t *cells, *airport_table, *runway_table, *text_table;
static uint32_t *by_type[3];
static uint32_t type_count[3];

static uint32_t read32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static int32_t read32s(const uint8_t *p) { return (int32_t)read32(p); }
static uint32_t cell_start(uint32_t cell) { return read32(cells + 4 * cell); }

void airports_close(void) {
    free(data);
    for (int i = 0; i < 3; i++) { free(by_type[i]); by_type[i] = NULL; type_count[i] = 0; }
    data = NULL;
    airport_total = 0;
}

bool airports_open(const char *path) {
    airports_close();
    FILE *file = fopen(path, "rb");
    if (!file) return false;
    fseek(file, 0, SEEK_END);
    long length = ftell(file);
    fseek(file, 0, SEEK_SET);
    if (length < HEADER_SIZE || length > 64L * 1024 * 1024) { fclose(file); return false; }
    data = malloc((size_t)length);
    if (!data || fread(data, 1, (size_t)length, file) != (size_t)length) { fclose(file); airports_close(); return false; }
    fclose(file);
    if (memcmp(data, "FSAIRPT1", 8)) { airports_close(); return false; }

    airport_total = read32(data + 8);
    runway_total = read32(data + 12);
    cell_rows = read32(data + 16);
    cell_columns = read32(data + 20);
    uint32_t text_bytes = read32(data + 24);
    size_t cell_bytes = 4 * ((size_t)cell_rows * cell_columns + 1);
    size_t expected = HEADER_SIZE + cell_bytes + (size_t)airport_total * AIRPORT_SIZE + (size_t)runway_total * RUNWAY_SIZE + text_bytes;
    if (cell_rows != 180 || cell_columns != 360 || expected != (size_t)length) { airports_close(); return false; }
    cells = data + HEADER_SIZE;
    airport_table = cells + cell_bytes;
    runway_table = airport_table + (size_t)airport_total * AIRPORT_SIZE;
    text_table = runway_table + (size_t)runway_total * RUNWAY_SIZE;
    if (cell_start(cell_rows * cell_columns) != airport_total) { airports_close(); return false; }

    for (uint32_t i = 0; i < airport_total; i++) {
        unsigned type = airport_table[i * AIRPORT_SIZE + 17];
        if (type < 3) type_count[type]++;
    }
    for (int t = 0; t < 3; t++) {
        by_type[t] = malloc(sizeof(uint32_t) * (type_count[t] + 1));
        if (!by_type[t]) { airports_close(); return false; }
        type_count[t] = 0;
    }
    for (uint32_t i = 0; i < airport_total; i++) {
        unsigned type = airport_table[i * AIRPORT_SIZE + 17];
        if (type < 3) by_type[type][type_count[type]++] = i;
    }
    return true;
}

unsigned airports_count(void) { return airport_total; }

void airport_info(uint32_t index, AirportInfo *out) {
    memset(out, 0, sizeof(*out));
    if (index >= airport_total) return;
    const uint8_t *p = airport_table + (size_t)index * AIRPORT_SIZE;
    out->index = index;
    out->latitude = read32s(p) / UNITS * RADIANS;
    out->longitude = read32s(p + 4) / UNITS * RADIANS;
    const char *text = (const char *)text_table + read32(p + 8);
    out->ident = text;
    out->name = text += strlen(text) + 1;
    out->municipality = text += strlen(text) + 1;
    out->country = text += strlen(text) + 1;
    out->iata = text + strlen(text) + 1;
    out->runway_first = read32(p + 12);
    out->runway_count = p[16];
    out->type = (AirportType)p[17];
}

void airport_runway(const AirportInfo *airport, unsigned which, AirportRunway *out) {
    memset(out, 0, sizeof(*out));
    if (which >= airport->runway_count) return;
    const uint8_t *p = runway_table + (size_t)(airport->runway_first + which) * RUNWAY_SIZE;
    out->le_latitude = read32s(p) / UNITS * RADIANS;
    out->le_longitude = read32s(p + 4) / UNITS * RADIANS;
    out->he_latitude = read32s(p + 8) / UNITS * RADIANS;
    out->he_longitude = read32s(p + 12) / UNITS * RADIANS;
    out->length = p[16] | p[17] << 8;
    out->width = p[18];
    out->lighted = p[19] & 1;
    out->hard = (p[19] & 2) != 0;
}

double airport_distance(double lat_a, double lon_a, double lat_b, double lon_b) {
    double dlat = sin((lat_b - lat_a) / 2), dlon = sin((lon_b - lon_a) / 2);
    double h = dlat * dlat + cos(lat_a) * cos(lat_b) * dlon * dlon;
    return 2 * EARTH_METERS * asin(sqrt(h < 0 ? 0 : h > 1 ? 1 : h));
}

static unsigned scan_cells(int row_low, int row_high, int col_low, int col_high, AirportType min_type,
                           double lat, double lon, double radius, uint32_t *out, unsigned max) {
    unsigned count = 0;
    for (int row = row_low; row <= row_high; row++) {
        for (int step = col_low; step <= col_high; step++) {
            int col = ((step % 360) + 360) % 360;
            uint32_t cell = (uint32_t)row * cell_columns + (uint32_t)col;
            for (uint32_t i = cell_start(cell); i < cell_start(cell + 1); i++) {
                const uint8_t *p = airport_table + (size_t)i * AIRPORT_SIZE;
                if (p[17] < min_type) continue;
                if (radius > 0) {
                    double a = read32s(p) / UNITS * RADIANS, b = read32s(p + 4) / UNITS * RADIANS;
                    if (airport_distance(lat, lon, a, b) > radius) continue;
                }
                if (count < max) out[count++] = i;
            }
        }
    }
    return count;
}

unsigned airports_near(double latitude, double longitude, double radius, uint32_t *out, unsigned max) {
    if (!data) return 0;
    double lat_deg = latitude / RADIANS, lon_deg = longitude / RADIANS;
    double span_lat = radius / 111320.0;
    double cosine = cos(latitude);
    double span_lon = cosine < 0.02 ? 180.0 : span_lat / cosine;
    int row_low = (int)floor(lat_deg - span_lat + 90), row_high = (int)floor(lat_deg + span_lat + 90);
    if (row_low < 0) row_low = 0;
    if (row_high > 179) row_high = 179;
    int col_low = (int)floor(lon_deg - span_lon + 180), col_high = (int)floor(lon_deg + span_lon + 180);
    if (col_high - col_low > 359) { col_low = 0; col_high = 359; }
    return scan_cells(row_low, row_high, col_low, col_high, AIRPORT_SMALL, latitude, longitude, radius, out, max);
}

unsigned airports_in_box(double latitude, double longitude, double half_latitude, double half_longitude,
                         AirportType min_type, uint32_t *out, unsigned max) {
    if (!data) return 0;
    double lat_low = latitude - half_latitude, lat_high = latitude + half_latitude;
    unsigned count = 0;
    bool all_longitudes = half_longitude >= 3.14159265358979323846;
    for (int t = (int)min_type; t < 3 && min_type > AIRPORT_SMALL; t++) {
        /* Larger types come from their own short lists, so a world view never walks every airport. */
        for (uint32_t i = 0; i < type_count[t] && count < max; i++) {
            const uint8_t *p = airport_table + (size_t)by_type[t][i] * AIRPORT_SIZE;
            double a = read32s(p) / UNITS * RADIANS, b = read32s(p + 4) / UNITS * RADIANS;
            if (a < lat_low || a > lat_high) continue;
            if (!all_longitudes) {
                double delta = fabs(remainder(b - longitude, 2 * 3.14159265358979323846));
                if (delta > half_longitude) continue;
            }
            out[count++] = by_type[t][i];
        }
    }
    if (min_type == AIRPORT_SMALL) {
        int row_low = (int)floor(lat_low / RADIANS + 90), row_high = (int)floor(lat_high / RADIANS + 90);
        if (row_low < 0) row_low = 0;
        if (row_high > 179) row_high = 179;
        int col_low = 0, col_high = 359;
        if (!all_longitudes) {
            col_low = (int)floor((longitude - half_longitude) / RADIANS + 180);
            col_high = (int)floor((longitude + half_longitude) / RADIANS + 180);
            if (col_high - col_low > 359) { col_low = 0; col_high = 359; }
        }
        count = scan_cells(row_low, row_high, col_low, col_high, AIRPORT_SMALL, 0, 0, 0, out, max);
    }
    return count;
}
