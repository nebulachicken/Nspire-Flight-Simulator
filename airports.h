#ifndef FLIGHTSIM_AIRPORTS_H
#define FLIGHTSIM_AIRPORTS_H

/* Airport data, loaded from the pack that make_airports.py writes. Everything is read into memory once.
 * Positions are in radians. Airport heights are not stored: the game puts every airport on the ground. */

#include <stdbool.h>
#include <stdint.h>

typedef enum { AIRPORT_SMALL, AIRPORT_MEDIUM, AIRPORT_LARGE } AirportType;

typedef struct {
    uint32_t index;
    double latitude, longitude;
    const char *ident, *name, *municipality, *country, *iata;
    AirportType type;
    unsigned runway_first, runway_count;
} AirportInfo;

typedef struct {
    double le_latitude, le_longitude, he_latitude, he_longitude;  /* the two runway ends */
    double length, width;                                         /* meters */
    bool lighted, hard;
} AirportRunway;

bool airports_open(const char *path);
void airports_close(void);
unsigned airports_count(void);
void airport_info(uint32_t index, AirportInfo *out);
void airport_runway(const AirportInfo *airport, unsigned which, AirportRunway *out);

/* Airports within a radius (meters) of a point, up to max. Order is unspecified. */
unsigned airports_near(double latitude, double longitude, double radius, uint32_t *out, unsigned max);
/* Airports of at least min_type inside a latitude/longitude box (radians, centered on the given point).
 * Pass half_longitude >= pi to take every longitude. */
unsigned airports_in_box(double latitude, double longitude, double half_latitude, double half_longitude,
                         AirportType min_type, uint32_t *out, unsigned max);

/* Great-circle distance in meters between two points on the surface. */
double airport_distance(double lat_a, double lon_a, double lat_b, double lon_b);

#endif
