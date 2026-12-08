#!/usr/bin/env python3
"""Build FlightSim's airport data from the OurAirports CSV files (airports.csv and runways.csv).

    python make_airports.py airports.csv runways.csv

writes, next to the input files (or into --out-dir):

    airports_slim.csv   only real airports (small, medium and large; no heliports, seaplane bases,
                        balloonports or closed fields), with only the columns the game cares about
    runways_slim.csv    only runways of those airports that are open, with only the useful columns
    airports.tns        the compact binary pack the game loads (copy it next to earth_tiles.tns)

Pass --slim-only to skip the binary pack. The pack ignores elevation, because the game currently clamps
every airport to the ground; elevation is kept in airports_slim.csv in case it is wanted later.

Runway ends are taken from the data when both are present. When they are missing the runway is placed
through the airport's reference point along its heading (or the heading implied by its number, such as
09L = 90 degrees) with the listed length. Up to four of the longest runways are stored per airport.
"""

import argparse
import csv
import math
import struct
import sys
import unicodedata
from pathlib import Path

KEEP_TYPES = {"small_airport": 0, "medium_airport": 1, "large_airport": 2}
FEET = 0.3048
MAX_RUNWAYS = 4
MIN_LENGTH_M, MAX_LENGTH_M = 150.0, 5500.0
HARD_SURFACES = ("ASP", "CON", "BIT", "PEM", "TAR", "MAC", "PAV", "CEM")

AIRPORT_COLUMNS = ["ident", "type", "name", "municipality", "country", "iata", "latitude", "longitude", "elevation_ft"]
RUNWAY_COLUMNS = ["airport_ident", "length_ft", "width_ft", "surface", "lighted", "le_ident", "le_heading_deg",
                  "le_latitude", "le_longitude", "he_ident", "he_heading_deg", "he_latitude", "he_longitude"]

MAGIC = b"FSAIRPT1"
HEADER = struct.Struct("<8s6I")          # magic, airports, runways, cell rows, cell columns, text bytes, reserved
AIRPORT = struct.Struct("<iiIIBBH")      # lat/lon in 1e-5 degrees, text offset, first runway, runway count, type, pad
RUNWAY = struct.Struct("<iiiiHBB")       # le lat/lon, he lat/lon (1e-5 degrees), length m, width m, flags
CELL_ROWS, CELL_COLUMNS = 180, 360
UNITS = 100000


def ascii_text(value, limit):
    folded = unicodedata.normalize("NFKD", value).encode("ascii", "ignore").decode("ascii")
    return " ".join(folded.split())[:limit]


def number(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def read_airports(path):
    airports = {}
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if row["type"] not in KEEP_TYPES:
                continue
            latitude, longitude = number(row["latitude_deg"]), number(row["longitude_deg"])
            if latitude is None or longitude is None or abs(latitude) > 90 or abs(longitude) > 180:
                continue
            ident = row["ident"].strip()
            if not ident:
                continue
            airports[ident] = {
                "ident": ident, "type": row["type"], "name": row["name"].strip(),
                "municipality": row["municipality"].strip(), "country": row["iso_country"].strip(),
                "iata": row["iata_code"].strip(), "latitude": round(latitude, 5), "longitude": round(longitude, 5),
                "elevation_ft": row["elevation_ft"].strip(),
            }
    return airports


def coordinate(value):
    """Keep coordinates to 5 decimal places (about a meter)."""
    parsed = number(value)
    return "" if parsed is None else str(round(parsed, 5))


def read_runways(path, airports):
    runways = {}
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            ident = row["airport_ident"].strip()
            if ident not in airports or row["closed"].strip() == "1":
                continue
            runways.setdefault(ident, []).append({
                "airport_ident": ident, "length_ft": row["length_ft"].strip(), "width_ft": row["width_ft"].strip(),
                "surface": row["surface"].strip(), "lighted": "1" if row["lighted"].strip() == "1" else "0",
                "le_ident": row["le_ident"].strip(), "le_heading_deg": row["le_heading_degT"].strip(),
                "le_latitude": coordinate(row["le_latitude_deg"]), "le_longitude": coordinate(row["le_longitude_deg"]),
                "he_ident": row["he_ident"].strip(), "he_heading_deg": row["he_heading_degT"].strip(),
                "he_latitude": coordinate(row["he_latitude_deg"]), "he_longitude": coordinate(row["he_longitude_deg"]),
            })
    return runways


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def heading_from_ident(ident):
    digits = "".join(ch for ch in ident if ch.isdigit())
    if digits and 1 <= int(digits) <= 36:
        return int(digits) * 10.0
    return {"N": 0.0, "E": 90.0, "S": 180.0, "W": 270.0}.get(ident.upper()[:1])


def offset_point(latitude, longitude, heading_deg, distance_m):
    """Move a short distance along a heading (flat-earth approximation, fine for runways)."""
    heading = math.radians(heading_deg)
    dlat = distance_m * math.cos(heading) / 111320.0
    dlon = distance_m * math.sin(heading) / (111320.0 * max(0.05, math.cos(math.radians(latitude))))
    return latitude + dlat, longitude + dlon


def distance_m(a_lat, a_lon, b_lat, b_lon):
    dx = (b_lon - a_lon) * 111320.0 * math.cos(math.radians((a_lat + b_lat) / 2))
    dy = (b_lat - a_lat) * 111320.0
    return math.hypot(dx, dy)


def build_runway(row, airport):
    """Return (le_lat, le_lon, he_lat, he_lon, length_m, width_m, flags) or None."""
    length = number(row["length_ft"])
    length = length * FEET if length else None
    surface = row["surface"].upper()
    hard = any(tag in surface for tag in HARD_SURFACES)
    width = number(row["width_ft"])
    width = width * FEET if width else (30.0 if hard else 18.0)
    width = min(max(width, 10.0), 80.0)
    flags = (1 if row["lighted"] == "1" else 0) | (2 if hard else 0)

    le_lat, le_lon = number(row["le_latitude"]), number(row["le_longitude"])
    he_lat, he_lon = number(row["he_latitude"]), number(row["he_longitude"])
    if None not in (le_lat, le_lon, he_lat, he_lon):
        measured = distance_m(le_lat, le_lon, he_lat, he_lon)
        if measured >= MIN_LENGTH_M and (length is None or 0.5 * length <= measured <= 2.0 * length):
            return le_lat, le_lon, he_lat, he_lon, min(measured, MAX_LENGTH_M), width, flags

    if length is None or length < MIN_LENGTH_M:
        return None
    length = min(length, MAX_LENGTH_M)
    heading = number(row["le_heading_deg"])
    if heading is None:
        reverse = number(row["he_heading_deg"])
        heading = (reverse + 180.0) % 360.0 if reverse is not None else None
    if heading is None:
        heading = heading_from_ident(row["le_ident"])
    if heading is None and row["he_ident"]:
        other = heading_from_ident(row["he_ident"])
        heading = (other + 180.0) % 360.0 if other is not None else None
    if heading is None:
        heading = 0.0

    if le_lat is not None and le_lon is not None:           # one known end: extend from it
        end_lat, end_lon = offset_point(le_lat, le_lon, heading, length)
        return le_lat, le_lon, end_lat, end_lon, length, width, flags
    if he_lat is not None and he_lon is not None:
        start_lat, start_lon = offset_point(he_lat, he_lon, heading + 180.0, length)
        return start_lat, start_lon, he_lat, he_lon, length, width, flags
    # No coordinates: center the runway on the airport's reference point.
    a_lat, a_lon = offset_point(airport["latitude"], airport["longitude"], heading + 180.0, length / 2)
    b_lat, b_lon = offset_point(airport["latitude"], airport["longitude"], heading, length / 2)
    return a_lat, a_lon, b_lat, b_lon, length, width, flags


def choose_runways(airport, rows):
    built = [r for r in (build_runway(row, airport) for row in rows) if r is not None]
    built.sort(key=lambda r: -r[4])
    built = built[:MAX_RUNWAYS]
    if not built:
        # Airports with no usable runway data still get a short strip so they are visible.
        heading = (sum(ord(c) for c in airport["ident"]) % 18) * 10.0
        length = {"small_airport": 700.0, "medium_airport": 1500.0, "large_airport": 2500.0}[airport["type"]]
        a_lat, a_lon = offset_point(airport["latitude"], airport["longitude"], heading + 180.0, length / 2)
        b_lat, b_lon = offset_point(airport["latitude"], airport["longitude"], heading, length / 2)
        hard = airport["type"] != "small_airport"
        built = [(a_lat, a_lon, b_lat, b_lon, length, 30.0 if hard else 18.0, 2 if hard else 0)]
    return built


def pack_airports(airports, runways, path):
    order = sorted(airports.values(), key=lambda a: (int(math.floor(a["latitude"] + 90)) % CELL_ROWS,
                                                     int(math.floor(a["longitude"] + 180)) % CELL_COLUMNS,
                                                     a["ident"]))
    cells = [0] * (CELL_ROWS * CELL_COLUMNS + 1)
    text = bytearray()
    airport_bytes = bytearray()
    runway_bytes = bytearray()
    runway_total = 0
    for airport in order:
        row = int(math.floor(airport["latitude"] + 90)) % CELL_ROWS
        col = int(math.floor(airport["longitude"] + 180)) % CELL_COLUMNS
        cells[row * CELL_COLUMNS + col + 1] += 1
        offset = len(text)
        for field, limit in ((airport["ident"], 7), (airport["name"], 26), (airport["municipality"], 16),
                             (airport["country"], 2), (airport["iata"], 3)):
            text += ascii_text(field, limit).encode("ascii") + b"\0"
        chosen = choose_runways(airport, runways.get(airport["ident"], []))
        for le_lat, le_lon, he_lat, he_lon, length, width, flags in chosen:
            runway_bytes += RUNWAY.pack(round(le_lat * UNITS), round(le_lon * UNITS), round(he_lat * UNITS),
                                        round(he_lon * UNITS), round(length), round(width), flags)
        airport_bytes += AIRPORT.pack(round(airport["latitude"] * UNITS), round(airport["longitude"] * UNITS), offset,
                                      runway_total, len(chosen), KEEP_TYPES[airport["type"]], 0)
        runway_total += len(chosen)
    for i in range(1, len(cells)):
        cells[i] += cells[i - 1]
    with open(path, "wb") as handle:
        handle.write(HEADER.pack(MAGIC, len(order), runway_total, CELL_ROWS, CELL_COLUMNS, len(text), 0))
        handle.write(struct.pack("<%dI" % len(cells), *cells))
        handle.write(airport_bytes)
        handle.write(runway_bytes)
        handle.write(text)
    return len(order), runway_total


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("airports", type=Path, help="OurAirports airports.csv")
    parser.add_argument("runways", type=Path, help="OurAirports runways.csv")
    parser.add_argument("--out-dir", type=Path, help="where to write the outputs (default: next to airports.csv)")
    parser.add_argument("--slim-only", action="store_true", help="write only the stripped CSV files")
    args = parser.parse_args()
    out_dir = args.out_dir or args.airports.parent
    out_dir.mkdir(parents=True, exist_ok=True)

    airports = read_airports(args.airports)
    runways = read_runways(args.runways, airports)
    counts = {name: sum(1 for a in airports.values() if a["type"] == name) for name in KEEP_TYPES}
    print(f"Kept {len(airports):,} airports: " + ", ".join(f"{n:,} {t.replace('_airport', '')}" for t, n in counts.items()))

    rows = sorted(airports.values(), key=lambda a: a["ident"])
    write_csv(out_dir / "airports_slim.csv", AIRPORT_COLUMNS, rows)
    runway_rows = [row for ident in sorted(runways) for row in runways[ident]]
    write_csv(out_dir / "runways_slim.csv", RUNWAY_COLUMNS, runway_rows)
    print(f"Wrote airports_slim.csv ({len(rows):,} rows) and runways_slim.csv ({len(runway_rows):,} rows)")
    if args.slim_only:
        return
    count, runway_count = pack_airports(airports, runways, out_dir / "airports.tns")
    size = (out_dir / "airports.tns").stat().st_size
    print(f"Wrote airports.tns: {count:,} airports, {runway_count:,} runways, {size / 1048576:.2f} MB")


if __name__ == "__main__":
    sys.exit(main())
