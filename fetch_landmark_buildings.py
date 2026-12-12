"""Download public Overture building footprints and select 1,000 per Landmark region."""

import heapq
import math
from collections import defaultdict, deque

from landmark_regions import EARTH_RADIUS
from make_nyc_scenery import cross, hull

BUILDINGS_PER_REGION = 1000
CELL_METERS = 2048
MAX_VERTICES = 8
BUILDING_UNITS = 2


def local_point(region, longitude, latitude):
    lat = math.radians(latitude)
    center_lat = math.radians(region.latitude)
    dlon = math.radians(longitude - region.longitude)
    return (EARTH_RADIUS * math.cos(lat) * math.sin(dlon),
            EARTH_RADIUS * (math.cos(center_lat) * math.sin(lat)
                            - math.sin(center_lat) * math.cos(lat) * math.cos(dlon)))


def footprint(region, geometry):
    polygons = getattr(geometry, "geoms", ()) if geometry.geom_type == "MultiPolygon" else (geometry,)
    outlines = []
    west, south, east, north = region.bounds
    for piece in polygons:
        if piece.geom_type != "Polygon" or piece.is_empty:
            continue
        ring = piece.exterior.coords
        if not all(west <= coord[0] <= east and south <= coord[1] <= north for coord in ring):
            continue
        poly = hull(tuple(round(p / BUILDING_UNITS) for p in local_point(region, *coord[:2])) for coord in ring)
        area = sum(cross((0, 0), a, b) for a, b in zip(poly, poly[1:] + poly[:1]))
        if len(poly) >= 3 and area >= 12:
            outlines.append((area, poly))
    if not outlines:
        return []
    poly = max(outlines)[1]
    while len(poly) > MAX_VERTICES:
        i = min(range(len(poly)), key=lambda j: cross(poly[j - 1], poly[j], poly[(j + 1) % len(poly)]))
        del poly[i]
    return poly


def city_height(row, area):
    height = row.get("height")
    if height is not None and math.isfinite(height) and 2 <= height <= 650:
        return height, True
    floors = row.get("num_floors")
    if floors is not None and math.isfinite(floors) and 1 <= floors <= 120:
        return floors * 3.2, False
    return min(14.0, 3.7 + .18 * math.sqrt(area)), False


def building_candidates(region, release, radius):
    from overturemaps import record_batch_reader

    west, south, east, north = region.bounds
    spread = math.degrees(radius / EARTH_RADIUS)
    seen = set()
    result = []
    for i, (lat, lon) in enumerate(region.downtown):
        longitude_spread = spread / math.cos(math.radians(lat))
        bounds = max(west, lon - longitude_spread), max(south, lat - spread), \
                 min(east, lon + longitude_spread), min(north, lat + spread)
        reader = record_batch_reader("building", bbox=bounds, release=release,
                                     connect_timeout=12, request_timeout=30)
        if reader is None:
            continue
        for batch in reader:
            fields = ["id", "geometry", "bbox", "height", "num_floors"]
            batch = batch.select([f for f in fields if f in batch.schema.names])
            for row in batch.to_pylist():
                bbox = row["bbox"]
                if row["id"] in seen or not bbox or not row["geometry"]:
                    continue
                seen.add(row["id"])
                x, y = (bbox["xmin"] + bbox["xmax"]) * .5, (bbox["ymin"] + bbox["ymax"]) * .5
                if not (west <= x <= east and south <= y <= north):
                    continue
                area = (bbox["xmax"] - bbox["xmin"]) * (bbox["ymax"] - bbox["ymin"]) * (EARTH_RADIUS * math.pi / 180)**2
                area *= math.cos(math.radians(y))
                if not 38 <= area <= 250000:
                    continue
                height, measured = city_height(row, area)
                ex, nz = local_point(region, x, y)
                score = height if measured else height * .86
                result.append((score, row["id"], i, (math.floor(ex / 500), math.floor(nz / 500)),
                               height, measured, row["geometry"]))
    return sorted(result, reverse=True)


def pick_buildings(region, candidates):
    from shapely import from_wkb

    current = []
    used = set()
    cells = defaultdict(int)

    def choose(candidate):
        _, feature_id, _, cell, height, measured, wkb = candidate
        if feature_id in used:
            return False
        used.add(feature_id)
        poly = footprint(region, from_wkb(wkb))
        if not poly:
            return False
        cells[cell] += 1
        current.append([round(height * 10), poly, measured])
        return True

    # Give each core its own skyline allocation. Fill the remaining places from nearby
    # blocks in order of their current representation and their tallest available building.
    for i in range(len(region.downtown)):
        count = 0
        for candidate in candidates:
            if candidate[2] == i and choose(candidate):
                count += 1
                if count == 260 // len(region.downtown):
                    break

    groups = defaultdict(deque)
    for candidate in candidates:
        if candidate[1] not in used:
            groups[candidate[3]].append(candidate)
    queue = [(cells[cell], -group[0][0], cell) for cell, group in groups.items()]
    heapq.heapify(queue)
    while queue and len(current) < BUILDINGS_PER_REGION:
        _, _, cell = heapq.heappop(queue)
        group = groups[cell]
        choose(group.popleft())
        if group:
            heapq.heappush(queue, (cells[cell], -group[0][0], cell))
    return current
