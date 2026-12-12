#!/usr/bin/env python3
"""Build NYC's 40 m/px aerial texture and simplified building footprints for FlightSim."""

from argparse import ArgumentParser
from collections import defaultdict
import json
import math
from pathlib import Path
from struct import Struct, unpack_from
from urllib.parse import urlencode
from urllib.request import Request, urlopen
import zlib

import numpy as np
from PIL import Image

from make_earth_tiles import ENTRY, TILE, read_tile

RADIUS = 6371000
IMAGE_SIZE = 1280
METERS_PER_PIXEL = 40
CENTER_LAT, CENTER_LON = 40.697, -73.978
HALF_LAT = math.degrees(IMAGE_SIZE * METERS_PER_PIXEL / (2 * RADIUS))
HALF_LON = HALF_LAT / math.cos(math.radians(CENTER_LAT))
BBOX = (CENTER_LON - HALF_LON, CENTER_LAT - HALF_LAT,
        CENTER_LON + HALF_LON, CENTER_LAT + HALF_LAT)
NAIP = "https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer/exportImage"
BUILDINGS = "https://data.cityofnewyork.us/resource/5zhs-2jue.geojson"
# Manhattan, Bronx, Brooklyn, Queens, Staten Island. Reserve models in every borough.
BUILDING_COUNTS = (100, 15, 25, 25, 15)
HEADER = Struct("<8s4I4i2I")
MAX_VERTICES = 8


def download(url, target, params=None):
    if target.exists():
        return
    if params:
        url += "?" + urlencode(params)
    request = Request(url, headers={"User-Agent": "FlightSim NYC scenery builder"})
    with urlopen(request, timeout=45) as response:
        data = response.read()
    pending = target.with_suffix(target.suffix + ".tmp")
    pending.write_bytes(data)
    pending.replace(target)


def get_inputs(cache):
    cache.mkdir(parents=True, exist_ok=True)
    metadata = cache / "nyc_imagery.json"
    photo = cache / "nyc_naip.png"
    download(NAIP, metadata, {
        "bbox": ",".join(f"{v:.10f}" for v in BBOX), "bboxSR": 4326, "imageSR": 4326,
        "size": f"{IMAGE_SIZE * 2},{IMAGE_SIZE * 2}", "adjustAspectRatio": "false",
        "interpolation": "RSP_BilinearInterpolation", "format": "png32", "f": "pjson",
    })
    info = json.loads(metadata.read_text(encoding="utf-8-sig"))
    extent = info["extent"]
    bounds = tuple(extent[key] for key in ("xmin", "ymin", "xmax", "ymax"))
    if (extent["spatialReference"].get("latestWkid", extent["spatialReference"]["wkid"]) != 4326
            or any(abs(a - b) > 1e-6 for a, b in zip(bounds, BBOX))):
        raise ValueError("Aerial image extent does not match the NYC grid.")
    if not info["href"].startswith("https://imagery.nationalmap.gov/"):
        raise ValueError("Expected an image URL from the USGS imagery service.")
    download(info["href"], photo)
    files = []
    for i, _ in enumerate(BUILDING_COUNTS, start=1):
        path = cache / f"nyc_{i}.geojson"
        lo, hi = i * 1000000, (i + 1) * 1000000
        download(BUILDINGS, path, {
            "$select": "the_geom,height_roof,bin,doitt_id,name,shape_area",
            "$where": f"height_roof > 15 and bin > {lo} and bin < {hi}",
            "$order": "height_roof DESC,doitt_id", "$limit": 600,
        })
        files.append(path)
    return photo, files


def globe_underlay(path, bounds, size):
    """Read the small area of the original globe needed to feather the city edges."""
    data = path.read_bytes()
    magic, w, h, n, edge = unpack_from("<8s4I", data)
    if magic not in (b"FSEARTH1", b"FSEARTH2") or edge != TILE:
        raise ValueError("Expected a FlightSim earth_tiles.tns file.")
    palette_at = 28 if magic == b"FSEARTH2" else 24
    colors = np.frombuffer(data, dtype="<u2", count=256, offset=palette_at)
    palette = np.stack(((colors >> 11) << 3, ((colors >> 5) & 63) << 2, (colors & 31) << 3), axis=1)
    mask = unpack_from("<I", data, 24)[0] if palette_at == 28 else (1 << n) - 1
    if not mask & ((1 << n) - 1):
        raise ValueError("The Earth pack contains no texture levels.")
    while not mask & 1:  # The first indexed tiles are at the finest stored level.
        w, h = (w + 1) // 2, (h + 1) // 2
        mask >>= 1
    west, south, east, north = bounds
    x0, x1 = (west / 360 + .5) * w, (east / 360 + .5) * w
    y0, y1 = (.5 - north / 180) * h, (.5 - south / 180) * h
    left, top = math.floor(x0) - 1, math.floor(y0) - 1
    right, bottom = math.ceil(x1) + 1, math.ceil(y1) + 1
    region = np.empty((bottom - top, right - left), dtype=np.uint8)
    tiles = {}
    side = TILE + 1
    columns = (w + TILE - 1) // TILE
    for row in range(top, bottom):
        for col in range(left, right):
            number = (row // TILE) * columns + col // TILE
            if number not in tiles:
                offset, length = ENTRY.unpack_from(data, palette_at + 512 + number * ENTRY.size)
                payload = data[offset:offset + length] if offset else bytes([length]) * (side * side)
                tiles[number] = zlib.decompress(payload) if offset and length < side * side else payload
            region[row - top, col - left] = tiles[number][(row % TILE) * side + col % TILE]
    return Image.fromarray(palette[region].astype(np.uint8)).transform(
        size, Image.Transform.EXTENT, (x0 - left, y0 - top, x1 - left, y1 - top), Image.Resampling.BILINEAR
    )


def city_texture(photo, earth):
    size = (IMAGE_SIZE, IMAGE_SIZE)
    with Image.open(photo) as img:
        if img.width != IMAGE_SIZE * 2 or img.height != IMAGE_SIZE * 2:
            raise ValueError("Unexpected NAIP image size.")
        aerial = img.convert("RGBA").resize(size, Image.Resampling.BOX)
    # Use the base globe wherever NAIP has no coverage. Fade the outer 1.6 km to the
    # base colors before building the mipmaps, so the calculator samples one image.
    array = np.array(aerial)
    distance = np.minimum(np.arange(IMAGE_SIZE), np.arange(IMAGE_SIZE)[::-1])
    weight = np.minimum(distance[:, None], distance[None, :]).clip(0, 40)
    mask = ((array[:, :, 3].astype(np.uint16) * weight + 20) // 40).astype(np.uint8)
    return Image.composite(aerial.convert("RGB"), globe_underlay(earth, BBOX, size), Image.fromarray(mask))


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def hull(points):
    points = sorted(set(points))

    def half(sequence):
        chain = []
        for point in sequence:
            while len(chain) >= 2 and cross(chain[-2], chain[-1], point) <= 0:
                chain.pop()
            chain.append(point)
        return chain[:-1]

    return half(points) + half(reversed(points))


def local_point(longitude, latitude):
    a = math.radians(latitude)
    d = math.radians(longitude - CENTER_LON)
    c = math.radians(CENTER_LAT)
    return (round(RADIUS * math.cos(a) * math.sin(d)),
            round(RADIUS * (math.cos(c) * math.sin(a) - math.sin(c) * math.cos(a) * math.cos(d))))


def footprint(geometry):
    kind, coords = geometry["type"], geometry["coordinates"]
    polygons = [coords] if kind == "Polygon" else coords if kind == "MultiPolygon" else []
    outlines = []
    for polygon in polygons:
        ring = polygon[0]
        if not all(BBOX[0] <= lon <= BBOX[2] and BBOX[1] <= lat <= BBOX[3] for lon, lat in ring):
            continue
        poly = hull(local_point(lon, lat) for lon, lat in ring)
        if len(poly) >= 3:
            area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(poly, poly[1:] + poly[:1]))
            if area >= 40:
                outlines.append((area, poly))
    if not outlines:
        return []
    poly = max(outlines)[1]
    while len(poly) > MAX_VERTICES:
        i = min(range(len(poly)), key=lambda j: cross(poly[j - 1], poly[j], poly[(j + 1) % len(poly)]))
        del poly[i]
    return poly


def borough_buildings(path, count):
    candidates = []
    ids = set()
    features = json.loads(path.read_text(encoding="utf-8-sig"))["features"]
    for feature in features:  # The export is sorted by measured roof height.
        props = feature["properties"]
        key = int(props["bin"])
        height_dm = round(float(props["height_roof"]) * .3048 * 10)
        if key in ids or not 1 <= height_dm <= 8000 or not feature["geometry"]:
            continue
        poly = footprint(feature["geometry"])
        if len(poly) < 3:
            continue
        ids.add(key)
        candidates.append((height_dm, poly))
    if len(candidates) < count:
        raise ValueError(f"{path.name} has too few usable footprints.")
    # Keep the tallest first, then share some of the model budget among neighborhoods.
    chosen = candidates[:count // 2]
    rest = candidates[len(chosen):]
    cells = defaultdict(int)
    for _, poly in chosen:
        cells[neighborhood(poly)] += 1
    while len(chosen) < count:
        i = min(range(len(rest)), key=lambda j: cells[neighborhood(rest[j][1])])
        row = rest.pop(i)
        cells[neighborhood(row[1])] += 1
        chosen.append(row)
    return chosen


def neighborhood(poly):
    return tuple(sum(vertex[axis] for vertex in poly) // (len(poly) * 1800) for axis in range(2))


def build(earth, output, cache):
    photo, footprint_files = get_inputs(cache)
    buildings = [model for path, count in zip(footprint_files, BUILDING_COUNTS)
                 for model in borough_buildings(path, count)]
    buildings.sort(key=lambda item: item[0], reverse=True)
    image = city_texture(photo, earth)
    palette = image.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    channels = palette.getpalette()
    rgb565 = [(channels[i] >> 3) << 11 | (channels[i + 1] >> 2) << 5 | (channels[i + 2] >> 3)
              for i in range(0, 768, 3)]
    sizes = [image.size]
    while max(sizes[-1]) > 16:
        sizes.append(tuple((dimension + 1) // 2 for dimension in sizes[-1]))
    total_tiles = sum(((w + TILE - 1) // TILE) * ((h + TILE - 1) // TILE) for w, h in sizes)
    index = bytearray(total_tiles * ENTRY.size)
    pending = output.with_suffix(output.suffix + ".tmp")
    with pending.open("wb") as data:
        data.seek(HEADER.size)
        data.write(Struct("<256H").pack(*rgb565))
        index_at = data.tell()
        data.seek(index_at + len(index))
        i = 0
        for w, h in sizes:
            if image.size != (w, h):
                image = image.resize((w, h), Image.Resampling.BOX)
            indexed = image.quantize(palette=palette, dither=Image.Dither.NONE)
            for y in range(0, h, TILE):
                for x in range(0, w, TILE):
                    pixels = read_tile(indexed, x, y, wrap_longitude=False)
                    if pixels.count(pixels[:1]) == len(pixels):
                        ENTRY.pack_into(index, i * ENTRY.size, 0, pixels[0])
                    else:
                        compressed = zlib.compress(pixels)
                        payload = compressed if len(compressed) < len(pixels) else pixels
                        ENTRY.pack_into(index, i * ENTRY.size, data.tell(), len(payload))
                        data.write(payload)
                    i += 1
            print(f"NYC mip: {w} x {h}", flush=True)
        building_at = data.tell()
        for height, poly in buildings:
            data.write(Struct("<HH").pack(len(poly), height))
            for x, z in poly:
                data.write(Struct("<hh").pack(x, z))
        data.seek(index_at)
        data.write(index)
        data.seek(0)
        data.write(HEADER.pack(b"FSCITY01", *sizes[0], len(sizes), TILE,
                               *(round(v * 1000000) for v in BBOX), building_at, len(buildings)))
    pending.replace(output)
    print(f"{output.name}: {output.stat().st_size:,} bytes, {len(buildings)} buildings, {total_tiles} tiles")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("earth_tiles", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cache-dir", type=Path, default=Path(".nyc-data"))
    args = parser.parse_args()
    build(args.earth_tiles, args.output, args.cache_dir)


if __name__ == "__main__":
    main()
