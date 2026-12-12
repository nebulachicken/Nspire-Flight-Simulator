#!/usr/bin/env python3
"""Export global city imagery and build the Landmarks scenery data for FlightSim."""

from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import math
from pathlib import Path
from struct import Struct
import subprocess
from urllib.parse import urlencode
import zlib

import numpy as np
from PIL import Image, ImageDraw

from fetch_landmark_buildings import BUILDINGS_PER_REGION, BUILDING_UNITS, CELL_METERS, building_candidates, local_point, pick_buildings
from landmark_regions import EARTH_RADIUS, REGIONS
from make_earth_tiles import ENTRY, TILE, read_tile
from make_nyc_scenery import HEADER as CITY_HEADER, globe_underlay

GLOBAL_IMAGERY = "https://services.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/export"


def download(url, path, params):
    pending = path.with_suffix(path.suffix + ".tmp")
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["curl", "-fLsS", "--retry", "2", "--connect-timeout", "12",
                    "--max-time", "40", url + "?" + urlencode(params), "-o", str(pending)],
                   check=True)
    return pending


def fetch_imagery(region, cache):
    target = cache / "imagery_world" / f"{region.slug}.png"
    if target.exists():
        return target
    size = 2 * region.size
    source = download(GLOBAL_IMAGERY, target, {
        "bbox": ",".join(f"{v:.10f}" for v in region.bounds), "bboxSR": 4326, "imageSR": 4326,
        "size": f"{size},{size}", "adjustAspectRatio": "false",
        "interpolation": "RSP_BilinearInterpolation", "format": "png32", "f": "image",
    })
    try:
        with Image.open(source) as image:
            if image.size != (size, size):
                raise ValueError(f"Expected a {size} × {size} World Imagery image for {region.name}")
            image.verify()
    except (ValueError, OSError) as error:
        raise ValueError(f"Invalid global aerial/satellite image for {region.name}") from error
    source.replace(target)
    return target


def fetch_all(operation, cache, label, workers=6):
    errors = []
    with ThreadPoolExecutor(max_workers=workers) as pool:
        outstanding = {pool.submit(operation, region, cache): region for region in REGIONS}
        for job in as_completed(outstanding):
            region = outstanding[job]
            try:
                job.result()
                print(f"{label} ready for {region.name}", flush=True)
            except Exception as error:
                errors.append(f"{region.name}: {error}")
    if errors:
        raise RuntimeError("\n".join(errors))


def fetch_buildings(region, cache):
    target = cache / "buildings" / f"{region.slug}.json"
    if target.exists():
        return target
    release = (cache / "overture-release.txt").read_text(encoding="utf-8").strip()
    models = []
    for radius in (5750, 10000, 15000, 20000):
        candidates = building_candidates(region, release, radius)
        models = pick_buildings(region, candidates)
        if len(models) == BUILDINGS_PER_REGION:
            break
    if len(models) != BUILDINGS_PER_REGION:
        raise RuntimeError(
            f"Only {len(models)} usable footprints for {region.name}; "
            f"{BUILDINGS_PER_REGION} are required. Check Overture coverage for this area."
        )
    pending = target.with_suffix(".tmp")
    target.parent.mkdir(parents=True, exist_ok=True)
    pending.write_text(json.dumps(models, separators=(",", ":")), encoding="utf-8")
    pending.replace(target)
    print(f"{region.name}: {len(models)} buildings, {sum(row[2] for row in models)} with source heights", flush=True)
    return target



PREVIEW_W, PREVIEW_H = 144, 70
CATALOG_HEADER = Struct("<8s4I")
CATALOG_ENTRY = Struct("<28s4s2i3I")
BUILDING_HEADER = Struct("<2H")
VERTEX = Struct("<2h")


def city_image(region, source, earth):
    size = (region.size, region.size)
    with Image.open(source) as image:
        aerial = image.convert("RGBA").resize(size, Image.Resampling.BOX)
    opacity = np.asarray(aerial)[:, :, 3].astype(np.uint16)
    positions = np.arange(region.size)
    border = np.minimum(positions, positions[::-1])
    weights = np.minimum(border[:, None], border[None, :]).clip(0, 20)
    mask = ((opacity * weights + 10) // 20).astype(np.uint8)
    return Image.composite(aerial.convert("RGB"), globe_underlay(earth, region.bounds, size),
                           Image.fromarray(mask))


def render_preview(region, image, buildings):
    """Rasterize the same ground texture and building footprints from an oblique viewpoint."""
    width, height = PREVIEW_W * 2, PREVIEW_H * 2
    target_lat, target_lon = region.downtown[0]
    target_x, target_z = local_point(region, target_lon, target_lat)
    eye = np.array([target_x - 1440, 465, target_z - 1950])
    forward = np.array([1440., -375., 1950.])
    forward /= np.linalg.norm(forward)
    right = np.array([forward[2], 0., -forward[0]])
    right /= np.linalg.norm(right)
    up = np.cross(forward, right)
    focal = width * .78
    yy, xx = np.indices((height, width))
    rays = (forward + (xx - (width - 1) * .5)[..., None] * (right / focal)
            + ((height - 1) * .5 - yy)[..., None] * (up / focal))
    down = -rays[:, :, 1]
    depth = eye[1] / np.maximum(down, .001)
    points = eye + rays * depth[..., None]
    lon = region.longitude + np.degrees(points[:, :, 0] / (EARTH_RADIUS * math.cos(math.radians(region.latitude))))
    lat = region.latitude + np.degrees(points[:, :, 2] / EARTH_RADIUS)
    west, south, east, north = region.bounds
    u = np.clip((lon - west) * image.width / (east - west) - .5, 0, image.width - 1)
    v = np.clip((north - lat) * image.height / (north - south) - .5, 0, image.height - 1)
    iu, iv = u.astype(int), v.astype(int)
    u1, v1 = np.minimum(iu + 1, image.width - 1), np.minimum(iv + 1, image.height - 1)
    fu, fv = (u - iu)[..., None], (v - iv)[..., None]
    pixels = np.asarray(image, dtype=float)
    color = ((1 - fv) * ((1 - fu) * pixels[iv, iu] + fu * pixels[iv, u1])
             + fv * ((1 - fu) * pixels[v1, iu] + fu * pixels[v1, u1]))
    sky = np.array([167., 201., 232.]) - np.clip(-down * 140., 0, 42)[..., None] * np.array([1.6, 1., .4])
    fog = np.clip((depth - 1050) / 22000, .04, .93)[..., None]
    color = np.where((down > .003)[..., None], color * (1 - fog) + sky * fog, sky)
    frame = Image.fromarray(np.clip(color, 0, 255).astype(np.uint8))
    painter = ImageDraw.Draw(frame)
    axes = np.stack((right, up, forward))
    draw_order = []
    for height_dm, poly, _ in buildings:
        floor = np.array([(x * BUILDING_UNITS, 0, z * BUILDING_UNITS) for x, z in poly], dtype=float)
        delta = floor.mean(axis=0) - eye
        distance = np.linalg.norm(delta)
        if distance < 12500 and np.dot(delta, forward) > 1:
            draw_order.append((distance, floor, height_dm / 10))
    for distance, floor, building_height in sorted(draw_order, key=lambda entry: -entry[0]):
        roof = floor + (0, building_height, 0)
        ground = (floor - eye) @ axes.T
        upper = (roof - eye) @ axes.T
        if np.any(ground[:, 2] < 1) or np.any(upper[:, 2] < 1):
            continue
        bottom = np.column_stack((width * .5 + ground[:, 0] / ground[:, 2] * focal,
                                  height * .5 - ground[:, 1] / ground[:, 2] * focal))
        top = np.column_stack((width * .5 + upper[:, 0] / upper[:, 2] * focal,
                               height * .5 - upper[:, 1] / upper[:, 2] * focal))
        if (np.max(top[:, 0]) < 0 or np.min(top[:, 0]) >= width or
                np.max(bottom[:, 1]) < 0 or np.min(top[:, 1]) >= height):
            continue
        fade = min(.72, distance / 20000)
        for i, a in enumerate(floor):
            j = (i + 1) % len(floor)
            dx, _, dz = floor[j] - a
            if dz * (eye[0] - a[0]) - dx * (eye[2] - a[2]) <= 0:
                continue
            wall = 165 if abs(dz) > abs(dx) else 114
            light = int(wall * (1 - fade) + 180 * fade)
            painter.polygon([tuple(p) for p in (bottom[i], bottom[j], top[j], top[i])],
                            fill=(light, light + 4, light + 10))
        if eye[1] > building_height:
            light = int(136 * (1 - fade) + 178 * fade)
            painter.polygon([tuple(p) for p in top], fill=(light, light + 5, light + 10))

    color = np.asarray(frame.resize((PREVIEW_W, PREVIEW_H), Image.Resampling.LANCZOS), dtype=np.uint16)
    return ((color[:, :, 0] >> 3) << 11 | (color[:, :, 1] >> 2) << 5 | (color[:, :, 2] >> 3)).astype("<u2").tobytes()


def city_cell(building):
    _, poly, _ = building
    scale = len(poly) * (CELL_METERS // BUILDING_UNITS)
    return (sum(vertex[1] for vertex in poly) // scale, sum(vertex[0] for vertex in poly) // scale)


def store_city(data, region, image, buildings):
    start = data.tell()
    quantized = image.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    colors = quantized.getpalette()
    palette = [(colors[i] >> 3) << 11 | (colors[i + 1] >> 2) << 5 | (colors[i + 2] >> 3)
               for i in range(0, 768, 3)]
    sizes = [image.size]
    while max(sizes[-1]) > 16:
        sizes.append(tuple((length + 1) // 2 for length in sizes[-1]))
    count = sum(((w + TILE - 1) // TILE) * ((h + TILE - 1) // TILE) for w, h in sizes)
    index = bytearray(count * ENTRY.size)
    data.seek(start + CITY_HEADER.size)
    data.write(Struct("<256H").pack(*palette))
    index_at = data.tell()
    data.seek(index_at + len(index))
    tile = 0
    for w, h in sizes:
        if image.size != (w, h):
            image = image.resize((w, h), Image.Resampling.BOX)
        pixels = image.quantize(palette=quantized, dither=Image.Dither.NONE)
        for y in range(0, h, TILE):
            for x in range(0, w, TILE):
                raw = read_tile(pixels, x, y, wrap_longitude=False)
                if raw.count(raw[:1]) == len(raw):
                    ENTRY.pack_into(index, tile * ENTRY.size, 0, raw[0])
                else:
                    zipped = zlib.compress(raw)
                    payload = zipped if len(zipped) < len(raw) else raw
                    ENTRY.pack_into(index, tile * ENTRY.size, data.tell(), len(payload))
                    data.write(payload)
                tile += 1

    building_at = data.tell()
    for height, poly, _ in sorted(buildings, key=city_cell):
        data.write(BUILDING_HEADER.pack(len(poly), height))
        for x, z in poly:
            data.write(VERTEX.pack(x, z))
    end = data.tell()
    data.seek(index_at)
    data.write(index)
    data.seek(start)
    data.write(CITY_HEADER.pack(b"FSCITY02", *sizes[0], len(sizes), TILE,
                               *(round(axis * 1000000) for axis in region.bounds), building_at, len(buildings)))
    data.seek(end)
    return start, end - start


def validate_earth_pack(earth):
    """Fail early with an actionable message instead of a low-level read_bytes traceback."""
    earth = Path(earth)
    if not earth.is_file():
        raise FileNotFoundError(
            f"Earth texture pack not found: {earth.resolve()}\n"
            "Pass the full path to your existing earth_tiles.tns as the first argument, "
            "or copy earth_tiles.tns into this folder. Example:\n"
            '  python make_landmarks.py "C:\\path\\to\\earth_tiles.tns" landmarks.tns '
            "--fetch-imagery --fetch-buildings"
        )
    with earth.open("rb") as source:
        magic = source.read(8)
    if magic not in (b"FSEARTH1", b"FSEARTH2"):
        raise ValueError(
            f"{earth} is not a recognized FlightSim earth_tiles.tns pack "
            "(expected FSEARTH1 or FSEARTH2)."
        )
    return earth


def build(earth, output, cache):
    earth = validate_earth_pack(earth)
    previews = []
    catalog = []
    release = (cache / "overture-release.txt").read_text(encoding="utf-8").strip()
    header_end = CATALOG_HEADER.size + CATALOG_ENTRY.size * len(REGIONS)
    pending = output.with_suffix(output.suffix + ".tmp")
    with pending.open("wb") as data:
        data.seek(header_end + len(REGIONS) * PREVIEW_W * PREVIEW_H * 2)
        for region in REGIONS:
            image = city_image(region, cache / "imagery_world" / f"{region.slug}.png", earth)
            models = json.loads((cache / "buildings" / f"{region.slug}.json").read_text(encoding="utf-8"))
            if len(models) != BUILDINGS_PER_REGION:
                raise ValueError(f"Expected {BUILDINGS_PER_REGION} buildings for {region.name}")
            previews.append(render_preview(region, image, models))
            start, length = store_city(data, region, image, models)
            target_lat, target_lon = region.downtown[0]
            xd, zd = local_point(region, target_lon, target_lat)
            heading = math.degrees(math.atan2(xd, zd)) % 360 if abs(xd) + abs(zd) > 20 else 35.0
            catalog.append(CATALOG_ENTRY.pack(
                region.name.encode("ascii"), region.country.encode("ascii"),
                round(region.latitude * 1000000), round(region.longitude * 1000000),
                round(heading * 1000) % 360000, start, length
            ))
            print(f"{region.name}: {length:,} bytes, {len(models)} buildings, {sum(model[2] for model in models)} source heights", flush=True)
        data.seek(0)
        data.write(CATALOG_HEADER.pack(b"FSLAND01", len(REGIONS), PREVIEW_W, PREVIEW_H, header_end))
        data.write(b"".join(catalog))
        data.write(b"".join(previews))
    pending.replace(output)
    print(f"{output.name}: {output.stat().st_size:,} bytes, {len(REGIONS)} regions, Overture {release}")

def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("earth_tiles", type=Path, nargs="?")
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--cache-dir", default=Path(".landmarks-data"), type=Path)
    parser.add_argument("--fetch-imagery", action="store_true")
    parser.add_argument("--fetch-buildings", action="store_true")
    parser.add_argument("--release", help="Use a specific Overture Maps release")
    args = parser.parse_args()
    if args.earth_tiles is not None or args.output is not None:
        if args.earth_tiles is None or args.output is None:
            parser.error("building a pack requires both earth_tiles and output")
        try:
            validate_earth_pack(args.earth_tiles)
        except (FileNotFoundError, ValueError) as error:
            parser.error(str(error))
    if args.fetch_imagery:
        fetch_all(fetch_imagery, args.cache_dir, "Global imagery", workers=3)
    if args.fetch_buildings:
        from overturemaps.core import get_latest_release

        args.cache_dir.mkdir(parents=True, exist_ok=True)
        release = args.cache_dir / "overture-release.txt"
        if args.release:
            release.write_text(args.release, encoding="utf-8")
        elif not release.exists():
            release.write_text(get_latest_release(), encoding="utf-8")
        fetch_all(fetch_buildings, args.cache_dir, "Building data")
    if args.earth_tiles is not None or args.output is not None:
        if args.earth_tiles is None or args.output is None:
            parser.error("building a pack requires both earth_tiles and output")
        build(args.earth_tiles, args.output, args.cache_dir)


if __name__ == "__main__":
    main()
