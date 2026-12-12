#!/usr/bin/env python3
"""Build FlightSim's seekable texture pack from an equirectangular Earth image.

Every resolution level is stored by default. Leave levels out to shrink the file:

    python make_earth_tiles.py world.jpg earth_tiles.tns --list-levels
    python make_earth_tiles.py world.jpg earth_tiles.tns --strip 0          # no full-size level
    python make_earth_tiles.py world.jpg earth_tiles.tns --strip 21600,5400
    python make_earth_tiles.py world.jpg earth_tiles.tns --keep 2,3,4,5,6,7
    python make_earth_tiles.py world.jpg earth_tiles.tns -i                 # choose from a menu

The simulator substitutes the nearest stored level for any that is missing.
"""

from argparse import ArgumentParser
from pathlib import Path
from struct import Struct, pack
import zlib

from PIL import Image


TILE = 64
STORED_EDGE = TILE + 1  # Extra right and bottom texels for bilinear filtering.
# FSEARTH2 = FSEARTH1 header plus a bitmask of the levels stored in the pack (bit 0 = full size).
HEADER = Struct("<8s5I")
ENTRY = Struct("<2I")


def level_sizes(width, height):
    yield width, height
    while width > 256:
        width, height = (width + 1) // 2, (height + 1) // 2
        yield width, height


def parse_levels(spec, sizes):
    """Turn "0,2" or "21600,5400" into a set of level numbers. Values >= len(sizes) match a width."""
    found = set()
    for item in spec.replace(" ", ",").split(","):
        if not item:
            continue
        value = int(item)
        if value < len(sizes):
            found.add(value)
        else:
            matches = [i for i, (w, _) in enumerate(sizes) if w == value]
            if not matches:
                raise ValueError(f"No level is {value} pixels wide (levels: {describe(sizes)}).")
            found.add(matches[0])
    return found


def describe(sizes):
    return ", ".join(f"{i}={w}x{h}" for i, (w, h) in enumerate(sizes))


def choose_levels(sizes, strip, keep, interactive):
    """Return the sorted list of level numbers that will be stored."""
    everything = set(range(len(sizes)))
    if keep is not None:
        chosen = parse_levels(keep, sizes)
    elif strip is not None:
        chosen = everything - parse_levels(strip, sizes)
    elif interactive:
        print("Texture levels:")
        for i, (w, h) in enumerate(sizes):
            tiles = ((w + TILE - 1) // TILE) * ((h + TILE - 1) // TILE)
            print(f"  [{i}] {w:>6} x {h:<6} {tiles:>7,} tiles, about {w * h * 3 // 1024 // 1024:>4} MB uncompressed RGB")
        answer = input("Levels to STRIP (numbers or widths, e.g. 0 or 21600,10800; blank keeps all): ").strip()
        chosen = everything - parse_levels(answer, sizes) if answer else everything
    else:
        chosen = everything
    if not chosen:
        raise ValueError("At least one texture level must be kept.")
    return sorted(chosen)


def read_tile(image, x, y, wrap_longitude=True):
    width, height = image.size
    if x + STORED_EDGE <= width and y + STORED_EDGE <= height:
        return image.crop((x, y, x + STORED_EDGE, y + STORED_EDGE)).tobytes()

    # The globe wraps across the date line. A regional texture repeats its edge pixels.
    end_y = min(y + STORED_EDGE, height)
    right = min(STORED_EDGE, width - x)
    strip = image.crop((x, y, x + right, end_y)).tobytes()
    extra = STORED_EDGE - right
    wrap = image.crop((0, y, extra, end_y)).tobytes() if extra and wrap_longitude else b""
    rows = []
    for i in range(end_y - y):
        row = strip[i * right:(i + 1) * right]
        edge = wrap[i * extra:(i + 1) * extra] if wrap_longitude else row[-1:] * extra
        rows.append(row + edge)
    return b"".join(rows) + rows[-1] * (STORED_EDGE - len(rows))


def build(image, output, strip=None, keep=None, interactive=False):
    if image.width != image.height * 2 or not 256 <= image.width <= 32768:
        raise ValueError("Expected a 2:1 equirectangular image 256–32768 pixels wide.")

    # A shared palette keeps neighboring tiles' colors consistent at all levels.
    training = image.resize((min(image.width, 2700), min(image.height, 1350)), Image.Resampling.BOX)
    palette = training.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    channels = palette.getpalette()
    colors = [(channels[i] >> 3) << 11 | (channels[i + 1] >> 2) << 5 | (channels[i + 2] >> 3)
              for i in range(0, 768, 3)]
    sizes = list(level_sizes(*image.size))
    stored = choose_levels(sizes, strip, keep, interactive)
    mask = sum(1 << level for level in stored)
    print("Storing levels:", ", ".join(f"{i}={sizes[i][0]}x{sizes[i][1]}" for i in stored), flush=True)
    skipped = [i for i in range(len(sizes)) if i not in stored]
    if skipped:
        print("Stripping levels:", ", ".join(f"{i}={sizes[i][0]}x{sizes[i][1]}" for i in skipped), flush=True)
    tile_count = sum(((sizes[i][0] + TILE - 1) // TILE) * ((sizes[i][1] + TILE - 1) // TILE) for i in stored)
    index = bytearray(tile_count * ENTRY.size)
    pending = output.with_suffix(output.suffix + ".tmp")
    with pending.open("wb") as data:
        data.write(HEADER.pack(b"FSEARTH2", *image.size, len(sizes), TILE, mask))
        data.write(pack("<256H", *colors))
        index_start = data.tell()
        data.seek(index_start + len(index))
        entry = 0
        for level, (width, height) in enumerate(sizes):
            if level:
                image = image.resize((width, height), Image.Resampling.BOX)
            if level not in stored:
                print(f"Level {level}: {width} x {height} (stripped)", flush=True)
                continue
            indexed = image.quantize(palette=palette, dither=Image.Dither.NONE)
            for y in range(0, height, TILE):
                for x in range(0, width, TILE):
                    raw = read_tile(indexed, x, y)
                    if raw.count(raw[:1]) == len(raw):
                        ENTRY.pack_into(index, entry, 0, raw[0])
                    else:
                        payload = zlib.compress(raw)
                        if len(payload) >= len(raw):
                            payload = raw
                        ENTRY.pack_into(index, entry, data.tell(), len(payload))
                        data.write(payload)
                    entry += ENTRY.size
            print(f"Level {level}: {width} x {height}", flush=True)
            indexed.close()
        end = data.tell()
        data.seek(index_start)
        data.write(index)
        data.truncate(end)
    pending.replace(output)
    print(f"{output.name}: {end:,} bytes, {tile_count:,} independent tiles", flush=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("output", type=Path)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--strip", metavar="LEVELS",
                        help="levels to leave out, comma separated; use level numbers (0 = full size) "
                             "or widths, e.g. --strip 0 or --strip 21600,10800")
    choice.add_argument("--keep", metavar="LEVELS",
                        help="levels to keep (all others are left out), e.g. --keep 1,2,3,4,5,6,7")
    choice.add_argument("-i", "--interactive", action="store_true",
                        help="list the levels and ask which ones to strip")
    parser.add_argument("--list-levels", action="store_true",
                        help="print the levels for this image and exit")
    args = parser.parse_args()
    # The expected full-resolution source has 233 million pixels.
    Image.MAX_IMAGE_PIXELS = 300_000_000
    with Image.open(args.image) as image:
        if args.list_levels:
            print(describe(list(level_sizes(*image.size))))
            return
        build(image if image.mode == "RGB" else image.convert("RGB"), args.output,
              args.strip, args.keep, args.interactive)


if __name__ == "__main__":
    main()
