#!/usr/bin/env python3
"""Generate a Nav2 keepout-filter mask from an existing map_server map.

The mask has the same size and origin as the source map. Keepout cells are
black (0, occupied); every other cell is white (254). Only numpy is needed
(PGM and PNG are read/written here without PIL).

Rectangles are given in a local frame: --rect-local CX CY CYAW_DEG F0 F1 L0 L1
means a frame at map pose (CX, CY, CYAW_DEG) and the area forward F0..F1 m,
left L0..L1 m. May be repeated. Polygons use map coordinates:
--polygon x1,y1 x2,y2 x3,y3 ...  (may be repeated).

Example (start (-3.57,-4.73) facing 84 deg, step about 3 m ahead; forbid
forward 2.4..5.0 m, 3.5 m to each side):

  python3 make_keepout_mask.py --map ~/maps/room.yaml --out ~/maps/room_keepout \\
      --rect-local -3.57 -4.73 84 2.4 5.0 -3.5 3.5 --preview ~/maps/room_keepout.png

Then: ros2 launch fishbot_autonomy exploration.launch.py \\
      keepout_mask:=$HOME/maps/room_keepout.yaml

Limitation: the source map origin yaw is assumed to be 0 (map_server default).
"""
import argparse
import math
import os
import re
import struct
import sys
import zlib

import numpy as np

KEEPOUT_VALUE = 0
FREE_VALUE = 254


# ---------------------------------------------------------------- map I/O
def read_map_yaml(path):
    """Minimal parser for map_server yaml (flat key: value). Returns dict."""
    info = {}
    with open(path, encoding="utf-8") as stream:
        for line in stream:
            line = line.split("#", 1)[0].strip()
            if not line or ":" not in line:
                continue
            key, value = line.split(":", 1)
            info[key.strip()] = value.strip()
    for key in ("image", "resolution", "origin"):
        if key not in info:
            raise ValueError("map yaml missing key: " + key)
    image = info["image"].strip("'\"")
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    origin = [float(v) for v in info["origin"].strip("[]").split(",")]
    return {"image": image, "resolution": float(info["resolution"]), "origin": origin}


def read_pgm(path):
    """Read a binary (P5) or ASCII (P2) PGM into a uint8/uint16 array (H, W)."""
    with open(path, "rb") as stream:
        data = stream.read()
    tokens = []
    pos = 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while data[pos:pos + 1] not in (b"\n", b""):
                pos += 1
            continue
        match = re.compile(rb"\S+").match(data, pos)
        tokens.append(match.group())
        pos = match.end()
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b"P5":
        pos += 1  # single whitespace after maxval
        dtype = np.uint8 if maxval < 256 else ">u2"
        arr = np.frombuffer(data, dtype=dtype, count=width * height, offset=pos)
    elif magic == b"P2":
        arr = np.array(data[pos:].split(), dtype=np.int64)[:width * height]
    else:
        raise ValueError("unsupported PGM magic: %r" % magic)
    return arr.reshape(height, width)


def write_pgm(path, array):
    height, width = array.shape
    with open(path, "wb") as stream:
        stream.write(b"P5\n# keepout mask\n%d %d\n255\n" % (width, height))
        stream.write(np.ascontiguousarray(array, dtype=np.uint8).tobytes())


def write_png_rgb(path, rgb):
    height, width, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[row].tobytes() for row in range(height))

    def chunk(tag, payload):
        body = tag + payload
        return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    with open(path, "wb") as stream:
        stream.write(b"\x89PNG\r\n\x1a\n")
        stream.write(chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)))
        stream.write(chunk(b"IDAT", zlib.compress(raw, 9)))
        stream.write(chunk(b"IEND", b""))


# --------------------------------------------------------------- geometry
def cell_centers(width, height, resolution, origin):
    """Map-frame (x, y) arrays of every cell centre; row 0 is the top (max y)."""
    cols = origin[0] + (np.arange(width) + 0.5) * resolution
    rows = origin[1] + (height - 1 - np.arange(height) + 0.5) * resolution
    return np.meshgrid(cols, rows)


def rect_local_mask(xs, ys, cx, cy, cyaw_deg, f0, f1, l0, l1):
    yaw = math.radians(cyaw_deg)
    dx, dy = xs - cx, ys - cy
    forward = dx * math.cos(yaw) + dy * math.sin(yaw)
    left = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return ((forward >= min(f0, f1)) & (forward <= max(f0, f1))
            & (left >= min(l0, l1)) & (left <= max(l0, l1)))


def polygon_mask(xs, ys, points):
    """Even-odd ray casting for cell centres inside the polygon (map frame)."""
    if len(points) < 3:
        raise ValueError("polygon needs at least 3 points")
    inside = np.zeros(xs.shape, dtype=bool)
    n = len(points)
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        if y1 == y2:
            continue
        crosses = (y1 > ys) != (y2 > ys)
        x_at = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (xs < x_at)
    return inside


def build_mask(width, height, resolution, origin, rects=(), polygons=()):
    """Return a bool array (H, W), True where keepout."""
    xs, ys = cell_centers(width, height, resolution, origin)
    keep = np.zeros((height, width), dtype=bool)
    for rect in rects:
        keep |= rect_local_mask(xs, ys, *rect)
    for poly in polygons:
        keep |= polygon_mask(xs, ys, poly)
    return keep


def mask_yaml_text(pgm_name, resolution, origin):
    return ("image: %s\nmode: trinary\nresolution: %s\norigin: [%s, %s, %s]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
            % (pgm_name, repr(resolution), repr(origin[0]), repr(origin[1]), repr(origin[2])))


def make_preview(base, keep):
    gray = np.clip(base.astype(np.float64) * (255.0 / max(int(base.max()), 1)), 0, 255).astype(np.uint8)
    rgb = np.stack([gray, gray, gray], axis=-1)
    red = np.array([255, 0, 0], dtype=np.float64)
    rgb[keep] = (0.5 * rgb[keep] + 0.5 * red).astype(np.uint8)
    return rgb


# ------------------------------------------------------------------- CLI
def parse_polygon(tokens):
    points = []
    for token in tokens:
        x, y = token.split(",")
        points.append((float(x), float(y)))
    return points


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--map", required=True, help="source map_server yaml")
    parser.add_argument("--out", required=True, help="output prefix (writes <out>.pgm and <out>.yaml)")
    parser.add_argument("--rect-local", nargs=7, type=float, action="append", default=[],
                        metavar=("CX", "CY", "CYAW_DEG", "F0", "F1", "L0", "L1"))
    parser.add_argument("--polygon", nargs="+", action="append", default=[],
                        metavar="X,Y", help="polygon vertices in map coordinates")
    parser.add_argument("--preview", help="write a PNG with the keepout area in red")
    args = parser.parse_args(argv)

    if not args.rect_local and not args.polygon:
        parser.error("give at least one --rect-local or --polygon")
    info = read_map_yaml(args.map)
    base = read_pgm(info["image"])
    height, width = base.shape
    if len(info["origin"]) > 2 and abs(info["origin"][2]) > 1e-9:
        print("warning: map origin yaw != 0 is ignored", file=sys.stderr)
    keep = build_mask(width, height, info["resolution"], info["origin"],
                      rects=[tuple(r) for r in args.rect_local],
                      polygons=[parse_polygon(p) for p in args.polygon])

    out = np.where(keep, KEEPOUT_VALUE, FREE_VALUE).astype(np.uint8)
    pgm_path = args.out + ".pgm"
    write_pgm(pgm_path, out)
    with open(args.out + ".yaml", "w", encoding="utf-8") as stream:
        stream.write(mask_yaml_text(os.path.basename(pgm_path), info["resolution"], info["origin"]))
    if args.preview:
        write_png_rgb(args.preview, make_preview(base, keep))
    print("mask %dx%d, keepout cells: %d (%.2f m^2) -> %s"
          % (width, height, int(keep.sum()), keep.sum() * info["resolution"] ** 2, args.out + ".yaml"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
