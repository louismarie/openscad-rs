#!/usr/bin/env python3
"""Compare the exported spacer meshes with an independent STL reader and Docker OpenSCAD."""

import argparse
import collections
import json
import math
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
IMAGE = "openscad/openscad@sha256:147e48525bec392bcf628d7a6d5ea4ccac71b16251952328f86e1061cbf47c37"


def triangles(path):
    data = path.read_bytes()
    if data.lstrip().startswith(b"solid"):
        points = [tuple(map(float, line.split()[1:])) for line in data.splitlines()
                  if line.strip().startswith(b"vertex ")]
        for offset in range(0, len(points), 3):
            yield points[offset:offset+3]
    else:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) != 84 + 50 * count:
            raise ValueError("Invalid binary STL size")
        for values in struct.iter_unpack("<12x9f2x", data[84:]):
            yield values[:3], values[3:6], values[6:]


def metrics(path):
    vertices = set()
    edges = collections.Counter()
    volumes = []
    for a, b, c in triangles(path):
        vertices.update([a, b, c])
        edges.update([(a, b), (b, c), (c, a)])
        x, y, z = a
        u, v, w = b
        i, j, k = c
        volumes.append((x * (v*k - w*j) + y * (w*i - u*k) + z * (u*j - v*i)) / 6)
    if not volumes or any(a == b or count != 1 or edges[b, a] != 1
                          for (a, b), count in edges.items()):
        raise ValueError(f"{path.name} has an open edge or inconsistent winding")
    axes = list(zip(*vertices))
    return {"triangles": len(volumes), "volume_mm3": math.fsum(volumes),
            "bounds_mm": [[min(axis), max(axis)] for axis in axes],
            "euler": len(vertices) - len(edges)//2 + len(volumes)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=REPO / "target/release/openscad-rs")
    parser.add_argument("--out", type=Path, default=REPO / "target/benchmark")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        shutil.copyfile(REPO / "examples/spacer.scad", root / "spacer.scad")
        subprocess.run([args.binary.resolve(), "-o", "rust.stl", "spacer.scad"], cwd=root, check=True)
        subprocess.run(["docker", "run", "--rm", "--network", "none", "-v", f"{root}:/work",
                        "--entrypoint", "openscad", IMAGE, "-o", "/work/reference.stl",
                        "/work/spacer.scad"], check=True)
        rust = metrics(root / "rust.stl")
        reference = metrics(root / "reference.stl")
    # Difference of two regular 48-sided prisms with radii 10 and 3 mm.
    expected = 5 * 24 * math.sin(math.tau / 48) * (10**2 - 3**2)
    for result in [rust, reference]:
        if (result["euler"] != 0 or result["bounds_mm"] != [[-10, 10], [-10, 10], [0, 5]]
                or not math.isclose(result["volume_mm3"], expected, rel_tol=1e-5)):
            raise ValueError(f"Unexpected spacer geometry: {result}")
    report = {"image": IMAGE, "analytic_volume_mm3": expected, "openscad": reference,
              "openscad-rs": rust}
    args.out.mkdir(exist_ok=True, parents=True)
    (args.out / "spacer.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()
