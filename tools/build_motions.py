"""Build selected preset pairs without touching the tracked motion library.

From the repository root, run:
    python tools/build_motions.py stairFlow/ArmDownFree garden/AppleReach

Open the resulting JSON in the viewer. Use --all to stage the entire set.
Each invocation makes a fresh directory under dist/ and leaves the source
catalog and its checksums alone.
"""
import argparse
import json
import re
from pathlib import Path
import sys
from tempfile import mkdtemp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from movement.export import bvh
from movement.presets import render


def build(keys, destination):
    for key in keys:
        if not re.fullmatch(r"[A-Za-z0-9_-]+/[A-Za-z0-9_-]+", key):
            raise ValueError(f"Invalid preset ID {key!r}")
    destination.mkdir(parents=True, exist_ok=True)
    run = Path(mkdtemp(prefix="motions-", dir=destination))
    print(f"Output directory: {run}", flush=True)
    for key in keys:
        clip = render(key, [])
        directory = run / "Motions"
        body = directory / "JSON" / (key + ".json")
        skeleton = directory / "BVH" / (key + ".bvh")
        body.parent.mkdir(parents=True, exist_ok=True)
        skeleton.parent.mkdir(parents=True, exist_ok=True)
        with body.open("x", encoding="utf-8") as stream:
            json.dump(clip, stream, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            stream.write("\n")
        bvh(skeleton, clip)
        print(f"{key}   {len(clip['poses'])} frames   {clip['duration']:.2f} s")
    return run


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("presets", nargs="*", help="One or more published preset IDs")
    parser.add_argument("--all", action="store_true", help="Build every published preset")
    args = parser.parse_args()
    if args.all == bool(args.presets):
        parser.error("Give one or more preset IDs or use --all on its own.")
    recipes = json.loads((ROOT / "skills65" / "presets.json").read_text(encoding="utf-8"))
    keys = list(recipes) if args.all else list(dict.fromkeys(args.presets))
    for key in keys:
        if key not in recipes:
            parser.error(f"Unknown preset {key!r}. Try python motion.py --find WORD.")
    build(keys, ROOT / "dist")


if __name__ == "__main__":
    main()
