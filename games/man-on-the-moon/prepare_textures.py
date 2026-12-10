"""Resize the pinned HomeVox maps for the device and embed them as baseline JPEGs."""

import argparse
from pathlib import Path

from PIL import Image


MAPS = {
    "earth_day.jpg": "earth/aarde_dag.jpg",
    "earth_night.jpg": "earth/aarde_nacht.jpg",
    "moon.jpg": "moon/maan.jpg",
    "mars.jpg": "planets/mars.jpg",
    "jupiter.jpg": "planets/jupiter.jpg",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="HomeVox firmware/main/assets directory")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    for filename, source in MAPS.items():
        with Image.open(args.source / source) as image:
            texture = image.convert("RGB").resize((512, 256), Image.Resampling.LANCZOS)
            texture.save(args.output / filename, quality=90, subsampling=0, optimize=True)


if __name__ == "__main__":
    main()
