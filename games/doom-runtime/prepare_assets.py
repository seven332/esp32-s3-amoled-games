#!/usr/bin/env python3
"""Prepare the Doom runtime's packed IWAD and optional attract recordings."""

import argparse
import hashlib
import io
import json
import struct
import tempfile
import urllib.request
import zipfile
import zlib
from collections.abc import Iterable
from pathlib import Path

RELEASE = "freedoom-0.13.0"
ARCHIVE_URL = f"https://github.com/freedoom/freedoom/releases/download/v0.13.0/{RELEASE}.zip"
ARCHIVE_SHA256 = "3f9b264f3e3ce503b4fb7f6bdcb1f419d93c7b546f4df3e874dd878db9688f59"
BLOCK_SIZE = 8192
MAX_WAD_SIZE = 32 * 1024 * 1024
MAX_EXTRA_DEMOS = 16
MAX_DEMO_SIZE = 256 * 1024
MAX_DEMO_WAD_SIZE = 512 * 1024


def read_demo(path: Path) -> bytes:
    with path.open("rb") as source:
        return source.read(MAX_DEMO_SIZE + 1)


def demo_pack(directory: Path, iwad: bytes) -> Iterable[tuple[Path, bytes]]:
    manifest = json.loads(Path(__file__).with_name("attract-demo-pack.json").read_text())
    if hashlib.sha256(iwad).hexdigest() != manifest["iwad_sha256"]:
        raise ValueError("The demo pack requires the pinned Freedoom Phase 1 IWAD")

    for entry in manifest["recordings"]:
        path = directory / entry["file"]
        data = read_demo(path)
        if hashlib.sha256(data).hexdigest() != entry["sha256"]:
            raise ValueError(f"{path}: recording SHA-256 does not match the demo pack")
        if entry.get("source_version") == 106:
            # This recording uses the same four-byte commands with an older version marker.
            data = bytes([109]) + data[1:]
        if "keep_tics" in entry:
            # The source records several minutes after finishing the level.
            data = data[:13 + entry["keep_tics"] * 4] + b"\x80"
        yield path, data


def demo_wad(recordings: Iterable[tuple[Path, bytes]], iwad: bytes) -> bytes:
    count, directory = struct.unpack_from("<II", iwad, 4)
    entries = iwad[directory:directory + count * 16]
    names = {name.rstrip(b"\0").upper() for _, _, name in struct.iter_unpack("<II8s", entries)}
    contents = bytearray()
    lumps = bytearray()
    seen = set()
    for path, data in recordings:
        if not 18 <= len(data) <= MAX_DEMO_SIZE or data[0] != 109:
            raise ValueError(f"{path}: expected a classic Doom 1.9 recording up to 256 KiB")
        if data[1] > 4 or data[4] or data[8:13] != b"\0\1\0\0\0":
            raise ValueError(f"{path}: expected a single-player recording")
        episode, level = data[2:4]
        map_name = f"MAP{level:02d}" if b"MAP01" in names else f"E{episode}M{level}"
        if map_name.encode() not in names:
            raise ValueError(f"{path}: map {map_name} is missing from the IWAD")
        end = next((i for i in range(17, len(data), 4) if data[i] == 0x80), None)
        if data[13] == 0x80 or end is None:
            raise ValueError(f"{path}: expected at least one complete input tick and an end marker")
        data = data[:end + 1]  # Leave out the recording port's optional footer.
        if data in seen:
            continue
        seen.add(data)
        name = f"ATTR{len(seen):02d}".encode()
        lumps.extend(struct.pack("<II8s", 12 + len(contents), len(data), name))
        contents.extend(data)
    if 12 + len(contents) + len(lumps) > MAX_DEMO_WAD_SIZE:
        raise ValueError("The demo WAD must fit within 512 KiB")
    return struct.pack("<4sII", b"PWAD", len(seen), 12 + len(contents)) + contents + lumps


def pack_wad(wad: bytes) -> bytes:
    if not wad.startswith(b"IWAD") or not 12 <= len(wad) <= MAX_WAD_SIZE:
        raise ValueError("Expected an IWAD between 12 bytes and 32 MiB")
    count, directory = struct.unpack_from("<II", wad, 4)
    if not 0 < count <= 65536 or directory < 12 or directory + count * 16 > len(wad):
        raise ValueError("Invalid IWAD directory")
    entries = memoryview(wad)[directory:directory + count * 16]
    for start, size, _ in struct.iter_unpack("<II8s", entries):
        if size and start + size > len(wad):
            raise ValueError("IWAD lump extends past the end of the file")
    offsets = []
    chunks = []
    offset = 8 + 4 * ((len(wad) + BLOCK_SIZE - 1) // BLOCK_SIZE + 1)
    for start in range(0, len(wad), BLOCK_SIZE):
        block = wad[start:start + BLOCK_SIZE]
        encoded = zlib.compress(block, level=9)
        stored = encoded if len(encoded) < len(block) else block
        offsets.append(offset)
        chunks.append(stored)
        offset += len(stored)
    if offset > MAX_WAD_SIZE:
        raise ValueError("Packed IWAD exceeds the reader's 32 MiB file size limit")
    offsets.append(offset)
    return b"".join((struct.pack("<4sI", b"DWZ2", len(wad)),
                     struct.pack(f"<{len(offsets)}I", *offsets), *chunks))


def write_wad(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    staged = tempfile.NamedTemporaryFile(dir=path.parent, delete=False)
    try:
        with staged:
            staged.write(data)
        Path(staged.name).replace(path)
    finally:
        Path(staged.name).unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="LittleFS staging directory")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--archive", type=Path, help="Use an already downloaded Freedoom release ZIP")
    source.add_argument("--iwad", type=Path, help="Pack a compatible local IWAD")
    recordings = parser.add_mutually_exclusive_group()
    recordings.add_argument("--demo", type=Path, action="append", default=[], help="Add a local .lmp recording")
    recordings.add_argument("--demo-pack", type=Path, help="Directory of source .lmp files for the device demo pack")
    parser.add_argument("--demo-wad", type=Path, help="Write a demo-only PWAD to embed in firmware")
    args = parser.parse_args()
    if bool(args.demo or args.demo_pack) != bool(args.demo_wad) or len(args.demo) > MAX_EXTRA_DEMOS:
        parser.error(f"Use --demo-wad with --demo-pack or one to {MAX_EXTRA_DEMOS} --demo files")
    notices = {}
    if args.iwad:
        wad = args.iwad.read_bytes()
    else:
        if args.archive:
            archive = args.archive.read_bytes()
        else:
            with urllib.request.urlopen(ARCHIVE_URL, timeout=60) as response:
                archive = response.read()
        if hashlib.sha256(archive).hexdigest() != ARCHIVE_SHA256:
            parser.error("Freedoom archive SHA-256 did not match the pinned release")
        with zipfile.ZipFile(io.BytesIO(archive)) as release:
            wad = release.read(f"{RELEASE}/freedoom1.wad")
            for name in ("COPYING.txt", "CREDITS.txt", "CREDITS-MUSIC.txt"):
                notices[name] = release.read(f"{RELEASE}/{name}")

    try:
        packed = pack_wad(wad)
        if args.demo_wad:
            inputs = demo_pack(args.demo_pack, wad) if args.demo_pack else (
                (path, read_demo(path)) for path in args.demo
            )
            demos = demo_wad(inputs, wad)
            write_wad(args.demo_wad, demos)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    target = args.output / "doom"
    target.mkdir(parents=True, exist_ok=True)
    for name, content in notices.items():
        (target / name).write_bytes(content)
    write_wad(target / "game.wad", packed)
    label = args.iwad.name if args.iwad else "Freedoom Phase 1"
    print(f"{label}: {len(wad):,} → {len(packed):,} bytes")


if __name__ == "__main__":
    main()
