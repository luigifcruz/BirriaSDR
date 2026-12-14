#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Luigi C.
# Copyright (c) 2026 m8n6
"""Build the receive-only MT7961 PCIe image offline. Requires GNU binutils."""

import argparse
from hashlib import sha256
from pathlib import Path
import re
import struct
import subprocess
import tempfile


SOURCE = Path(__file__).resolve().with_name("pcie_rx.S")
# Identity of the padded, checksummed image used in the two RK3576 runs.
IMAGE_SHA256 = "b26996820dc67762ae7f5790f00076ceeac805cf0044f72c9040cc2a21f2b640"
TAG = 0x51550001


def checksum(data):
    """PDA checksum adapted from BirriaSDR's tools/rebuild_firmware.py."""
    state = 0
    for (word,) in struct.iter_unpack("<I", data):
        parity = (state & 0x10921111).bit_count() & 1
        state = (state >> 1) ^ (parity << 31) ^ word
    return state


def verify(image):
    if len(image) != 2288 or checksum(image):
        raise ValueError("unexpected transfer size or checksum")
    if sha256(image).hexdigest() != IMAGE_SHA256:
        raise ValueError("image differs from the measured build")


def assemble(prefix):
    tag = re.search(r"^\.equ TAG, (0x[0-9a-f]{8})$", SOURCE.read_text(), re.M)
    if not tag or int(tag[1], 16) != TAG:
        raise ValueError("unexpected protocol tag")
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        obj, elf, raw = (work / ("rx." + ext) for ext in ("o", "elf", "bin"))
        layout = work / "rx.ld"
        layout.write_text(
            "ENTRY(_start)\nSECTIONS { .text 0x00915000 : { *(.text.entry) *(.text*) } }\n"
        )
        subprocess.run(
            [
                prefix + "as",
                "-EL",
                "-march=v3",
                "-mreduced-regs",
                "-mno-all-relax",
                "-o",
                obj,
                SOURCE,
            ],
            check=True,
        )
        subprocess.run([prefix + "ld", "--no-relax", "-T", layout, "-o", elf, obj], check=True)
        subprocess.run([prefix + "objcopy", "-O", "binary", "-j", ".text", elf, raw], check=True)
        code = raw.read_bytes()
    if len(code) != 2260:
        raise ValueError("unexpected program size")
    data = code + bytes(-len(code) % 16) + bytes(16)
    image = data[:-4] + struct.pack("<I", checksum(data))
    verify(image)
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default="nds32le-elf-", help="GNU tool prefix")
    parser.add_argument("output", type=Path, help="new .pda file, outside the source tree")
    args = parser.parse_args()
    image = assemble(args.prefix)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("xb") as out:
        out.write(image)
    print(f"{IMAGE_SHA256}  {args.output}")


if __name__ == "__main__":
    main()
