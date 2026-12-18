#!/usr/bin/env python3
"""Add the STM32N6 boot ROM header to a first-stage image.

The boot ROM loads the image from the external flash to 0x34180000 and starts
it. The header (version 2.3, see ST UM3234) is unauthenticated, which only works
on chips that are not locked to signed images.
"""

import argparse
import struct
import sys

HEADER_SIZE = 0x400
LOAD_ADDRESS = 0x34180000 + HEADER_SIZE
# the boot ROM copies at most 512 KiB, including the header
MAX_SIZE = 512 * 1024 - HEADER_SIZE
RAM_END = 0x34400000


def add_header(image: bytes) -> bytes:
    if not 8 <= len(image) <= MAX_SIZE:
        raise ValueError(f"image has {len(image)} bytes, at most {MAX_SIZE} fit")

    stack, entry = struct.unpack_from("<II", image)

    if not LOAD_ADDRESS < stack <= RAM_END:
        raise ValueError(f"unexpected initial stack pointer 0x{stack:08x}")

    if not (entry & 1 and LOAD_ADDRESS <= entry < LOAD_ADDRESS + len(image)):
        raise ValueError(f"entry point 0x{entry:08x} is not in an image at 0x{LOAD_ADDRESS:08x}")

    image += bytes(-len(image) % 32)

    header = bytearray(HEADER_SIZE)
    fields = {
        0x00: 0x324D5453,  # magic "STM2"
        0x64: sum(image) & 0xFFFFFFFF,  # checksum of the payload
        0x68: 0x00020300,  # header version
        0x6C: 0x1C0 + len(image),  # image length, includes the padding header
        0x70: entry,
        0x78: 0xFFFFFFFF,  # load address, unused
        0x84: 0x80000000,  # extension flags: padding only, no authentication
        0x88: 0x1A0,  # length of the extension headers after the base header
        0x8C: 0x10,  # binary type: first-stage bootloader
        0xA0: 0xFFFF5453,  # padding extension header
        0xA4: 0x1A0,  # and its length
    }

    for offset, value in fields.items():
        struct.pack_into("<I", header, offset, value)

    return bytes(header) + image


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="raw binary linked to 0x%08x" % LOAD_ADDRESS)
    parser.add_argument("output", help="image for the start of the external flash")
    args = parser.parse_args()

    with open(args.input, "rb") as f:
        image = f.read()

    try:
        output = add_header(image)
    except ValueError as e:
        print(f"{args.input}: {e}", file=sys.stderr)
        return 1

    with open(args.output, "wb") as f:
        f.write(output)

    return 0


if __name__ == "__main__":
    sys.exit(main())
