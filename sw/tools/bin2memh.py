#!/usr/bin/env python3
"""Convert a flat binary image into a $readmemh file for main_mem.

One output line per 16-byte memory line, 32 hex digits, little-endian:
byte 0 of the line is bits [7:0]. The image is zero-padded to a whole line.

    riscv32-unknown-elf-objcopy -O binary prog.elf prog.bin
    python3 sw/tools/bin2memh.py prog.bin prog.hex
"""
import sys

LINE_BYTES = 16


def bin_to_lines(data: bytes) -> list[int]:
    pad = (-len(data)) % LINE_BYTES
    data = data + bytes(pad)
    return [int.from_bytes(data[i:i + LINE_BYTES], "little")
            for i in range(0, len(data), LINE_BYTES)]


def write_memh(lines: list[int], path: str) -> None:
    with open(path, "w") as f:
        for v in lines:
            f.write(f"{v:032x}\n")


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 1
    with open(sys.argv[1], "rb") as f:
        write_memh(bin_to_lines(f.read()), sys.argv[2])
    return 0


if __name__ == "__main__":
    sys.exit(main())
