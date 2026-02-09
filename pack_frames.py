#!/usr/bin/env python3
"""Pack JPEG frames into a single binary for ESP32 flash partition.

Binary format:
  Offset 0:  uint32_t  frame_count
  Offset 4:  uint16_t  frame_width
  Offset 6:  uint16_t  frame_height
  Offset 8:  uint16_t  target_fps
  Offset 10: uint16_t  reserved (0)
  Offset 12: frame_count * 8 bytes index table:
             [uint32_t offset_from_start, uint32_t size] per frame
  Then:      concatenated JPEG data
"""

import os
import struct
import glob
import sys

FRAMES_DIR = "frames"
OUTPUT     = "video.bin"
WIDTH      = 466
HEIGHT     = 466
FPS        = 8

def main():
    pattern = os.path.join(FRAMES_DIR, "frame_*.jpg")
    files = sorted(glob.glob(pattern))
    if not files:
        print(f"No frames found in {FRAMES_DIR}/")
        sys.exit(1)

    frame_count = len(files)
    header_size = 12  # 4+2+2+2+2
    index_size  = frame_count * 8  # 4+4 per frame
    data_offset = header_size + index_size

    print(f"Packing {frame_count} frames...")

    # Read all frame data
    frame_data = []
    total_size = 0
    for f in files:
        with open(f, "rb") as fh:
            data = fh.read()
        frame_data.append(data)
        total_size += len(data)

    print(f"Total JPEG data: {total_size / 1024 / 1024:.2f} MB")
    print(f"Average frame size: {total_size / frame_count:.0f} bytes")

    # Build binary
    with open(OUTPUT, "wb") as out:
        # Header
        out.write(struct.pack("<I", frame_count))
        out.write(struct.pack("<HHH", WIDTH, HEIGHT, FPS))
        out.write(struct.pack("<H", 0))  # reserved

        # Index table
        current_offset = data_offset
        for data in frame_data:
            out.write(struct.pack("<II", current_offset, len(data)))
            current_offset += len(data)

        # JPEG data
        for data in frame_data:
            out.write(data)

    file_size = os.path.getsize(OUTPUT)
    print(f"Output: {OUTPUT} ({file_size / 1024 / 1024:.2f} MB)")
    print(f"Partition offset will be 0x210000 (app gets 2MB)")
    print(f"Max partition size: {(16*1024*1024 - 0x210000) / 1024 / 1024:.1f} MB")

    if file_size > (16 * 1024 * 1024 - 0x210000):
        print("WARNING: video.bin exceeds available flash partition!")
        sys.exit(1)
    else:
        print("OK - fits in flash partition")

if __name__ == "__main__":
    main()
