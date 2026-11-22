#!/usr/bin/env python3
"""Gzip one web asset for embedding in the firmware (used by main/CMakeLists.txt).

    python gzip_asset.py <input> <output.gz>

mtime is fixed to 0 so that identical input gives an identical (reproducible) output.
"""
import gzip
import sys


def main():
    source, target = sys.argv[1], sys.argv[2]
    with open(source, "rb") as f:
        data = f.read()
    with open(target, "wb") as f:
        f.write(gzip.compress(data, compresslevel=9, mtime=0))


if __name__ == "__main__":
    main()
