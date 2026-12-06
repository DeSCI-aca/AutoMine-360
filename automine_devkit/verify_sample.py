"""Verify a staged AutoMine-360 sample against its SHA-256 manifest."""

import argparse
import json
from pathlib import Path

from make_public_sample import checksum


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample", type=Path)
    args = parser.parse_args()
    root = args.sample.resolve()
    try:
        entries = json.loads((root / "manifest.json").read_text(encoding="utf-8"))["sha256"]
        if not entries:
            raise ValueError("Manifest contains no files")
        for name, expected in entries.items():
            path = (root / name).resolve()
            if not path.is_relative_to(root) or checksum(path) != expected:
                raise ValueError(f"Verification failed: {name}")
        print(f"Verified {len(entries)} files")
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
