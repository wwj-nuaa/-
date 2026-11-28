import argparse
import sys
from pathlib import Path

import cv2
import numpy as np


def frames(directory):
    paths = sorted(directory.glob("frame_[0-9][0-9][0-9][0-9][0-9][0-9].ppm"))
    if not paths:
        raise ValueError(f"{directory}: no captured frames")
    for index, path in enumerate(paths):
        if path.name != f"frame_{index:06d}.ppm":
            raise ValueError(f"missing frame at index {index}")
        # Read via pathlib so a non-ASCII directory also works on Windows.
        data = np.frombuffer(path.read_bytes(), dtype=np.uint8)
        image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        if image is None:
            raise ValueError(f"{path}: cannot decode frame")
        yield path, image


def main():
    parser = argparse.ArgumentParser(description="Inspect a camera capture directory")
    parser.add_argument("directory", type=Path)
    parser.add_argument("--show", action="store_true", help="display frames, Esc stops playback")
    parser.add_argument("--interval-ms", type=int, default=100)
    args = parser.parse_args()
    if args.interval_ms < 1:
        parser.error("--interval-ms must be positive")
    window_open = False
    try:
        count = 0
        for path, image in frames(args.directory):
            count += 1
            print(f"{path.name} {image.shape[1]}x{image.shape[0]}")
            if args.show:
                cv2.imshow("Camera replay", image)
                window_open = True
                if cv2.waitKey(args.interval_ms) == 27:
                    break
        print(f"decoded={count}")
        return 0
    except (ValueError, OSError, cv2.error) as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        if window_open:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main())

