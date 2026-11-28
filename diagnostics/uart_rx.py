import argparse
import math
import sys
import time

import serial


def receive(port, duration, emit):
    """Read raw bytes for the requested interval from a port with a short timeout."""
    started = time.monotonic()
    total = 0
    while time.monotonic() - started < duration:
        data = port.read(min(256, port.in_waiting) or 1)
        if data:
            emit(f"{time.monotonic() - started:.3f}s  {data.hex(' ')}")
            total += len(data)
    return total


def main():
    parser = argparse.ArgumentParser(description="Inspect incoming UART bytes (8N1)")
    parser.add_argument("device")
    parser.add_argument("--baud", type=int, required=True)
    parser.add_argument("--seconds", type=float, default=3)
    args = parser.parse_args()
    if args.baud <= 0 or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("baud and duration must be positive finite values")
    try:
        with serial.Serial(args.device, args.baud, timeout=min(0.05, args.seconds)) as port:
            count = receive(port, args.seconds, print)
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f"received_bytes={count}")
    return 0 if count else 2


if __name__ == "__main__":
    sys.exit(main())

