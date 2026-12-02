"""Select measurement-time windows from the lightweight FAST-LIVO2 audit."""
import argparse
import csv
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--window", nargs=2, action="append", type=float, required=True)
    args = parser.parse_args()
    if any(begin >= end for begin, end in args.window):
        parser.error("each window needs increasing start and end times")

    # Include every substage of each selected update, even if the prior or
    # static gyro observation belongs to the preceding measurement epoch.
    with args.trace.open(newline="") as source:
        reader = csv.DictReader(source)
        selected = {
            row["index"] for row in reader
            if row["stage"] in {"LIO", "VIO"}
            and any(begin <= float(row["stamp_s"]) <= end for begin, end in args.window)
        }
        if not selected:
            raise SystemExit(f"no estimator updates in the requested windows: {args.trace}")
    with args.trace.open(newline="") as source, args.output.open("w", newline="") as destination:
        reader = csv.DictReader(source)
        writer = csv.DictWriter(destination, reader.fieldnames)
        writer.writeheader()
        writer.writerows(row for row in reader if row["index"] in selected)


if __name__ == "__main__":
    main()
