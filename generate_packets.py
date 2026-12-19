#!/usr/bin/env python3
"""Generate reproducible packet input for the scheduler project.

Example:
    python generate_packets.py --count 50000 --seed 2026 --output packets_50000.csv

This writes data only; it does not replace or run the C++ scheduler.
"""

import argparse
import csv
import random

FIELDS = [
    "packet_id",
    "arrival_time_ns",
    "size_bytes",
    "priority",
    "flow_id",
    "deadline_ns",
]


def generate(count: int, seed: int, output_path: str) -> None:
    rng = random.Random(seed)
    arrival_ns = 0

    with open(output_path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=FIELDS)
        writer.writeheader()

        for packet_id in range(1, count + 1):
            # Mix separated arrivals with short bursts sharing nearly the same time.
            if packet_id == 1 or rng.random() < 0.18:
                arrival_ns += rng.randint(1_000, 50_000)
            else:
                arrival_ns += rng.randint(0, 200)

            size_bytes = rng.randint(64, 1_518)
            priority = rng.choices([0, 1, 2, 3, 4, 5, 6, 7],
                                   weights=[8, 14, 18, 18, 16, 12, 8, 6])[0]
            flow_id = rng.randint(1, 1_000)

            # Give higher-priority packets somewhat tighter latency budgets.
            budget_ns = rng.randint(2_000_000, 8_000_000) + priority * 500_000
            deadline_ns = arrival_ns + budget_ns

            writer.writerow({
                "packet_id": packet_id,
                "arrival_time_ns": arrival_ns,
                "size_bytes": size_bytes,
                "priority": priority,
                "flow_id": flow_id,
                "deadline_ns": deadline_ns,
            })


def main() -> None:
    parser = argparse.ArgumentParser(description="Create deterministic packet CSV data.")
    parser.add_argument("--count", type=int, default=50_000,
                        help="number of packet records (default: 50000)")
    parser.add_argument("--seed", type=int, default=2026,
                        help="random seed for repeatable output (default: 2026)")
    parser.add_argument("--output", default="packets_50000.csv",
                        help="CSV output filename (default: packets_50000.csv)")
    args = parser.parse_args()

    if args.count < 1:
        parser.error("--count must be at least 1")
    if args.seed < 0:
        parser.error("--seed must be non-negative")

    generate(args.count, args.seed, args.output)
    print("Generated {:,} packets in '{}' (seed {}).".format(
        args.count, args.output, args.seed))
    print("CSV columns: " + ",".join(FIELDS))


if __name__ == "__main__":
    main()
