"""Compare Leaf's logged climb rate with pressure altitude, in circling and in straight flight.

For each period, error = mean of the IGC VAR field - change in pressure altitude / time. Both come
from the same pressure sensor, so a non-zero average points to the climb filter, not to the air.

    python3 turn_climb_error.py <folder with Leaf IGC files> [...]

Circling: every second lies in a 30 s window that turns at least 360 degrees one way (min 40 s).
Straight: 30 s windows that stay within 45 degrees of their first track, in blocks of about 60 s.
Periods under 5 m/s average ground speed, with gaps over 2 s, or with VAR at -9.9 are left out.
Intervals in brackets are 95% bootstrap intervals, resampling whole flights.
"""
import hashlib
import math
import random
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path


def read_flight(lines):
    extensions = {}
    declaration = next((l for l in lines if l.startswith("I")), "")
    if declaration[1:3].isdigit():
        for i in range(3, 3 + 7 * int(declaration[1:3]), 7):
            field = declaration[i:i + 7]
            extensions[field[4:]] = slice(int(field[:2]) - 1, int(field[2:4]))
    if not {"VAR", "GSP", "TRT"} <= extensions.keys():
        return None
    fixes = []
    for line in lines:
        if not line.startswith("B"):
            continue
        try:
            t = int(line[1:3]) * 3600 + int(line[3:5]) * 60 + int(line[5:7])
            values = [int(line[extensions[code]]) for code in ("GSP", "TRT", "VAR")]
            altitude = int(line[25:30])
        except ValueError:
            continue
        if fixes and t < fixes[-1][0] - 40000:
            t += 86400  # past UTC midnight
        if fixes and t <= fixes[-1][0]:
            continue
        fixes.append((t, altitude, values[0] / 3.6, values[1], values[2] / 10))
    return fixes


def find_periods(fixes):
    n = len(fixes)
    turned, gaps = [0], [0]
    for (t0, _, _, c0, _), (t1, _, _, c1, _) in zip(fixes, fixes[1:]):
        gap = t1 - t0 > 2
        turned.append(turned[-1] + (0 if gap else (c1 - c0 + 180) % 360 - 180))
        gaps.append(gaps[-1] + gap)

    circling, straight = [False] * n, [False] * n
    end = 0
    for i in range(n):
        while end < n - 1 and fixes[end][0] - fixes[i][0] < 30:
            end += 1
        if fixes[end][0] - fixes[i][0] < 30 or gaps[end] != gaps[i]:
            continue
        window = range(i, end + 1)
        if abs(turned[end] - turned[i]) >= 360:
            for k in window:
                circling[k] = True
        elif max(abs(turned[k] - turned[i]) for k in window) < 45:
            for k in window:
                straight[k] = True

    def period(kind, i, j):
        seconds = fixes[j][0] - fixes[i][0]
        part = fixes[i:j + 1]
        speed = statistics.mean(f[2] for f in part)
        if seconds < 40 or gaps[i] != gaps[j] or speed < 5 or min(f[4] for f in part) <= -9.9:
            return None
        climbed = sum(fixes[k][4] * (fixes[k][0] - fixes[k - 1][0]) for k in range(i + 1, j + 1))
        turn_rate = math.radians(abs(turned[j] - turned[i])) / seconds
        return {"kind": kind, "seconds": seconds,
                "error": (climbed - (fixes[j][1] - fixes[i][1])) / seconds,
                "bank": math.degrees(math.atan(turn_rate * speed / 9.81))}

    for kind, mask in (("circling", circling), ("straight", straight)):
        i = 0
        while i < n:
            if not mask[i]:
                i += 1
                continue
            last = i
            while last + 1 < n and mask[last + 1] and gaps[last + 1] == gaps[i]:
                last += 1
            start = i
            while start < last:
                stop = last
                if kind == "straight":
                    stop = next((k for k in range(start, last) if fixes[k][0] - fixes[start][0] >= 60),
                                last)
                yield period(kind, start, stop)
                start = stop
            i = last + 1


def mean_error(periods):
    return sum(p["error"] * p["seconds"] for p in periods) / sum(p["seconds"] for p in periods)


def report(label, periods):
    if not periods:
        print(f"{label:22} none")
        return
    flights = defaultdict(list)
    for p in periods:
        flights[p["flight"]].append(p)
    rng, names = random.Random(1), list(flights)
    means = sorted(mean_error([p for f in rng.choices(names, k=len(names)) for p in flights[f]])
                   for _ in range(1000))
    minutes = sum(p["seconds"] for p in periods) / 60
    print(f"{label:22} {mean_error(periods):+.2f} m/s [{means[25]:+.2f}, {means[975]:+.2f}]  "
          f"{len(flights)} flights, {len(periods)} periods, {minutes:.0f} min")


def main(roots):
    periods, seen, counts = [], set(), Counter()
    for path in sorted(p for root in roots for p in Path(root).rglob("*")
                       if p.suffix.lower() == ".igc"):
        lines = path.read_text(encoding="ascii", errors="replace").splitlines()
        hardware = next((l.split(":", 1)[1].strip() for l in lines if l.startswith("HFRHW")), "")
        fixes = read_flight(lines) if hardware.startswith("v") else None
        if fixes is None:
            counts["not Leaf, or no climb rate"] += 1
            continue
        digest = hashlib.sha256("\n".join(l for l in lines if l.startswith("B")).encode()).digest()
        if digest in seen or len(fixes) < 60:
            counts["duplicate or under 60 fixes"] += 1
            continue
        seen.add(digest)
        counts["used"] += 1
        periods += [dict(p, flight=digest, hardware=hardware) for p in find_periods(fixes) if p]

    print("Files:", dict(counts))
    for kind in ("circling", "straight"):
        chosen = [p for p in periods if p["kind"] == kind]
        report(kind, chosen)
        for hardware in sorted({p["hardware"] for p in chosen}):
            report("  " + hardware, [p for p in chosen if p["hardware"] == hardware])
    circling = [p for p in periods if p["kind"] == "circling"]
    for low, high in ((0, 8), (8, 10), (10, 12), (12, 14), (14, 90)):
        report(f"  bank {low}-{high} deg", [p for p in circling if low <= p["bank"] < high])

    differences = []
    for flight in {p["flight"] for p in circling}:
        pair = [[p for p in periods if p["flight"] == flight and p["kind"] == kind]
                for kind in ("circling", "straight")]
        if all(sum(p["seconds"] for p in side) >= 120 for side in pair):
            differences.append(mean_error(pair[0]) - mean_error(pair[1]))
    if differences:
        print(f"Same flight, circling minus straight: median {statistics.median(differences):+.2f} "
              f"m/s, higher in {sum(d > 0 for d in differences)} of {len(differences)} flights")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
