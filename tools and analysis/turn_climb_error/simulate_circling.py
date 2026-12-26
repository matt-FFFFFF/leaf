"""Simulate the sensors for real flight tracks, to see how Leaf's climb filters behave in turns.

    simulate_circling.py make <work folder> <track.igc> [...]    writes sensor samples
    simulate_circling.py report <work folder>                    reads the replayed climb rates

In between, build the replay program with `make -C sim replay-climb`, and run it twice for every
sample file, once for each filter:

    sim/build/replay_climb NAME.in NAME.out0 0    older hardware: learned gravity
    sim/build/replay_climb NAME.in NAME.out1 1    v3.2.8: acceleration bias in the Kalman filter

Needs numpy and scipy.

The track gives the true path: circles, speed and climb.  Thermal bumps are added as random
acceleration in all three directions, and the pressure sensor sees the height changes they cause.
Their size is set so that total acceleration matches Leaf recordings (see TARGET).

The orientation chip's own algorithm is not public, so it is modelled in two ways: perfect
orientation, and a gyroscope pulled towards the measured acceleration with a time constant.  Turns
and bumps tilt the second one away from true vertical.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.signal import butter, savgol_filter, sosfiltfilt

G = 9.80665
RATE = 20
STILL = 60  # seconds at rest before the track starts
# Average and spread of total acceleration in Leaf recordings (median period, 1 Hz samples)
TARGET = {"circling": (1.066, .114), "straight": (1.028, .083)}
SENSOR_ERROR = {"none": 0.0, "+0.01 g": .01}
TIME_CONSTANTS = (None, 30, 10, 3)


def read_track(path):
    rows = []
    for l in Path(path).read_text(errors="replace").splitlines():
        if l[:1] != "B" or len(l) < 37:
            continue
        t = int(l[1:3]) * 3600 + int(l[3:5]) * 60 + int(l[5:7])
        lat = (int(l[7:9]) + (int(l[9:14]) + int(l[35]) / 10) / 60000) * (-1 if l[14] == "S" else 1)
        lon = (int(l[15:18]) + (int(l[18:23]) + int(l[36]) / 10) / 60000) * (-1 if l[23] == "W" else 1)
        if not rows or t > rows[-1][0]:
            rows.append((t, lat, lon, int(l[25:30])))
    a = np.array(rows, float)
    t = np.arange(a[0, 0], a[-1, 0] + 1)
    lat, lon, alt = (np.interp(t, a[:, 0], a[:, i]) for i in (1, 2, 3))
    east = (lon - lon[0]) * 111320 * np.cos(np.radians(lat[0]))
    north = (lat - lat[0]) * 110540
    return np.c_[east, north, alt]


def true_motion(track):
    p = np.vstack([np.repeat(track[:1], STILL, 0), track])
    # Remove GPS and 1 m rounding noise, keeping 15-25 s circles
    p = np.c_[savgol_filter(p[:, :2], 7, 3, axis=0), savgol_filter(p[:, 2], 15, 2)]
    spline = CubicSpline(np.arange(len(p)), p)
    t = np.arange(0, len(p) - 1, 1 / RATE)
    return t, spline(t), spline(t, 1), spline(t, 2)


def classify(t, velocity):
    """Circling and straight flight, as in turn_climb_error.py."""
    course = np.unwrap(np.arctan2(velocity[:, 0], velocity[:, 1]))
    speed = np.hypot(velocity[:, 0], velocity[:, 1])
    n, w = len(t), 30 * RATE
    circling, straight = np.zeros(n, bool), np.zeros(n, bool)
    for i in range(STILL * RATE, n - w, RATE):
        turned = course[i:i + w] - course[i]
        if speed[i:i + w].mean() < 5:
            continue
        if abs(turned[-1]) >= 2 * np.pi:
            circling[i:i + w] = True
        elif abs(turned).max() < np.pi / 4:
            straight[i:i + w] = True
    return circling, straight & ~circling


def bumps(n, rng):
    """Unit-size random acceleration, mostly 0.1 to 0.8 Hz: gusts and swinging under the wing."""
    x = sosfiltfilt(butter(2, (.1, .8), "band", fs=RATE, output="sos"), rng.normal(size=(n, 3)), axis=0)
    return x / x.std(0)


def smooth(x, seconds):
    return sosfiltfilt(butter(1, 1 / (2 * np.pi * seconds), fs=RATE, output="sos"), x, axis=0)


def integrate(x):
    return np.cumsum(x, 0) / RATE


def fit_bumps(acceleration, noise, mask, target, error):
    def total(size):
        a = acceleration[mask] / G + noise[mask] * [size[1], size[1], size[0]]
        return np.linalg.norm(a + [0, 0, 1], axis=1) + error

    def miss(size):
        r = total(np.abs(size))
        return r.mean() - target[0], r.std() - target[1]
    return np.abs(least_squares(miss, (.08, .1), bounds=(0, .6)).x)


def rotate(q, v):
    w, u = q[0], q[1:]
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


def multiply(a, b):
    return np.r_[a[0] * b[0] - a[1:] @ b[1:], a[0] * b[1:] + b[0] * a[1:] + np.cross(a[1:], b[1:])]


def attitudes(force, velocity):
    """Device axes: up along the smoothed wing force, forward along the track."""
    up = smooth(force, .5)
    up /= np.linalg.norm(up, axis=1)[:, None]
    v = velocity.copy()
    v[:STILL * RATE] = v[STILL * RATE + RATE * 5]
    forward = smooth(v, 1)
    forward -= (forward * up).sum(1)[:, None] * up
    forward /= np.linalg.norm(forward, axis=1)[:, None]
    return np.stack([forward, np.cross(up, forward), up], axis=2)  # device to world


def estimated_up(rotation, force_device, time_constant):
    """Up direction in device axes from a gyroscope with a pull towards measured acceleration."""
    if time_constant is None:
        return rotation[:, 2, :].copy()
    up, out, gain = rotation[0, 2, :].copy(), np.empty((len(rotation), 3)), 1 / RATE / time_constant
    # Turning of the device between samples, as an ideal gyroscope measures it
    steps = np.einsum("nji,njk->nik", rotation[1:], rotation[:-1])
    for i in range(len(rotation)):
        if i:
            up = steps[i - 1] @ up
        a = force_device[i] / np.linalg.norm(force_device[i])
        up = up + gain * (a - up)
        up /= np.linalg.norm(up)
        out[i] = up
    return out


def quaternion_for(up):
    """Rotation that takes the device's estimated up direction to vertical; heading is not used."""
    w = 1 + up[:, 2]
    q = np.c_[w, up[:, 1], -up[:, 0], np.zeros(len(up))]
    return q / np.linalg.norm(q, axis=1)[:, None]


def make(work, tracks):
    work.mkdir(parents=True, exist_ok=True)
    cases = []
    for number, path in enumerate(tracks):
        rng = np.random.default_rng(100 + number)
        t, position, velocity, acceleration = true_motion(read_track(path))
        circling, straight = classify(t, velocity)
        noise = bumps(len(t), rng)
        flying = smooth(circling.astype(float), 3)[:, None]
        started = np.clip((t - STILL) / 10, 0, 1)[:, None]
        for bumpy in (True, False):
            for error_name, error in SENSOR_ERROR.items():
                sizes = {k: fit_bumps(acceleration, noise, m, TARGET[k], error) if bumpy else np.zeros(2)
                         for k, m in (("circling", circling), ("straight", straight))}
                size = sizes["circling"] * flying + sizes["straight"] * (1 - flying)
                extra = noise * np.c_[size[:, 1], size[:, 1], size[:, 0]] * started * G
                # Height must follow the vertical bumps, without drifting away from the track
                speed = integrate(extra[:, 2])
                speed -= smooth(speed, 20)
                height = integrate(speed)
                height -= smooth(height, 20)
                extra[:, 2] = np.gradient(np.gradient(height, 1 / RATE), 1 / RATE)
                climb = velocity[:, 2] + np.gradient(height, 1 / RATE)
                altitude = position[:, 2] + height
                force = (acceleration + extra) / G + [0, 0, 1]
                rotation = attitudes(force, velocity)
                device = np.einsum("nji,nj->ni", rotation, force)
                measured = device * (1 + error) + rng.normal(0, .004, device.shape)
                pressure = 101325 * (1 - altitude / 44331) ** (1 / .190264) + rng.normal(0, 1, len(t))
                for tau in TIME_CONSTANTS:
                    up = estimated_up(rotation, measured, tau)
                    q = quaternion_for(up)
                    name = f"{number}-{'bumpy' if bumpy else 'calm'}-{error_name[:5].strip()}-{tau}"
                    np.c_[measured, q[:, 1:], up, pressure].astype("<f4").tofile(work / f"{name}.in")
                    tilt = np.degrees(np.arccos(np.clip((up * rotation[:, 2, :]).sum(1), -1, 1)))
                    np.savez(work / f"{name}.npz", climb=climb, circling=circling, straight=straight,
                             total=np.linalg.norm(measured, axis=1), tilt=tilt)
                    cases.append(dict(name=name, track=number, bumpy=bumpy, error=error_name, tau=tau))
                print(number, "bumpy" if bumpy else "calm", error_name, "vertical/horizontal bumps (g):",
                      {k: v.round(3).tolist() for k, v in sizes.items()},
                      f"circling {circling.sum() / RATE / 60:.0f} min, straight {straight.sum() / RATE / 60:.0f} min")
    (work / "cases.json").write_text(json.dumps(cases))


def report(work):
    groups = {}
    for case in json.loads((work / "cases.json").read_text()):
        truth = np.load(work / f"{case['name']}.npz")
        for filter_name, suffix in (("older", "0"), ("v3.2.8", "1")):
            out = np.fromfile(work / f"{case['name']}.out{suffix}", "<f4").reshape(-1, 4)
            for kind in ("circling", "straight"):
                m = truth[kind] & np.isfinite(out[:, 0])
                m[:STILL * RATE + 60 * RATE] = False  # leave a minute for the filters to settle
                key = (case["bumpy"], case["error"], str(case["tau"]), filter_name)
                groups.setdefault(key, {}).setdefault(kind, []).append(np.c_[
                    (out[:, 0] - truth["climb"])[m], truth["total"][m], truth["tilt"][m], out[m, 2:]])
    print(f"{'air':6}{'sensor':9}{'time const':11}{'filter':8}{'circling':>9}{'straight':>9}"
          f"{'tilt':>7}{'load':>7}{'spread':>7}{'learned':>9}{'used':>6}   (circling)")
    for key in sorted(groups, key=lambda k: (not k[0], k[1] != "none", k[3], -float(k[2]) if k[2] != "None" else -99)):
        c, s = (np.vstack(groups[key][k]) for k in ("circling", "straight"))
        print(f"{'bumpy' if key[0] else 'calm':6}{key[1]:9}{key[2]:11}{key[3]:8}{c[:, 0].mean():+9.2f}{s[:, 0].mean():+9.2f}"
              f"{c[:, 2].mean():7.1f}{c[:, 1].mean():7.3f}{c[:, 1].std():7.3f}{c[:, 3].mean():9.3f}{c[:, 4].mean():6.2f}")


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("make", "report"):
        sys.exit(__doc__)
    if sys.argv[1] == "make":
        make(Path(sys.argv[2]), sys.argv[3:])
    else:
        report(Path(sys.argv[2]))
