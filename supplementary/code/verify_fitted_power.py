"""Reproduce the deployed PX4-convention regression from the archived flight logs."""

import argparse
import csv
import json
from pathlib import Path
import re

import numpy as np


FLIGHT_ARCHIVE = 'legacy/drone_flydate'
AIRFRAME_MASS_KG = 2.614


def read_columns(path, fields):
    with path.open(newline='') as stream:
        return np.array([[float(row[field]) for field in fields] for row in csv.DictReader(stream)])


def read_battery(path):
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        voltage = 'voltage_v' if 'voltage_v' in reader.fieldnames else 'voltage_filtered_v'
        current = 'current_a' if 'current_a' in reader.fieldnames else 'current_filtered_a'
        return np.asarray([(float(row['timestamp']) / 1e6, float(row[voltage]), abs(float(row[current])))
                           for row in reader])


def read_motion(path):
    return read_columns(path, ('timestamp', 'vx', 'vy', 'vz', 'ax', 'ay', 'az'))


def total_mass(name):
    grams = re.findall(r'(\d+)g', name)
    if 'none' in name:
        return AIRFRAME_MASS_KG
    if grams:
        return AIRFRAME_MASS_KG + sum(float(g) / 1000 for g in grams)
    return AIRFRAME_MASS_KG + (0.216 if 'two' in name else 0.102 if 'one' in name else 0.0)


def sample_windows(windows, battery, motion, mass):
    features, power = [], []
    for lo, hi, count in windows:
        time = np.linspace(lo, hi, count)
        vx, vy, vz, ax, ay, az = [np.interp(time, motion[:, 0] / 1e6, col) for col in motion[:, 1:].T]
        speed, acceleration = np.hypot(vx, vy), np.hypot(ax, ay)
        positive, negative = np.maximum(vz, 0), np.maximum(-vz, 0)
        abs_az = np.abs(az)
        features.append(np.column_stack((speed, acceleration, speed * acceleration, positive, negative,
                                         abs_az, positive * abs_az, negative * abs_az,
                                         np.full(count, mass), np.ones(count))))
        power.append(np.interp(time, battery[:, 0], battery[:, 1] * battery[:, 2]))
    if features:
        return np.vstack(features), np.concatenate(power)
    return None


def horizon(path):
    try:
        battery = read_battery(next(path.glob('*battery_status*.csv')))
        motion = read_motion(next(path.glob('*vehicle_local_position*.csv')))
        arming = float(next(path.glob('*arming_time*.csv')).read_text().splitlines()[1])
        with next(path.glob('*mission_event*.csv')).open(newline='') as stream:
            events = list(csv.DictReader(stream))
    except StopIteration:
        return None

    battery_starts = np.flatnonzero(battery[:, 2] > 5.)
    if not len(battery_starts):
        battery_starts = np.flatnonzero(battery[:, 2] > 1.)
    if not len(battery_starts):
        return None
    offset = arming - battery[battery_starts[0], 0]
    commands = sorted((float(row['timestamp']), row['step_index'])
                      for row in events if row['event_type'] == 'CMD_PUBLISH')
    finishes = sorted((float(row['timestamp']), row['step_index'])
                      for row in events if row['event_type'] == 'EXEC_FINISH')
    windows = []
    for start, step in commands:
        finish = next((time for time, key in finishes if key == step), None)
        if finish is None:
            continue
        lo, hi = start - offset, finish - offset
        if hi - lo >= 1.:
            windows.append((lo, hi, int(max((hi - lo) * 20, 10))))
    return sample_windows(windows, battery, motion, total_mass(path.name))


def vertical(battery_path):
    name = battery_path.name.partition('_battery_status')[0]
    battery = read_battery(battery_path)
    motion = read_motion(next(battery_path.parent.glob(f'{name}_vehicle_local_position*.csv')))
    lo = max(battery[:, 0].min(), motion[:, 0].min() / 1e6) + 15
    hi = min(battery[:, 0].max(), motion[:, 0].max() / 1e6) - 15
    if hi <= lo + 5:
        return None
    return sample_windows([(lo, hi, max(20, int((hi - lo) * 20)))], battery, motion, total_mass(name))


def ridge(x, y, alpha):
    return np.linalg.solve(x.T @ x + np.eye(x.shape[1]) * alpha, x.T @ y)


def fit(vertical_groups, horizontal_groups):
    xv, yv = zip(*vertical_groups)
    xh, yh = zip(*horizontal_groups)
    xv, xh = np.vstack(xv), np.vstack(xh)
    bv = ridge(xv[:, 3:], np.concatenate(yv), .1)
    residual = np.concatenate(yh) - xh[:, 3:] @ bv
    bh = ridge(xh[:, :3], residual, 1.)
    return np.concatenate((bh, bv))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    here = Path(__file__).resolve().parent
    parser.add_argument('--root', type=Path, default=here.parents[1])
    parser.add_argument('--output', type=Path, default=here / 'results/fitted_power_provenance.json')
    args = parser.parse_args()
    archive = args.root / FLIGHT_ARCHIVE
    horizontal = [(p.name, g) for p in sorted((archive / 'Move_go').iterdir())
                  if p.is_dir() and (g := horizon(p)) is not None]
    vertical_groups = [(p.name, g) for p in sorted((archive / 'UP_Down').glob('*battery_status*.csv'))
                       if (g := vertical(p)) is not None]
    coefficients = fit([g for _, g in vertical_groups], [g for _, g in horizontal])
    # Original coefficients before remapping the two vertical channels to map axes.
    archived = np.array([-4.632193, 1.607096, -1.792312, 37.398257, 32.866718,
                         2.205095, -1.125359, -7.765615, 479.157831, -597.256536])
    np.testing.assert_allclose(coefficients, archived, atol=5e-7, rtol=0)
    descriptions = {}
    for group_name, groups in (('horizontal', horizontal), ('vertical', vertical_groups)):
        descriptions[group_name] = {
            'flights': len(groups),
            'samples': sum(len(y) for _, (_, y) in groups),
            'payload_g': sorted({round((x[0, -2] - 2.614) * 1000) for _, (x, _) in groups}),
            'sample_counts_by_flight': {name: len(y) for name, (_, y) in groups},
        }
    result = {
        'sample_groups': descriptions,
        'ridge_penalty_vertical': 0.1,
        'ridge_penalty_horizontal': 1.0,
        'coefficients_px4_axes': coefficients.tolist(),
        'max_abs_difference_to_stored_coefficients': float(np.max(np.abs(coefficients - archived))),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(f'Matched all deployed coefficients to six decimal places using '
          f'{descriptions["horizontal"]["samples"]} horizontal and '
          f'{descriptions["vertical"]["samples"]} vertical samples.')


if __name__ == '__main__':
    main()
