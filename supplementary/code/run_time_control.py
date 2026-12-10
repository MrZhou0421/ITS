"""Compare energy and minimum-time DP using the same archived corridor."""

import argparse
import csv
import importlib.util
import json
from pathlib import Path

import numpy as np


def load_backend(root):
    path = root / 'drone_sim/ego-planner-swarm/scripts/minco_dp_controlled_backend.py'
    spec = importlib.util.spec_from_file_location('fixed_path', path)
    backend = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(backend)
    # The archived coefficients use down-positive PX4 velocity. The path uses up-positive z.
    backend.ALYASSI_BETA = backend.ALYASSI_BETA[[0, 1, 2, 4, 3, 5, 7, 6, 8, 9]]
    return backend


def compare(backend):
    payload = 0.255
    waypoints = backend.make_corridor21_path(21.12)
    times = backend.segment_times_by_nominal_speed(waypoints, 1.30)
    poly = backend.quintic_trajectory(waypoints, times, dt=0.02)
    ts, p, v, a, _ = backend.rescale_to_limits(*poly)
    poly_score = backend.integrate_models(ts, p, v, a, payload)

    path = backend.sample_spatial_path(p, spacing=0.20)
    physical_power = backend.alyassi_power_from_state
    energy_times, energy_speeds = backend.dp_time_allocate(path, payload, v_num=41)
    # The DP minimizes the sum of power * duration. Unit power makes the same
    # solver minimize duration without changing any feasible transitions.
    backend.alyassi_power_from_state = lambda velocity, acc, mass: np.ones(len(velocity))
    try:
        fast_times, fast_speeds = backend.dp_time_allocate(path, payload, v_num=41)
    finally:
        backend.alyassi_power_from_state = physical_power
    dp_scores = []
    for times, speeds in ((energy_times, energy_speeds), (fast_times, fast_speeds)):
        assert speeds[0] == speeds[-1] == 0.0 and np.all(np.diff(times) > 0.0)
        retimed = backend.retime_path_by_dp_profile(path, times, speeds, dt=0.02)
        t, pos, vel, acc, scale = backend.rescale_to_limits(*retimed)
        assert np.linalg.norm(path[0] - pos[0]) < 1.e-7
        assert np.linalg.norm(path[-1] - pos[-1]) < 1.e-7
        dp_scores.append(backend.integrate_models(t, pos, vel, acc, payload) | {
            'discrete_time_s': float(times[-1]), 'post_scale': scale,
        })
    assert fast_times[-1] <= energy_times[-1] + 1.e-9
    summary = {
        'payload_kg': payload, 'waypoint_polyline_length_m': 21.12, 'spatial_sample_count': len(path),
        'different_speed_nodes': int(np.count_nonzero(energy_speeds != fast_speeds)),
        'quintic_polynomial': poly_score, 'energy_dp': dp_scores[0], 'minimum_time_dp': dp_scores[1],
    }
    trace = np.column_stack((path, energy_times, energy_speeds, fast_times, fast_speeds))
    return summary, trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'results')
    args = parser.parse_args()
    summary, trace = compare(load_backend(args.root.resolve()))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'fixed_path_time_control.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (args.output / 'fixed_path_speed_trace.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('x_m', 'y_m', 'z_m', 'energy_time_s', 'energy_speed_mps', 'minimum_time_s', 'minimum_time_speed_mps'))
        writer.writerows(trace)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
