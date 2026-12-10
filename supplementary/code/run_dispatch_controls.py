"""Compare flight-energy costs on the same fixed trajectories and task set."""

import argparse
import csv
from itertools import combinations, permutations
import json
from pathlib import Path
import sys
import zipfile

import numpy as np


POLICIES = ('distance_and_payload', 'planned_time_and_payload', 'motion_and_payload', 'gong_reference')
BUDGETS_KJ = (35, 45, 55)
ROUNDING = 9


def read_inputs(root):
    analysis = root / 'analysis'
    revision = root / 'TITS/无人机配送论文_复算材料.zip'
    with zipfile.ZipFile(revision) as archive:
        candidates = list(csv.DictReader(archive.read('results/candidate_costs.csv').decode().splitlines()))
    task_file = analysis / 'results/compliant_tasks_v1/tasks.jsonl'
    trajectory_file = analysis / 'results/real_route_candidates/processed_v2/candidate_analysis_compact.json'
    tasks = [json.loads(row) for row in task_file.read_text().splitlines()]
    trajectories = json.loads(trajectory_file.read_text())
    coords = {field['id']: np.asarray(field['nodes'])
              for field in json.loads((analysis / 'real_route_campaign.json').read_text())['maps']}
    return candidates, trajectories, tasks, coords


def fixed_candidates(rows, payload_limit):
    options = {}
    for row in rows:
        if row['retained'] != 'True':
            continue
        edge = (row['map_id'], int(row['source_id']), int(row['target_id']))
        options.setdefault(edge, []).append(row)
    selected = {}
    for edge, choices in options.items():
        intercept = np.array([float(x['corrected_intercept_j']) for x in choices])
        slope = np.array([float(x['slope_j_per_kg']) for x in choices])
        ranking = [int(x['profile_rank']) for x in choices]
        winner = min(range(len(choices)), key=lambda i: (intercept[i], ranking[i]))
        hi_cost = intercept + slope * payload_limit
        assert hi_cost[winner] <= np.min(hi_cost) + 1.e-8, edge
        selected[edge] = choices[winner]
    return selected


def vector_gong(bemt, vel, acc, payloads, base_mass):
    xy_speed = np.linalg.norm(vel[:, :2], axis=1)
    xy_accel = np.linalg.norm(acc[:, :2], axis=1)
    dot_product = (vel[:, :2] * acc[:, :2]).sum(axis=1)
    specific_thrust = acc.copy()
    specific_thrust[:, 2] += bemt.G
    tilt = np.linalg.norm(specific_thrust, axis=1) / bemt.G
    parameters = (xy_speed, xy_accel, dot_product, tilt, vel[:, 2], acc[:, 2])
    # Reuse the archived scalar evaluator with broadcasting. Verify corner values
    # before using it for the full payload array.
    probes = [(0, 0), (len(vel) // 2, len(payloads) // 2), (len(vel) - 1, len(payloads) - 1)]
    scalar = [bemt.bemt_power_scalar(*(p[i] for p in parameters), float(base_mass + payloads[j]))
              for i, j in probes]
    bemt.max = np.maximum
    try:
        powers = bemt.bemt_power_scalar(*(column[:, None] for column in parameters),
                                       base_mass + payloads[None, :])
    finally:
        del bemt.max
    np.testing.assert_allclose([powers[i, j] for i, j in probes], scalar, rtol=1.e-12, atol=1.e-8)
    return np.maximum(powers, 0.0)


def travel_tables(trajectories, selected, maps, coords, payloads):
    from multi_candidate_envelope import arc_length_resample
    from trajectory_dynamics import prepare_geometry
    from uav_physical_config import UAV_CONFIG
    import offline_path_energy_bemt as bemt

    index = {obj['metrics']['candidate_id']: obj for obj in trajectories['records']}
    spacing = trajectories['config']['spacing']
    tables = np.full((len(POLICIES), len(maps), 11, 11, len(payloads)), np.inf)
    model = UAV_CONFIG.power_model
    empty_nominal_power = model.beta_mass * UAV_CONFIG.base_mass_kg + model.intercept
    power_w = empty_nominal_power + model.beta_mass * payloads
    edge_rows = []
    for (map_id, src, dst), line in sorted(selected.items()):
        rec = index[line['candidate_id']]
        subpaths = rec['record']['segments']
        time_s = 0.0
        gong_j = np.zeros(len(payloads))
        for segment, speeds in zip(subpaths, json.loads(rec['metrics']['speed_policy_json']), strict=True):
            geom = prepare_geometry(arc_length_resample(np.asarray(segment['sample_positions']), spacing_m=spacing))
            speeds = np.asarray(speeds)
            assert len(geom.points) == len(speeds) and speeds[0] == speeds[-1] == 0.0
            v_mid = (speeds[:-1] + speeds[1:]) / 2.0
            dt = geom.segment_lengths / v_mid
            tangent = geom.segment_tangents
            v = v_mid[:, None] * tangent
            a = (np.diff(speeds) / dt)[:, None] * tangent
            a += (v_mid**2)[:, None] * geom.segment_curvature_vectors
            time_s += dt.sum()
            gong_j += dt @ vector_gong(bemt, v, a, payloads, UAV_CONFIG.base_mass_kg)
        np.testing.assert_allclose(time_s, float(line['time_s']), rtol=1.e-10, atol=1.e-8)
        straight_m = float(np.linalg.norm(coords[map_id][src] - coords[map_id][dst]))
        vmax = UAV_CONFIG.max_speed_mps
        amax = UAV_CONFIG.max_total_acc_mps2
        straight_s = (2.0 * np.sqrt(straight_m / amax) if straight_m <= vmax**2 / amax
                      else straight_m / vmax + vmax / amax)
        motion_j = float(line['corrected_intercept_j']) + float(line['slope_j_per_kg']) * payloads
        costs = np.vstack([straight_s * power_w, time_s * power_w, motion_j, gong_j])
        tables[:, maps.index(map_id), src, dst] = costs
        for load, values in zip(payloads, costs.T, strict=True):
            edge_rows.append({'map_id': map_id, 'source_id': src, 'target_id': dst, 'candidate_id': line['candidate_id'],
                              'payload_kg': load, 'straight_time_s': straight_s, 'planned_time_s': time_s}
                             | dict(zip(POLICIES, values, strict=True)))
    return tables, edge_rows


def route_design(masses):
    trips = []
    weights = []
    pilot = []
    for size in (1, 2, 3):
        routes = np.array(list(permutations(range(1, 11), size)))
        load = masses[:, routes - 1]
        remaining = np.cumsum(load[:, :, ::-1], axis=2)[:, :, ::-1]
        full = np.concatenate((remaining, np.zeros((*remaining.shape[:2], 1))), axis=2)
        legal = full[:, :, 0] <= 0.35 + 1.e-9
        pilot.extend([tuple(int(i) for i in row) for row in routes])
        weights.append(full[legal].ravel())
        trips.append((routes, full.round(ROUNDING), legal))
    mass_values = np.unique(np.concatenate(weights).round(ROUNDING))
    assert np.all(mass_values >= 0.0) and np.all(mass_values <= 0.35)

    indices = {}
    for index, nodes in enumerate(pilot):
        mask = sum(1 << (node - 1) for node in nodes)
        indices.setdefault(mask, []).append(index)
    subset_choices = {mask: np.array(sorted(part, key=lambda i: pilot[i])) for mask, part in indices.items()}
    masks = []
    for mask in range(1, 1 << 10):
        bit = mask & -mask
        remaining = [1 << node for node in range(10) if (mask ^ bit) & (1 << node)]
        options = [bit + sum(part) for n in (0, 1, 2) for part in combinations(remaining, n)]
        options = np.array(sorted(options, key=lambda x: tuple(i for i in range(10) if x & (1 << i))))
        masks.append((mask, options, mask ^ options))
    return trips, mass_values, pilot, subset_choices, masks


def sum_routes(tables, map_index, trips, mass_values):
    results = []
    for routes, payload, legal in trips:
        # Disallowed routes are masked after indexing; clip their payload index.
        weight_index = np.searchsorted(mass_values, payload).clip(max=len(mass_values) - 1)
        np.testing.assert_allclose(mass_values[weight_index[legal]], payload[legal], rtol=0.0, atol=1.e-9)
        depots = np.zeros((len(routes), 1), dtype=int)
        src = np.concatenate((depots, routes), axis=1)
        dst = np.concatenate((routes, depots), axis=1)
        energy = tables[:, map_index[:, None, None], src, dst, weight_index].sum(axis=3)
        results.append(np.where(legal, energy, np.inf))
    return np.concatenate(results, axis=2)


def compare_solutions(all_costs, tasks, definitions, subsets, masks):
    from rescore_routes import solve_partition

    rows = []
    for budget_kj in BUDGETS_KJ:
        battery = np.full(len(tasks), budget_kj * 1000.0)
        gong = all_costs[POLICIES.index('gong_reference')]
        reference_energy, _, _, _ = solve_partition(gong, subsets, masks, battery)
        for method, route_costs in zip(POLICIES, all_costs, strict=True):
            objective, energy, breaches, chosen = solve_partition(route_costs, subsets, masks, battery, gong)
            feasible = np.isfinite(objective)
            for i, task in enumerate(tasks):
                actual_feasible = bool(feasible[i] and breaches[i] == 0)
                reg = None
                if actual_feasible:
                    assert np.isfinite(reference_energy[i]) and energy[i] >= reference_energy[i] - 1.e-7
                    reg = 100.0 * (energy[i] / reference_energy[i] - 1.0)
                routes = sorted(definitions[ix] for ix in chosen[i])
                rows.append({
                    'task_id': task['task_id'], 'map_id': task['map_id'], 'budget_kj': budget_kj,
                    'policy': method, 'solver_feasible': bool(feasible[i]), 'gong_optimum_feasible': bool(np.isfinite(reference_energy[i])),
                    'selected_gong_feasible': actual_feasible, 'selected_over_budget_trips': int(breaches[i]),
                    'prediction_j': float(objective[i]) if feasible[i] else None,
                    'same_trips_gong_j': float(energy[i]) if feasible[i] else None,
                    'optimal_gong_j': float(reference_energy[i]) if np.isfinite(reference_energy[i]) else None,
                    'excess_over_gong_optimum_pct': reg,
                    'trips': json.dumps(routes),
                })
    return rows


def group_summary(rows):
    metrics = []
    groups = [('all', 'all'), *(('budget', budget) for budget in BUDGETS_KJ),
              *(('map', name) for name in sorted({r['map_id'] for r in rows}))]
    for group, value in groups:
        for method in POLICIES:
            samples = [r for r in rows if r['policy'] == method
                       and (group == 'all' or r['budget_kj' if group == 'budget' else 'map_id'] == value)]
            valid = [r['excess_over_gong_optimum_pct'] for r in samples if r['selected_gong_feasible']]
            metrics.append({
                'group': group, 'value': value, 'policy': method, 'cases': len(samples),
                'solver_feasible': sum(r['solver_feasible'] for r in samples),
                'gong_optimum_feasible': sum(r['gong_optimum_feasible'] for r in samples),
                'selected_gong_feasible': sum(r['selected_gong_feasible'] for r in samples),
                'selected_over_budget_cases': sum(r['selected_over_budget_trips'] > 0 for r in samples),
                'no_solution_when_gong_feasible': sum(r['gong_optimum_feasible'] and not r['solver_feasible'] for r in samples),
                'mean_excess_pct_when_gong_feasible': np.mean(valid) if valid else None,
            })
    return metrics


def matched_comparison(rows):
    base = {(r['task_id'], r['budget_kj']): r for r in rows if r['policy'] == 'planned_time_and_payload'}
    ours = {(r['task_id'], r['budget_kj']): r for r in rows if r['policy'] == 'motion_and_payload'}
    out = []
    for group, selector in [('all', None), *(('budget', b) for b in BUDGETS_KJ),
                            *(('map', name) for name in sorted({r['map_id'] for r in rows}))]:
        pairs = [(r, ours[k]) for k, r in base.items()
                 if group == 'all' or r['budget_kj' if group == 'budget' else 'map_id'] == selector]
        both = [(b, o) for b, o in pairs if b['solver_feasible'] and o['solver_feasible']]
        both_gong = [(b, o) for b, o in both if b['selected_gong_feasible'] and o['selected_gong_feasible']]
        rel = np.array([100.0 * (o['same_trips_gong_j'] / b['same_trips_gong_j'] - 1.0) for b, o in both_gong])
        out.append({'group': group, 'value': selector, 'same_trips': sum(b['trips'] == o['trips'] for b, o in both),
                    'joint_solved': len(both), 'joint_gong_feasible': len(rel),
                    'motion_vs_planned_mean_pct': float(rel.mean()) if len(rel) else None,
                    'motion_vs_planned_median_pct': float(np.median(rel)) if len(rel) else None,
                    'motion_cheaper_cases': int(np.count_nonzero(rel < -1.e-8)),
                    'motion_costlier_cases': int(np.count_nonzero(rel > 1.e-8))})
    return out


def write_csv(path, rows):
    with path.open('w', encoding='utf-8', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'results')
    args = parser.parse_args()
    root = args.root.resolve()
    sys.path[:0] = [str(root / 'analysis'), str(root / 'drone_sim/ego-planner-swarm/delivery_scheduling'),
                   str(root / 'TITS/无人机配送论文_复算材料.zip') + '/scripts']
    from uav_physical_config import UAV_CONFIG

    candidates, trajectories, tasks, coords = read_inputs(root)
    maps = sorted(coords)
    masses = np.array([t['package_masses_kg'] for t in tasks])
    assert masses.shape == (480, 10) and np.all((0.05 <= masses) & (masses <= 0.125))
    map_index = np.array([maps.index(t['map_id']) for t in tasks])
    trips, mass_values, definitions, subsets, masks = route_design(masses)
    selected = fixed_candidates(candidates, UAV_CONFIG.max_payload_kg)
    assert len(selected) == 308
    tables, edge_rows = travel_tables(trajectories, selected, maps, coords, mass_values)
    costs = sum_routes(tables, map_index, trips, mass_values)
    rows = compare_solutions(costs, tasks, definitions, subsets, masks)
    assert len(rows) == len(POLICIES) * len(BUDGETS_KJ) * 480
    summaries = group_summary(rows)
    matched = matched_comparison(rows)
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / 'dispatch_edge_costs.csv', edge_rows)
    write_csv(args.output / 'dispatch_task_controls.csv', rows)
    write_csv(args.output / 'dispatch_summary.csv', summaries)
    summary = {'matched': matched, 'overall': [r for r in summaries if r['group'] == 'all']}
    (args.output / 'dispatch_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
