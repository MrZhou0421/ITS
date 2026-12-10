# Supplementary research artifacts

These files accompany *Energy-Aware Scheduling for Indoor Multi-Stop Drone Delivery Using Planned Flight Trajectories*.

| File | Contents |
| --- | --- |
| [paired_dispatch_energy.csv](data/paired_dispatch_energy.csv) | Complete-task BEMT energy in kJ, including empty returns. The `common_three` cohort has 428 tasks at 55 kJ per sortie. The `planned_time_motion` cohort has 766 task–budget pairs at 45 and 55 kJ. A task–budget pair may appear in both cohorts. A blank cell means the policy was outside that cohort. |
| [paired_gazebo.csv](data/paired_gazebo.csv) | Closed-loop simulation comparison by route, including completion counts, matched rounds and BEMT energy statistics. |
| [offline_prediction_18_routes.csv](data/offline_prediction_18_routes.csv) | Archived offline estimates and SITL reference energies for 18 routes, in kJ. MAPE compares the paired values directly. |
| [fixed_path_speed_trace.csv](data/fixed_path_speed_trace.csv) and [fixed_path_time_control.json](data/fixed_path_time_control.json) | Archived fixed-path speed profiles and energy comparisons. |
| [fitted_power_provenance.json](data/fitted_power_provenance.json) | Calibration group sizes, ridge penalties and coefficients before converting vertical components from PX4 to map coordinates. |
| [dispatch_energy.pdf](dispatch_energy.pdf) | Complete-delivery comparison figure generated from the 428 common cases. |

## Hardware specifications

| Component | Specification |
| --- | --- |
| Custom quadrotor | Nominal unloaded mass of 2.614 kg |
| Flight controller | Pixhawk |
| Onboard computer | Intel NUC with a Core i7-1260P processor |
| Lidar | Livox Mid-360 |
| Propulsion | Four X2216 KV1100 motors with 9-inch carbon-fibre propellers and 40 A electronic speed controllers |
| Batteries | Separate 14.8 V batteries for propulsion (5,000 mAh) and avionics (2,200 mAh) |
| Parcel release | Three independently controlled servos for sequential release |

## Sample selection

- **Fixed-path control.** The waypoint polyline is 21.12 m long and the smoothed path is approximately 21.54 m long. All retiming methods use the same path. The two dynamic-programming objectives use the same constraints and state grid. Speed and acceleration limits were checked for the reconstructed trajectories before estimating energy.
- **Gazebo comparisons.** The energy comparison uses paired rounds in which both planners completed the route. The table also records completion counts for the attempted rounds.
- **Indoor flight comparison.** The reported group means use the archived cohorts for the 0 g and 310 g payloads. The mean energy and energy per horizontal metre are based on completed round trips in those cohorts. The archived unloaded cohort omits one completed flight by the integrated planner. The archive does not document the reason for that omission. For the 310 g payload, an attempt that left offboard control before the return was completed is excluded from the energy means and counted as incomplete in the return tally.
- **Power-model holdout.** The comparison uses five unloaded flights from the archived holdout cohort. They were not used to fit the power model. Recorded motion was interpolated to the voltage and current timestamps. The evaluation window spans the first to the last offboard sample above 0.30 m/s. Power MAPE and absolute relative trip-energy error use measured values as denominators, and the flight-level errors receive equal weight. The archived review omitted one additional flight from the reported holdout cohort.
- **SITL energy estimates.** Each of the 18 pairs refers to a route on the same five-storey map. The reference comes from software-in-the-loop simulation. The fitted line in the figure is a visual summary. The reported MAPE compares the supplied estimates and reference values directly.
- **Dispatch replay.** The candidate archive excludes ten trajectories that contain joins above the 0.35 m tolerance. The open two-storey, warehouse, five-storey and central-pillar conditions retained 82, 77, 73 and 76 of 110 directed edges, respectively. The integration uses the stored subpaths and omits connectors across residual gaps. The BEMT reference uses fixed vehicle coefficients, sums the horizontal and vertical terms and subtracts the vertical hover contribution. The 55 kJ comparison uses the same 428 jointly feasible tasks for all three policies.

## Power-model calibration

The regressors were fitted to 23 horizontal flights and six ascent/descent flights. For horizontal flights, the source script aligns arming times with the battery record and uses command-to-completion event windows. For ascent/descent flights, it uses the overlap of the motion and battery recordings after trimming 15 s from each end. Voltage and the magnitude of current give battery power. Motion and power are aligned by interpolation. Two-stage ridge regression first fits the vertical-motion, mass and constant terms, then fits horizontal-motion terms to the residuals. The coefficient vector in [fitted_power_provenance.json](data/fitted_power_provenance.json) uses the archived PX4 convention. When converting to the upward-positive map convention, the two pairs of ascent and descent coefficients are exchanged.

## Regenerate the plots

Run from this directory with NumPy and Matplotlib installed.

```bash
python3 code/plot_offline_prediction.py data/offline_prediction_18_routes.csv /tmp/its-sitl-prediction.pdf
python3 code/plot_paired_delivery.py --output /tmp/its-dispatch-energy.pdf
```

The archived [dispatch replay](code/run_dispatch_controls.py), [fixed-path comparison](code/run_time_control.py) and [calibration verification](code/verify_fitted_power.py) scripts record the original evaluation methods. Full reruns of those scripts require the archived trajectory library, simulation backend or preprocessed calibration inputs from the original workspace, as applicable. Individual records for the indoor planner comparison and the power-model holdout are outside this public release.
