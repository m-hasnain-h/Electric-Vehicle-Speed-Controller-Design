# Vehicle speed control with command spike rejection

This simulation restores the separate **Simulation 2.0** vehicle model from the FYP. It retains the averaged H-bridge, brushed DC motor, reduction gear, differential, two Magic Formula tires, and 600 kg vehicle body from [the original Simulink model](ev.slx).

## Run in MATLAB

Open [vehicle_spike_control.slx](vehicle_spike_control.slx) in R2026b with Simulink, Simscape, Simscape Electrical, and Simscape Driveline. Run the model and open **Command and vehicle speed (km per h)** to see the raw command, filtered target, and simulated road speed. The **Spike protection** constant defaults to 1.

To repeat both runs, from the repository root in MATLAB:

```matlab
addpath("tools")
results = run_vehicle_spike_test;
```

The benchmark saves `protected.csv` and `unprotected.csv` under `work/vehicle/`. The [build script](../../tools/build_vehicle_spike_model.m) can rebuild the model from the archive and the [driver source](../../tools/vehicle_driver_source.txt).

## What changed

| Original issue | Change |
| --- | --- |
| The original and alternate files both fail to update in R2026b because they reference removed Specialized Power Systems blocks. The auxiliary battery circuit used a current mirror, while the H-bridge used its own internal supply. | Removed the legacy battery-monitor circuit and kept the original averaged 50 V bridge. This version does not model state of charge or battery sag. |
| The alternate driver expected m/s, while the speed sensor exported km/h. | Replaced the library driver with a 50 Hz PI controller. The driver converts the speed error from km/h to m/s internally, limits throttle to 0–1, limits integral buildup, and uses the existing voltage-triggered H-bridge brake. |
| Positive throttle drove the vehicle backward in the first migrated trial. The direct feedback path also produced an algebraic loop. | Corrected the simple gear rotation direction and inserted a one-sample delay in the measured-speed feedback. |
| The input needed a repeatable spike test. | Embedded a 54-second command with ten seeded pairs of pulse times and signed heights. Each pulse lasts 100 ms. An 11-sample causal median rejects short glitches, and an asymmetric slew limit lets sustained commands through gradually. Both runs use the same PI driver, drivetrain, speed bounds, and inputs. |

## R2026b results

![Raw and filtered commands and measured Simscape road speed](../../docs/figures/vehicle-spike-rejection.png)

| Metric | Protection off | Protection on |
| --- | ---: | ---: |
| Peak command error during injected spikes | 19.40 km/h | 0.20 km/h |
| Command RMSE over the cycle | 1.812 km/h | 0.076 km/h |
| Vehicle speed RMSE over the cycle | 3.300 km/h | 3.153 km/h |
| Vehicle speed at the final 10 km/h target | 14.78 km/h | 14.40 km/h |

The filter addresses spikes in the **requested speed**. The model tracks the rises in the drive cycle but decelerates slowly from 19 to 10 km/h with the existing electrical brake. These are simulation results for the archived vehicle plant and the stated test cycle.
