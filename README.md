# BLDC motor speed control in Simulink

This repository documents **the MATLAB and Simulink motor-control workstream** of my GIK Institute final year design project **Design of an Electric Vehicle Motor Controller with an Integrated Optical Sensor Network** which also won first-prize. The full team project built and demonstrated a physical electronic speed controller (ESC) for a 500 W, three-phase BLDC motor, integrated it with an optical sensor network, and tested the prototype on the bench. The team collaborated with the National Institute of Electronics (NIE) on motor sourcing, PCB fabrication, and testing.

### My contributions

- Built MATLAB/Simulink models for BLDC motor speed control using PID, fuzzy logic, and field-oriented control (FOC).
- Compared PID and fuzzy control under nominal and surge conditions, evaluating settling time, steady-state speed, and disturbance response.
- Developed a vehicle-level Simscape model linking the driver, motor, inverter, drivetrain, and vehicle body.
- Collected simulated and bench PWM data and compared decision-tree and random-forest classifiers for inverter gate signals.

## The full prototype

| Subsystem | What the team built |
| --- | --- |
| Motor speed controller | A throttle input, microcontroller, PWM gate-driver board, and three-phase MOSFET inverter. The team developed a 100 W controller before scaling the design to the 500 W BLDC motor. |
| Optical sensing over I²C | Two VL53L0X time-of-flight distance sensors and an MLX90614 infrared temperature sensor shared an Arduino I²C interface. The team bench-tested proximity-aware thermal shutdown with a relay. |
| CAN sensing and speed measurement | An MCP2515-based CAN link carried signals from a flame sensor and light-dependent resistor for spark and flame detection experiments. An FC-33 optical sensor measured shaft RPM. |
| Simulation and PWM experiments | Hasnain developed the PID, fuzzy logic, and field-oriented control Simulink models, compared PID and fuzzy responses, and evaluated machine-learning classifiers for PWM signals using simulated and bench data. |

| Exhibition demo | Controller and motor assembly |
| --- | --- |
| <img src="docs/photos/exhibition-demo.jpg" width="340" alt="Hasnain at the exhibition with the project poster and electronic speed controller prototype"> | <img src="docs/photos/controller-prototype.jpg" width="300" alt="BLDC motor beside the prototype with labeled throttle, microcontroller, PWM driver, inverter, cooling fan, and sensor networks"> |

### Bench results

In the team's voltage sweep, the motor first turned at **24 V (500 RPM)** and reached **1,691 RPM at 36 V**. The plot and CSV come from the chart data embedded in the team's fourth project presentation. The switching waveforms also come from that presentation.

![Bench measurements of applied voltage and motor RPM](docs/figures/hardware-voltage-rpm.png)

[Bench measurements (CSV)](docs/data/hardware-voltage-rpm.csv) · [Measured switching waveforms](docs/figures/hardware-switching-waveforms.png)

### First prize

The team won first prize for the full motor-controller and optical sensor-network project.

<img src="docs/photos/first-prize-award.jpg" width="850" alt="The project team receiving the first-prize award on stage at GIK Institute">

## MATLAB and Simulink models

The files below cover the simulation workstream. The hardware photos and bench data document how that work fit into the assembled team prototype.

![BLDC Simulink model](docs/figures/bldc-model.png)

| Model | What to look for |
| --- | --- |
| [BLDC speed control for R2026b](models/bldc/BLDC_simscape.slx) | Runnable closed-loop PID drive with Hall commutation, inverter switching, and rotor-speed logging |
| [Original BLDC project snapshot](models/bldc/BLDC.slx) | Original PID drive and the experimental fuzzy-logic blocks kept with the project |
| [Early PI baseline](models/bldc/BLDC_PI_Baseline.slx) | Earlier BLDC simulation with proportional and integral control |
| [Field-oriented control](models/foc/BLDC_FOC.slx) | Clarke and Park transforms, current and speed loops, and a PMSM drive model |
| [Vehicle speed control and spike rejection](models/vehicle/README.md) | Repaired R2026b vehicle model with sampled PI control and a repeatable driving-command spike test |
| [Original vehicle model](models/vehicle/ev.slx) | Archived Simulation 2.0 drivetrain and driver model |

## Run the migrated PID model

This example uses MATLAB R2026b, Simulink, Simscape, Simscape Electrical, and Fuzzy Logic Toolbox. Open the repository folder as the MATLAB current folder, then run:

```matlab
addpath("tools");
speed = run_bldc;
plot(speed.time_s, speed.rotor_speed_rad_per_s);
xlabel("Time (s)");
ylabel("Rotor speed (rad/s)");
```

The script saves the speed trace to `work/pid-rotor-speed.csv`. The R2026b run completed all 10 seconds and logged 20,001 finite samples. With the saved 100 rad/s reference, rotor speed peaked at 52.4 rad/s and averaged 32.7 rad/s over the final second. The migrated PID loop runs, but it falls short of the saved speed reference.

![Rotor speed from the 10-second R2026b run](docs/figures/pid-r2026b-speed.png)

The migration set both FIS references to local filenames, disabled the experimental voltage source whose electrical terminals were disconnected, and added one major time step of memory at each inverter gate to break a Simscape algebraic loop. The conversion report flagged partial mappings for the voltage sources, MOSFET parameters, and solver configuration.

## Archived PID and fuzzy comparison

At a 25 rad/s speed reference, the project report describes the nominal PID response settling in under 0.1 s. The fuzzy response took roughly 1.5 s or longer to settle and leveled out slightly below the reference. In the tested surge scenario, rotor speed varied less with the fuzzy controller.

| [Nominal PID response](docs/figures/pid-nominal-speed.png) | [PID response during surge](docs/figures/pid-surge-speed.png) | [Fuzzy response during surge](docs/figures/fuzzy-surge-speed.png) |
| --- | --- | --- |
| ![Nominal PID speed response](docs/figures/pid-nominal-speed.png) | ![PID speed response during surge](docs/figures/pid-surge-speed.png) | ![Fuzzy speed response during surge](docs/figures/fuzzy-surge-speed.png) |

## Vehicle simulation

The repaired [Simulation 2.0 model](models/vehicle/README.md) retains the original Simscape drivetrain and adds a 50 Hz longitudinal PI driver with speed-command filtering. Both runs use the same 54-second drive cycle and ten injected spikes in the requested speed.

| Measured result | Protection off | Protection on |
| --- | ---: | ---: |
| Peak command error during spikes | 19.40 km/h | **0.20 km/h** |
| Vehicle speed RMSE | 3.300 km/h | **3.153 km/h** |

![Speed-command spikes and simulated vehicle response with protection on and off](docs/figures/vehicle-spike-rejection.png)

The filter removed most of the short command error. The simulated vehicle's tracking improved modestly, and it still slowed too gradually on the final segment.

![Simulink diagram showing the speed command, PI driver, H-bridge, drivetrain, and vehicle-speed feedback](docs/figures/vehicle-simulink-diagram.png)

## MATLAB requirements

The motor-control models were saved in R2022a and the vehicle model in R2020a. The original motor-control models use Simulink and Specialized Power Systems blocks. The BLDC model also uses Fuzzy Logic Toolbox, and the FOC model references Motor Control Blockset. The original BLDC file contains Windows paths for its two FIS files, which are included alongside it.

[MathWorks removed Specialized Power Systems in R2026a](https://www.mathworks.com/help/simscape-electrical/ug/upgrade-sps-models-to-use-simscape-blocks.html). The original files are included for reference and legacy-release testing. The plots above are from the project archive. The saved BLDC snapshot routes PID into the inverter. Its fuzzy logic blocks and disturbance sources do not form the closed-loop experiment shown in the archived fuzzy plot, so the R2026b run reproduces only the active PID circuit. The FOC model and the original vehicle file are archived examples.

## Credits

Muhammad Hasnain Haider, Muhammad Ali, and Muhammad Emad Raza. Supervised by Dr. Usman Habib (Associate Professor, GIKI) and co-supervised by Engr. Abdul Hadi (National Institute of Electronics).
