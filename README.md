# BLDC motor speed control in Simulink

A final-year engineering project at Ghulam Ishaq Khan Institute of Engineering Sciences and Technology. The project explored motor speed control for electric vehicles through switching logic, inverter and motor simulation, and a comparison of PID and fuzzy logic speed control.

![BLDC Simulink model](docs/figures/bldc-model.png)

| Model | What to look for |
| --- | --- |
| [BLDC speed control for R2026b](models/bldc/BLDC_simscape.slx) | Runnable closed-loop PID drive with Hall commutation, inverter switching, and rotor-speed logging |
| [Original BLDC project snapshot](models/bldc/BLDC.slx) | Original PID drive and the experimental fuzzy-logic blocks kept with the project |
| [Early PI baseline](models/bldc/BLDC_PI_Baseline.slx) | Earlier BLDC simulation with proportional and integral control |
| [Field-oriented control](models/foc/BLDC_FOC.slx) | Clarke and Park transforms, current and speed loops, and a PMSM drive model |
| [Vehicle-level model](models/vehicle/ev.slx) | Battery, brushed DC motor, H-bridge, driver, and drivetrain |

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

## MATLAB requirements

The motor-control models were saved in R2022a and the vehicle model in R2020a. The original motor-control models use Simulink and Specialized Power Systems blocks. The BLDC model also uses Fuzzy Logic Toolbox, and the FOC model references Motor Control Blockset. The original BLDC file contains Windows paths for its two FIS files, which are included alongside it.

[MathWorks removed Specialized Power Systems in R2026a](https://www.mathworks.com/help/simscape-electrical/ug/upgrade-sps-models-to-use-simscape-blocks.html). The original files are included for reference and legacy-release testing. The plots above are from the project archive. The saved BLDC snapshot routes PID into the inverter. Its fuzzy logic blocks and disturbance sources do not form the closed-loop experiment shown in the archived fuzzy plot, so the R2026b run reproduces only the active PID circuit. The FOC and vehicle models are archived examples.

## Credits

Muhammad Hasnain Haider, Muhammad Ali, and Muhammad Emad Raza. Supervised by Dr. Usman Habib and co-supervised by Engr. Abdul Hadi of the National Institute of Electronics.
