# Inpipe · Python control for a pipe-inspection robot

At the ARMS Lab at Nazarbayev University, I wrote the motor-control API and path-following routines for an autonomous inspection robot. The arm needs several Dynamixel actuators to trace one path together. Reading each encoder separately introduces a gap between the first and last measurements, which makes it harder to tell whether the arm is tracking the target.

I grouped motor reads and writes, computed the moving target for each actuator and streamed telemetry over UDP. That let me compare the commanded path with the arm's motion while the control loop was running.

## Follow one control cycle

| Step | Code | What happens |
| --- | --- | --- |
| Generate a target | [test934.py](Routines/test934.py) | A changing radius and angle define a spiral. The routine computes position and velocity targets for the two active axes. The other two motor channels are placeholders in this routine. |
| Read and command the motors | [MotorGroup.py](Mechas/MotorGroup.py) · [DCMotor.py](Mechas/DCMotor.py) | Group reads and writes use the Dynamixel SDK. The single-motor layer handles registers, operating modes and EEPROM settings. |
| Correct tracking error | [PIDController.py](Logic/PIDController.py) | The routine combines position feedback with a velocity feedforward term. |
| Inspect a run | [Telemetry.py](Logic/Telemetry.py) · [viewer_xy.py](GUI/viewer_xy.py) | A UDP sender streams samples. A receiver can log them to CSV, and a separate process plots the trajectory. |

The [trajectory manager](Logic/Trajectory.py) also supports following a sequence of positions on one motor or a motor group.

## Using the launcher

From the repository root, inspect the command-line options first.

```bash
python exec.py --help
python exec.py Routines/test934.py --help-all
```

The control code uses the Dynamixel SDK, and the live viewer uses Matplotlib. The combined help command imports the selected routine, which initializes hardware interfaces at module load. Check the serial port, actuator models, IDs, limits and calibration against your hardware before running a routine. The following example starts the viewer and a **hardware control routine**. It can move the arm.

```bash
python exec.py Routines/test934.py --host 127.0.0.1 --viz-port 9999 --r0 1000000
```

`--host` and `--viz-port` configure [the launcher](exec.py). It forwards `--r0` to the routine to set the maximum radius in encoder ticks.

## Lab notes

- The original timing notes recorded a drop from roughly 10 ms to under 0.1 ms per iteration with bulk I/O. The notes do not specify the timing boundary or test setup, so these figures are specific to that experiment.
- An early four-motor design used adjacent pairs to move the end effector through each quadrant with a shrinking radius. The original notes marked that variant as untested.
- An open task is to support variable CSV logging intervals for alignment with OptiTrack timestamps.

The wider inspection project also included a YOLOv8 detector for welds, porosity and corrosion. This repository documents the control and telemetry side of my work.

*Robotics Research Intern · ARMS Lab · August 2025 – May 2026*
