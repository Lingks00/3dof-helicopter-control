<div align="center">

# 3-DOF Helicopter: Modelling, LQR Control and Real-Time Implementation

**Model, simulate and stabilise a lab-scale 3-degree-of-freedom helicopter, from first-principles physics to a real-time controller running on hardware.**

<img src="https://img.shields.io/badge/MATLAB-0076A8?style=flat" /> <img src="https://img.shields.io/badge/Simulink-E16737?style=flat" /> <img src="https://img.shields.io/badge/LabVIEW-FFDB00?style=flat" /> <img src="https://img.shields.io/badge/LQR%20%2B%20Kalman%20Filter-2563EB?style=flat" /> <img src="https://img.shields.io/badge/Control%20Systems-374151?style=flat" />

*ACS336 Rapid Control Prototyping (2022) · BEng Mechatronic and Robotic Engineering · The University of Sheffield · by **Lau Ling Kei***

<table>
<tr>
<td width="55%"><img src="figures/helicopter-rig.jpg" alt="3-DOF helicopter rig" /><br/><sub>The rig: (1) pitch beam with twin fans and counterweight arm, (2) elevation/travel axes, (3) NI myDAQ, (4) LabVIEW (photo: ACS336 lab handout, University of Sheffield)</sub></td>
<td width="45%"><img src="figures/Task_8_elevation_and_travel_graph.jpg" alt="Elevation and travel response" /><br/><sub>My closed-loop elevation and travel tracking</sub></td>
</tr>
</table>

</div>

---

## Overview

A twin-fan helicopter on a pivoting arm has three rotational axes (**elevation, pitch, travel**) and only two inputs (fan voltages). It is nonlinear, under-actuated and coupled. The aim was the full **rapid control prototyping** loop:

1. **System identification:** characterise the fans (steady-state and dynamic thrust), calibrate the load cell and pitch sensor (LabVIEW + NI myDAQ).
2. **Modelling:** a first-principles rigid-body model, linearised into a state-space model in MATLAB.
3. **Simulation:** open-loop, pitch-only and closed-loop **Simulink** models.
4. **Controller design:** discrete-time **LQR with integral action** (augmented state) for reference tracking, plus a discrete **Kalman filter** to estimate unmeasured states from noisy sensors. I hand-tuned the Q and R weights over many iterations; they are recorded in `heli.m`.
5. **Deployment:** the controller gains are loaded into a real-time **LabVIEW** controller running on the hardware, then evaluated against the simulation.

## Results

<table>
<tr>
<td><img src="figures/Task_8_Pitch_angle_and_control_signal_graph.jpg" /><br/><sub>Pitch angle and control signals</sub></td>
<td><img src="figures/Screenshot_2022-03-27_171903.png" /><br/><sub>LabVIEW block diagram: fan characterisation with load-cell calibration</sub></td>
</tr>
</table>

## Repository structure

```
matlab/heli.m                     Model parameters, linearisation, LQR (lqrd) and Kalman filter design
matlab/*.mdl                      Simulink: OpenLoopSys, PitchSys, ClosedLoopSys
matlab/*.txt                      Exported A/B/C/D matrices, gains and calibration data for LabVIEW
labview/closed-loop-helicopter/   Real-time controller, pitch compensation, calibration import, myDAQ I/O
labview/fan-module/               Fan thrust characterisation (steady state and dynamic), load-cell calibration
labview/daq-exercises/            NI-DAQmx analogue and digital I/O exercises
figures/                          Results and screenshots
```

The `[Student]` VIs and `heli.m` started from course templates; the parameter identification, tuning, controller design and modifications are mine.

## Tech

MATLAB · Simulink · Control System Toolbox (`lqrd`, `kalman`, `c2d`) · LabVIEW · NI-DAQmx · NI myDAQ

## License

© 2022 Lau Ling Kei. All rights reserved. Shared for portfolio viewing only; see [LICENSE](LICENSE).
