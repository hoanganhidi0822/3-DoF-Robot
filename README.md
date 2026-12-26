<div align="center">

# 3-DoF Vision-Guided Robot Arm

### Closed-form kinematics, STM32H7 motion control and pick-and-place with a camera

**Phan Van Hoang Anh**<br><sub>Ho Chi Minh City University of Technology and Education (HCMUTE)</sub>

<p>
<img src="https://img.shields.io/badge/STM32-STM32H723-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white" alt="STM32: STM32H723">
<img src="https://img.shields.io/badge/Python-3-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python: 3">
<img src="https://img.shields.io/badge/OpenCV-vision-5C3EE8?style=flat-square&logo=opencv&logoColor=white" alt="OpenCV: vision">
<img src="https://img.shields.io/badge/MATLAB-Simulink-0076A8?style=flat-square" alt="MATLAB: Simulink">
</p>

</div>

---

## TL;DR

A complete three-joint manipulator: mechanical model, kinematics, firmware, computer vision and operator interface. A camera finds bolts on the work surface, the host computes joint angles in closed form, and the microcontroller drives the joints and an electromagnetic gripper.

## System overview

```mermaid
flowchart LR
  CAM[Camera] --> DET[OpenCV<br/>bolt detection]
  DET --> MAP[Pixel to<br/>workspace]
  MAP --> IK[Inverse<br/>kinematics]
  GUI[PyQt5 GUI] --> IK
  IK -- UART DMA --> MCU[STM32H723]
  MCU --> MOT[3 joint motors]
  MCU --> MAG[Electromagnet]
  ENC[AS5600 encoders] -- I2C --> MCU
```

## Kinematics

The arm has a rotating base and two parallel links. With base offset $l_4$ and vertical offsets $l_1, l_5$, the end-effector position is

```math
\begin{aligned}
r &= l_4 + l_2\cos q_2 + l_3\cos(q_2+q_3)\\
x &= r\cos q_1, \qquad y = r\sin q_1\\
z &= l_1 - l_5 + l_2\sin q_2 + l_3\sin(q_2+q_3)
\end{aligned}
```

`Code/GUI/Kinematic.py` solves the inverse problem in closed form and exposes **all four solution branches**: two base directions, each with elbow up or down.

| Link | $l_1$ | $l_2$ | $l_3$ | $l_4$ | $l_5$ |
|---|---|---|---|---|---|
| Length in the controller (mm) | 75 | 210 | 220 | 22 | 20 |

<sub>The MATLAB scripts carry slightly different nominal values. The controller values above are the ones used by the GUI.</sub>

## Features

- **Firmware.** Timer-driven step generation, three AS5600 magnetic encoders on separate I²C buses, limit switches and automatic homing.
- **Vision.** Threshold and contour detection with a calibrated pixel-to-centimeter mapping.
- **Interface.** Manual mode with joint and Cartesian control, automatic mode with live camera, and signal plots.
- **Simulation.** Simscape Multibody model exported from CAD.

## Quick start

```bash
git clone https://github.com/hoanganhidi0822/3-DoF-Robot.git
cd 3-DoF-Robot/Code/GUI
pip install PyQt5 pyqtgraph opencv-python numpy pyserial
python main.py
```

Set the serial port in `SerialCom.py`. Build and flash `Code/STM32` with STM32CubeIDE.

## Repository structure

| Path | Purpose |
|---|---|
| `Code/STM32/` | Main firmware, STM32H723 |
| `Code/GUI/` | Interface, kinematics, vision and serial link |
| `Code/PWM_TEST/`, `Code/TestUART/`, `Code/test_sensor/` | Bring-up tests |
| `Matlab/` | Kinematic derivation and Simscape model |

---

<div align="center"><sub>Maintained by <a href="https://github.com/hoanganhidi0822">Phan Van Hoang Anh</a> · Questions and bug reports are welcome in Issues.</sub></div>
