# Prosthetic Joints Power Analysis

Powered prosthetic knees and ankles have seen widespread research and commercial adoption, while powered hips have received virtually none, largely due to heavy mechanical power and battery demands. This repository presents a MuJoCo simulation study of a bilateral, 3-joint human leg model (`two_legs.xml`) to investigate *when* hip power actually spikes during normal walking, how actuator stiffness affects efficiency under load and what that implies for designing battery-efficient powered hip prosthetics.

To do this, I built four incremental C++ controllers (`controller_1.cpp` through `controller_4.cpp`), starting from an unloaded baseline and progressively adding more realistic ground reaction loads to isolate what makes hips need heavy mechanical power.

## Walking Demo

[https://github.com/user-attachments/assets/video-id](https://github.com/user-attachments/assets/c64b2af7-d5ea-45b3-aa12-db6406f09717)

## Overview

Using a 3-DOF sagittal-plane bipedal model (hip, knee, and ankle per leg) driven through eight phases of normal gait in C++, I progressively add realistic ground reaction forces across four controller iterations and evaluate each under two actuator impedance configurations:

- **Low-Gain:** Softer stiffness (`kp = 400 / 300 / 150`), lighter damping (`kv = 10 / 10 / 5`), and a `±150 N·m` torque limit.
- **High-Gain:** Stiffer tracking (`kp = 1500 / 1500 / 1000`), higher damping (`kv = 50 / 50 / 30`), and a `±500 N·m` torque limit.

All simulations run for 90 complete strides, and I logged both **total** (`|τ·ω|`) and **positive** (`max(0, τ·ω)`) time-averaged mechanical power at every joint.

Please look at the report I put together `Power_Consumption_Analysis_Report.pdf` for the results and a discussion of some questions that arose in my mind after this project.

## Repository Structure
In the results/ directory, all *_pre.txt are the results when the simulation was run on Low Gain parameters and all *.txt are the results when the simulation was run on High Gain parameters.

```text
prosthetic-joints-power-analysis/
├── two_legs.xml                          # MuJoCo MJCF bilateral 3-DOF leg model
├── controller_1.cpp                  # Controller 1: Unloaded discrete-step baseline
├── controller_2.cpp                  # Controller 2: Linear interpolation + vertical GRF
├── controller_3.cpp                  # Controller 3: Constant forward GRF + ankle push-off
├── controller_4.cpp                  # Controller 4: Braking-to-propulsion horizontal GRF
├── results/                              # Raw power logs (Low-Gain *_pre.txt & High-Gain *.txt)
│   ├── run1_pre.txt / run1.txt
│   ├── run2_pre.txt / run2.txt
│   ├── run3_pre.txt / run3.txt
│   └── run4_pre.txt / run4.txt
├── power_comparison.pdf                  # Comparison plot (vector PDF)
├── Power_Consumption_Analysis_Report.pdf # Full methodology, results, and discussion
└── LICENSE
```
## Key Result
<img width="3266" height="1334" alt="power_comparison" src="https://github.com/user-attachments/assets/d889b541-0938-4d25-8a26-0d0f88c2cf0a" />

## Getting Started

### Prerequisites
- C++ compiler (`g++` or `clang++`)
- [MuJoCo](https://mujoco.org/)

### Build & Run
Update the include and library paths below to match your local MuJoCo installation:

```bash
g++ hip_controller_4.cpp -o hip_controller_4 \
    -I/path/to/mujoco/include \
    -L/path/to/mujoco/lib \
    -lmujoco

./hip_controller_4
```

To switch between the **Low-Gain** and **High-Gain** actuator configurations, toggle the commented `<actuator>` block inside `two_legs.xml`.

## License

This project is licensed under the terms in the [LICENSE](LICENSE) file.



