# legged-wb-mpc

`legged-wb-mpc` is a whole-body dynamics MPC repository for quadruped locomotion, built on top of [aligator](https://github.com/Simple-Robotics/aligator), a DDP solver that can efficiently handle hard constraints.

The project implements four MPC formulations and provides a C++ real-time control pipeline to support Sim2Real deployment.

## Overview

At a high level, the control stack follows a state estimation -> planning -> MPC solve -> low-level tracking pipeline. The following diagram shows how these modules are connected during runtime.

**Control Pipeline**

<p align="center">
  <img src="doc/control_pipeline.png" alt="Control Pipeline" width="400"/>
</p>

The MPC layer supports multiple dynamics formulations with different trade-offs in model fidelity, constraints, and computational cost. The next diagram summarizes the formulations used in this repository.

**Dynamics Formulations**

![Dynamics Formulations](doc/dynamics_formulations.png)

### Implemented MPC Formulations

- `FWD`: Forward Whole-Body Dynamics MPC
- `CFWD`: Constrained Forward Whole-Body Dynamics MPC
- `ID`: Inverse Dynamics MPC
- `CID`: Condensed Inverse Dynamics MPC

## Installation

This project mainly uses [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco) for simulation and a seamless Sim2Real workflow. Therefore, both the MuJoCo binary release and `unitree_sdk2` are required before building and running the project.

### 1. Create the virtual environment

```bash
conda env create -f environment.yml
conda activate wbmpc
```

### 2. Install MuJoCo

Download the MuJoCo binary release, extract it into `simulate/mujoco`, and remove the archive. The following commands use version `3.3.6` as an example:

```bash
wget https://github.com/google-deepmind/mujoco/releases/download/3.3.6/mujoco-3.3.6-linux-x86_64.tar.gz
tar -xzf mujoco-3.3.6-linux-x86_64.tar.gz -C simulate
mv simulate/mujoco-3.3.6 simulate/mujoco
rm mujoco-3.3.6-linux-x86_64.tar.gz
```

### 3. Install `unitree_sdk2`

```bash
sudo apt update
sudo apt install libeigen3-dev libyaml-cpp-dev

git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
make -j$(nproc)
sudo make install
```

### 4. Build this project

Build the C++ executable:

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
```

Build unitree_mujoco:

```bash
cmake -S simulate -B simulate/build
cmake --build simulate/build -j$(nproc)
```

## Run

### C++ Real-Time Simulation

The simulation uses the [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco) bridge and follows the same communication style used for hardware integration, enabling a seamless transition from simulation to real robots.

Start MuJoCo simulator first (from repository root):

```bash
./simulate/build/unitree_mujoco
```

In another terminal, run the C++ MPC controller and command the robot with keyboard input:

```bash
./build/wbmpc
```

https://github.com/user-attachments/assets/ba40dcc7-3435-4943-a9f8-54830b8c10b1

## Acknowledgements

We sincerely thank the open-source robotics community for making this project possible.

- **aligator** (<https://github.com/Simple-Robotics/aligator>): this repository is built on top of aligator, and its ProxDDP-based OCP framework is the foundation of our MPC implementation.
- **simple-mpc** (<https://github.com/Simple-Robotics/simple-mpc>): our design and engineering choices were strongly inspired by this project, especially in practical MPC system organization.
- **unitree_mujoco** (<https://github.com/unitreerobotics/unitree_mujoco>): this project provides the simulation bridge that supports our asynchronous workflow and smooth Sim2Real transition.