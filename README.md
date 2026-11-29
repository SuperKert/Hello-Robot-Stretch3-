# Hello Robot Stretch 3 – Autonomous Exploration Research💫

This repository contains Kert Karbe master thesis development work related to autonomous exploration with the **Hello Robot Stretch 3** platform.

The project is divided into two main development environments:

- **TalTech AI-Lab** – main simulation, ROS 2 and autonomous exploration test framework 🎓.
- **University of Alcalá** – main research and development project for frontier-based exploration on Hello Robot Stretch 3 platform at GRAM research group 🤖.

---

## Project Structure

### 1. [MuJoCo Stretch 3 – TalTech AI-Lab](./mujoco-stretch3/)

This directory contains main development work carried out in **TalTech AI-Lab** computing environment.

Purpose of this part of the project is to develop a **modular autonomous exploration testing framework** based on:

- Hello Robot Stretch 3
- MuJoCo
- RoboCasa
- ROS 2 Humble
- SLAM Toolbox
- Nav2
- Frontier-based exploration
- Information-gain-based exploration

TalTech AI-Lab environment is used as the main simulation and benchmarking platform. It provides a controlled environment for developing, testing and comparing autonomous exploration algorithms, while using shared computational resources.

**Main contents:**

- Stretch 3 MuJoCo simulation
- RoboCasa environments
- LiDAR and RGB-D sensor simulation
- ROS 2 integration
- SLAM and navigation
- Frontier detection
- Modular exploration framework
- Algorithm benchmarking
- Ground-truth-based map evaluation

---

### 2. [Navigator-D – University of Alcalá](./navigator-main/)

This directory contains main **frontier-based exploration development project carried out at the University of Alcalá**.

Work focuses on autonomous exploration and navigation using the Stretch 3 platform and forms an important research basis for the exploration algorithms developed further in the TalTech AI-Lab simulation environment.

The project includes the ROS 2 navigation workspace and the related exploration software.

**Main contents:**

- Frontier-based exploration
- ROS 2 navigation
- Stretch 3 robot integration
- Navigation workspace
- Exploration algorithm development
- Experimental robotics work

---

## Relationship Between the Two Projects

The two directories represent complementary stages of the research:

```text
University of Alcalá
        │
        ▼
Navigator / Frontier Exploration
        │
        │  Algorithmic ideas,
        │  implementation and testing
        ▼
TalTech AI-Lab
        │
        ▼
Stretch 3 + MuJoCo + RoboCasa
        │
        ▼
ROS 2 + SLAM + Nav2
        │
        ▼
Modular Exploration Testing Framework
        │
        ▼
Algorithm Benchmarking
```

**University of Alcalá project** provides the main practical and algorithmic exploration work, while the **TalTech AI-Lab project** extends this direction into a reproducible simulation and benchmarking framework.

Longer term objective is to provide a common environment in which different autonomous exploration strategies can be implemented, tested and compared under controlled conditions.

---

## Main Research Direction

The current research focuses on **autonomous exploration and frontier-based goal selection**.

Particular attention is given to:

- classical frontier-based exploration;
- information-gain-based goal selection;
- Bayesian prediction of information gain;
- navigation cost;
- mapping efficiency;
- computational cost;
- repeatable benchmarking in simulation.

The TalTech AI-Lab framework is intended to support further development of these algorithms and the integration of additional sensing modalities, including LiDAR, RGB and depth cameras.

---

## Related Projects and Technologies

- [Hello Robot Stretch MuJoCo](https://github.com/hello-robot/stretch_mujoco)
- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [Nav2](https://docs.nav2.org/)
- [RoboCasa](https://github.com/robocasa/robocasa)

---

## Research Context

This repository is part of ongoing research and development in autonomous robotics, with a focus on simulation-based development, autonomous exploration, mapping and navigation.

**TalTech AI-Lab** environment is used to provide scalable computational resources for simulation and algorithm benchmarking, while the **University of Alcalá** work provides the practical exploration and navigation development background.

---

## Author

**Kert Karbe**

M.Sc. research project in robotics and autonomous exploration.

Tallinn University of Technology / University of Alcalá
