# Multi-Mode, Load-Aware Robot for Post-Stroke Wrist Rehabilitation

![Domain](https://img.shields.io/badge/Domain-Rehabilitation_Robotics-06B6D4?style=flat-square)
![CAD](https://img.shields.io/badge/CAD-CATIA_V5-005386?style=flat-square)
![MCU](https://img.shields.io/badge/MCU-STM32_Nucleo--F401RE-03234B?style=flat-square)
![Safety](https://img.shields.io/badge/Safety-Triple--Layer_Biomechanical_Protection-EF4444?style=flat-square)

> **Author:** Bahy Burham — *Mechatronics Engineering, Sakarya University of Applied Sciences (SUBÜ)*

---

## Overview

Stroke survivors frequently suffer from upper-limb motor impairment, spasticity, and reduced wrist range of motion (`flexion / extension`). Manual physiotherapy is labor-intensive and lacks quantitative repeatability.

This project presents the complete **3D mechanical CAD assembly (`CATIA V5`), embedded power/sensing hardware integration, and multi-mode control architecture** of a **load-aware desktop wrist rehabilitation robot** engineered to deliver **Passive**, **Active-Assisted**, and **Active-Resisted** therapy modes while continuously supervising patient interaction torque via motor current sensing.

<p align="center">
  <img src="./assets/catia_assembly_views.png" alt="CATIA V5 Exterior, Internal Exposed, and Top Component Views" width="100%" />
</p>

---

## System & Functional Architecture

<p align="center">
  <img src="./assets/system_architecture_diagram.png" alt="Wrist Rehabilitation Robot Overall System Architecture" width="100%" />
</p>

| Overall Input-Output Boundary | Functional Subsystem Decomposition |
| :---: | :---: |
| <img src="./assets/functional_io_diagram.png" alt="Input Output Representation" width="460" /> | <img src="./assets/subsystem_decomposition.png" alt="Function Structure Decomposition" width="460" /> |

---

## Mechanical & Hardware Engineering (`CATIA V5`)

### 1. Structural & Ergonomic Assembly Breakdown
- **Ergonomic Forearm Cradle (`P03`, `P04`):** Padded forearm support aligned coaxially with the anatomical wrist flexion/extension joint axis (`P06 Wrist Rotation Shaft`) and moving hand platform + hub (`P07`).
- **Synchronous Timing-Belt Drivetrain (`34T / 100T`):** Low-backlash torque amplification coupling a `24 V` `70:1` encoder-equipped `37D` gearmotor to the wrist shaft supported by dual `6001` deep-groove ball bearings (`S02`).
- **Hard Mechanical Range-of-Motion Stops (`+80°` Flexion / `-70°` Extension):** Dedicated rotating stop arm (`P17_A`) engaging rigid physical flexion (`P17_B`) and extension (`P17_C`) blocks to guarantee anatomical safety independent of software.

<p align="center">
  <img src="./assets/catia_structural_parts.png" alt="CATIA V5 Structural Parts Breakdown" width="96%" />
</p>

| Wrist Shaft, Hand Hub & Deep-Groove Bearings | Pulleys, Motor Mount & Synchronous Belt Drive |
| :---: | :---: |
| <img src="./assets/catia_shaft_and_hub.png" alt="Shaft, Hand Hub and Bearings" width="460" /> | <img src="./assets/catia_belt_drivetrain.png" alt="Timing Belt Drivetrain" width="460" /> |

---

### 2. Core Mechatronic Subsystems (BOM)

| Subsystem | Selected Hardware | Engineering Function |
| :--- | :--- | :--- |
| **Embedded Controller** | `STM32 Nucleo-F401RE` | PID/cascade motion loop, encoder decoding, ADC current monitoring, mode supervision |
| **Primary Actuator** | `24 V 37D` Gearmotor (`70:1`) + Encoder | High-torque wrist rotation with closed-loop position & angular speed feedback |
| **Power Stage** | `BTS7960` Dual H-Bridge (`43 A`) | Bidirectional high-current PWM motor drive |
| **Load Awareness** | `ACS712` Hall-Effect Current Sensor | Real-time motor current / resistive torque estimation & spasticity overload cutoff |
| **Operator HMI** | `2.8" ILI9341` Touch TFT Display | Therapy mode selection (`Passive / Assist / Resist`), ROM & speed configuration |
| **Emergency Safety** | `ZB4BS834` Industrial Mushroom E-Stop | Independent hardware motor power interruption |

<p align="center">
  <img src="./assets/bts7960_driver_render.png" alt="BTS7960 High-Current Motor Driver Render" width="380" />
</p>

---

## Repository Structure

```text
post-stroke-wrist-rehab-robot/
├── cad/
│   └── main_assembly/
│       ├── WristRehab_Main_Assembly.CATProduct      # Full CATIA V5 mechanical & electronics assembly
│       ├── WRR_00_Master_Layout.CATPart             # Master kinematic & packaging layout
│       ├── P01_Base.CATPart ... P17_C_Extension_Stop.CATPart
│       ├── S02_Bearing_6001.CATPart & S03_Timing_Belt.CATPart
│       ├── TFT_2p8_ILI9341_TOUCH_LAYOUT.CATProduct
│       └── ZB4BS834_ESTOP_HEAD_LAYOUT.CATProduct
├── assets/                                          # System diagrams & multi-view CATIA V5 renders
└── README.md
```
