# Design and Control of a Multi-Mode, Load-Aware Robot for Post-Stroke Wrist Rehabilitation

![Domain](https://img.shields.io/badge/Domain-Rehabilitation_Robotics-06B6D4?style=flat-square)
![CAD](https://img.shields.io/badge/CAD-CATIA_V5_(Zero_Clash_%7C_39_Constraints)-005386?style=flat-square)
![FEA](https://img.shields.io/badge/FEA-SIMULIA_Abaqus_(34--Instance_Coupled_%7C_SF_≥_6.29)-1E3A8A?style=flat-square)
![MCU](https://img.shields.io/badge/MCU-STM32_Nucleo--F411RE-03234B?style=flat-square)
![Control](https://img.shields.io/badge/Control-Load--Aware_Dual--Cascade_(95.1%25_Disturbance_Reduction)-10B981?style=flat-square)

> **Author:** Bahy Burham — *Department of Mechatronics Engineering, Sakarya University of Applied Sciences (SUBÜ)*

---

## Executive Summary

Post-stroke upper-limb rehabilitation requires safe, repeatable, and load-adaptive actuation across wrist flexion and extension. This capstone engineering project delivers the complete **3D mechanical design (`CATIA V5`), 2D manufacturing drawings, 34-instance coupled Finite Element Analysis (`SIMULIA Abaqus`), embedded circuit architecture (`STM32 Nucleo-F411RE`), and Load-Aware Dual-Cascade control validation (`MATLAB & Simulink`)** for a desktop 1-DOF wrist rehabilitation robot operating across **Passive**, **Active-Assisted**, and **Active-Resisted** therapy protocols.

| Full Anatomical Exoskeleton Render (`CATIA V5`) | Full-ROM Kinematics Sweep (`-70°` Extension $\leftrightarrow$ `+80°` Flexion) |
| :---: | :---: |
| <img src="./assets/render_03_with_arm_iso.png" alt="Wrist Rehabilitation Robot with Anatomical Forearm and Hand" width="460" /> | <img src="./assets/WristRehab_Kinematics_Sim.gif" alt="Wrist Rehabilitation Robot Kinematics Simulation GIF" width="460" /> |

---

## 1. Mechanical Design, Concept Trade-Off & 2D Drafting (`CATIA V5`)

- **Kinematics & Drivetrain (`N = 205.88:1`):** Pololu `37D` `24V` `70:1` encoder gearmotor (`64 CPR`) coupled to an `HTD 3M` synchronous timing-belt stage (`34T` pinion $\rightarrow$ `100T` driven pulley, $i_b = 2.9412$, center distance $C = 92.20\text{ mm}$), delivering high torque density with smooth belt compliance.
- **Verified Mass & Inertia Budget:** Total moving wrist assembly mass **`0.6801 kg`** ($J_{\text{mech}} \approx 0.00126\text{ kg}\cdot\text{m}^2$) across `Steel` (`P06`, `P15`, `P16`), `Al 6061-T6` (`P01`, `P05`, `P07–P11`, `P17`), `ABS` (`P02`, `P03`, `P27` belt guard), `Medical EVA Foam` (`P04`, `P19`), and `Nylon` straps (`P18_A/B`); total frame mass **`3.30 kg`** (`~3.74 kg` fully populated).
- **Zero-Clash Verification:** `31` exact surface contacts (`0.00 mm`) and **`0` mechanical interferences** across `-70°`, `0°`, and `+80°`, protected by physical hard stops (`P17_A` rotating stop arm + `P17_B/C` flexion/extension blocks).

| Conceptual Drivetrain Trade-Off (`DS1` vs `DS2` vs `DS3`) | Exterior, Internal Electronics & Top Packaging Views |
| :---: | :---: |
| <img src="./assets/Fig_3_3b_Design_Alternatives.png" alt="Design Alternatives Comparison" width="460" /> | <img src="./assets/Fig_3_5_Assembly_Views_Clean.png" alt="Exterior Internal and Top Assembly Views" width="460" /> |

### Manufacturing Technical Drawings (`.CATDrawing` & `.PDF`)
Six complete 2D manufacturing drawings with orthographic views, tolerances, and section callouts are included in [`cad/drawings_2d/`](./cad/drawings_2d/):

| Main Assembly Drawing (`Drawing_01`) | Driven Timing Pulley (`Drawing_06`) |
| :---: | :---: |
| <img src="./cad/drawings_2d/Drawing_01_Main_Assembly.png" width="450" /> | <img src="./cad/drawings_2d/Drawing_06_P08_LargePulley.png" width="450" /> |

---

## 2. Embedded Hardware & Electrical Architecture (`STM32 Nucleo-F411RE`)

| System Functional Architecture | Electrical Circuit & Pinout Schematic |
| :---: | :---: |
| <img src="./assets/Fig_3_4_System_Architecture.png" alt="System Architecture" width="460" /> | <img src="./assets/Fig_3_5_Circuit_Schematic.png" alt="Full Electrical Circuit Schematic" width="460" /> |

- **Controller:** `STM32 Nucleo-F411RE` (`ARM Cortex-M4F`) sampling quadrature encoder feedback, `ACS712-05B` (`±5A`, `185 mV/A` with RC anti-aliasing + Op-Amp level conditioning to `3.3V` ADC), and SPI `2.8" ILI9341` resistive touch HMI.
- **Power & Triple-Layer Safety:** `24V DC` supply routed through rear fused switch module (`P23`) and independent `ZB4BS834` mushroom E-Stop (`P21` collar) directly interrupting `BTS7960` (`43A`) H-Bridge motor power, backed by firmware current/angle bounds and `Al 6061-T6` hard stops (`+80° / -70°`).

---

## 3. Coupled Full-Assembly & Component Structural FEA (`SIMULIA Abaqus`)

Both a **34-instance coupled full-assembly model** (anchored at the four `P26` neoprene feet) and high-density **10-node quadratic tetrahedral (`C3D10`) component simulations** were automated via Python scripting in **SIMULIA Abaqus**:

| Component / Simulation Job | Material | Mesh (`C3D10`) | Applied Load | Peak Von Mises | Max Deflection | Safety Factor (`SF`) |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: |
| **`Job_FullAssembly` (34 Coupled Parts)** | Multi-Material | Coupled Assembly | Worst-case operating torque | **`11.35 MPa`** | `0.1502 mm` | **Verified Safe** |
| **`P06` Wrist Rotation Shaft** | Steel ($E=210\text{ GPa}$) | `16,189` elems (`25,122` nodes) | $T = 5.0\text{ N}\cdot\text{m} + F = 50\text{ N}$ | **`28.03 MPa`** | `0.0012 mm` | **`8.92 – 12.49`** |
| **`P17_A` Rotating Safety Stop Arm** | Al 6061-T6 ($S_y=276\text{ MPa}$) | `9,947` elems (`15,575` nodes) | $F = 200\text{ N}$ hard stop impact | **`43.85 MPa`** | `0.0230 mm` | **`6.29`** |
| **`P17_B` Flexion Stop Block** | Al 6061-T6 ($S_y=276\text{ MPa}$) | `7,467` elems (`11,278` nodes) | $F = 200\text{ N}$ hard stop impact | **`8.82 MPa`** | `0.0010 mm` | **`31.30`** |
| **`P07` Moving Hand Platform + Hub** | Al 6061-T6 ($S_y=276\text{ MPa}$) | `26,247` elems (`41,268` nodes) | $F = 50\text{ N}$ patient load | **`3.44 MPa`** | `0.0278 mm` | **`80.16`** |
| **`P05` Structural Side Plate** | Al 6061-T6 ($S_y=276\text{ MPa}$) | `28,706` elems (`44,075` nodes) | $F = 100\text{ N}$ bearing reaction | **`0.32 MPa`** | `0.0002 mm` | **`852.65`** |

| 34-Instance Coupled Full-Assembly Von Mises (`11.35 MPa`) | Critical Load-Bearing Component FEA Contours |
| :---: | :---: |
| <img src="./fea_abaqus/plots/01_App_FullAssembly_VonMises.png" width="460" /> | <img src="./fea_abaqus/plots/Fig_4_3c_Secondary_FEA_Clean.png" width="460" /> |

---

## 4. Load-Aware Dual-Cascade Control Benchmark (`MATLAB & Simulink`)

Because the `205.88:1` drivetrain is non-backdrivable, a **Matched Q-Filter Load Torque Estimator** ($\hat{\tau}_L$) estimates patient resistive/assistive wrist torque from motor current and angular acceleration without an expensive external rotary torque transducer, feeding a **Load-Aware Dual-Cascade PI-PI Controller** (`500 Hz` discrete loop):

| Controller Architecture | Load Case (`L2 = 2.2 N·m` Spasticity Step) | Overshoot (`%`) | Settling Time (`s`) | Max Disturbance Drop (`deg`) | Torque Est. RMSE (`N·m`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Baseline Single-Loop PID** | `2.2 N·m` | `9.92%` | `2.80 s` | `6.40°` | `0.1884` |
| **Dual-Cascade PI-PI** | `2.2 N·m` | `1.65%` | `0.98 s` | `0.75°` | `0.0865` |
| **Load-Aware Cascade (Proposed)** | **`2.2 N·m`** | **`1.37%`** | **`1.11 s`** | **`0.31°` (-95.1% drop)** | **`0.0136`** |

| Step Response & Controller Comparison | Load Disturbance Rejection (`L0 / L1 / L2`) |
| :---: | :---: |
| <img src="./matlab_simulink/plots/Fig_4_4_StepResponse_Controllers.png" width="450" /> | <img src="./matlab_simulink/plots/Fig_4_5_LoadDisturbance_L0_L1_L2.png" width="450" /> |

| Q-Filter Load Torque Estimator & RMSE | Multi-Mode Rehabilitation (`Passive / Assist / Resist`) |
| :---: | :---: |
| <img src="./matlab_simulink/plots/Fig_4_6_LoadEstimator_and_RMSE.png" width="450" /> | <img src="./matlab_simulink/plots/Fig_4_7_RehabModes.png" width="450" /> |

---

## Repository Structure

```text
post-stroke-wrist-rehab-robot/
├── cad/
│   ├── parts/                    # 30+ CATIA V5 mechanical & anatomical part models (P01..P28)
│   ├── step/                     # Universal STEP (.stp) geometry + assembly_transforms.csv
│   ├── drawings_2d/              # 6 manufacturing drawings (.CATDrawing, .pdf & .png)
│   └── design_alternatives/      # DS1 Direct-Drive, DS2 Geared & DS3 Belt concept models
├── fea_abaqus/
│   ├── WristRehab_FullAssembly_Complete.cae
│   ├── scripts/                  # Python Abaqus CAE automation & ODB post-processing scripts
│   └── plots/                    # Full-assembly & component Von Mises / displacement contours
├── matlab_simulink/
│   ├── WristRehab_LoadAware.slx & WristRehab_PID.slx
│   ├── run_simulation.m, create_models.m, parameters.m, plot_rehab_modes.m
│   ├── wrist_rehab_standalone_rk4_sim.m
│   ├── Table_4_2_Control_Metrics.csv
│   └── plots/                    # Simulink architectures & Chapter 4 comparative response plots
├── assets/                       # High-res CAD renders, animated kinematics GIF & circuit schematic
└── README.md
```
