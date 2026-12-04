# 🚀 FlyAttitude

### An Onboard Attitude and Orbit Navigation SoC for CubeSat

\<p align="center">   \<strong>A RISC-V based navigation architecture with a custom Posit FMA–CORDIC hardware accelerator\</strong> \</p>

\<p align="center">   \<img src="[https://img.shields.io/badge/Platform-FPGA-blue?style=for-the-badge&logo=xilinx](https://img.shields.io/badge/Platform-FPGA-blue?style=for-the-badge\&logo=xilinx)" alt="FPGA">   \<img src="[https://img.shields.io/badge/Processor-PicoRV32-orange?style=for-the-badge](https://img.shields.io/badge/Processor-PicoRV32-orange?style=for-the-badge)" alt="RISC-V">   \<img src="[https://img.shields.io/badge/HDL-Verilog%20%7C%20SystemVerilog-green?style=for-the-badge](https://img.shields.io/badge/HDL-Verilog%20%7C%20SystemVerilog-green?style=for-the-badge)" alt="HDL">   \<img src="[https://img.shields.io/badge/Target-Spartan--7-purple?style=for-the-badge](https://img.shields.io/badge/Target-Spartan--7-purple?style=for-the-badge)" alt="Spartan-7">   \<img src="[https://img.shields.io/badge/Simulation-Vivado-red?style=for-the-badge](https://img.shields.io/badge/Simulation-Vivado-red?style=for-the-badge)" alt="Vivado"> \</p>

---

## 🌌 Project Overview

**FlyAttitude** is an FPGA-oriented onboard navigation System-on-Chip (SoC) designed for CubeSat attitude and orbit computation.

The architecture combines a **PicoRV32 RISC-V processor** with a custom **Posit-based FMA–CORDIC coprocessor**. The processor manages navigation tasks and accelerator commands, while the coprocessor provides arithmetic and coordinate-processing operations.

The project explores efficient numerical computation for small satellite onboard systems using Posit arithmetic, fused multiply-add operations, Quire accumulation, and CORDIC algorithms.

> **Development approach:** Design and verify the numerical datapath first, integrate it with the RISC-V SoC, and evaluate the implementation on FPGA.

## 🛰️ System Architecture

```mermaid
flowchart TB
    A["GNSS / IMU / Magnetometer / Reference Sensors"] --> B["Sensor Data Interface"]
    B --> C["PicoRV32 RISC-V Processor"]
    C <-->|"Memory-Mapped Interface"| D["Posit FMA–CORDIC Coprocessor"]
    D --> E["Posit Arithmetic Unit"]
    D --> F["FMA / Quire Datapath"]
    D --> G["CORDIC Engine"]
    C --> H["Navigation Firmware"]
    E --> I["Navigation State Update"]
    F --> I
    G --> I
    I --> J["Position / Velocity / Attitude"]
    J --> K["Telemetry and Status"]
```

### Core Architecture Components

| Component                | Function                                                 |
| ------------------------ | -------------------------------------------------------- |
| PicoRV32                 | RISC-V control processor                                 |
| Posit Arithmetic Unit    | Posit addition, subtraction, multiplication and division |
| FMA / Quire              | Fused multiply-add and accumulation                      |
| CORDIC Engine            | Rotation, vectoring and trigonometric computation        |
| MMIO Interface           | Processor-to-coprocessor communication                   |
| Navigation Firmware      | Coordinates navigation computations                      |
| Verification Environment | Testbenches and reference-model comparison               |

## ⚙️ Key Technical Features

### 1. RISC-V Based SoC

- PicoRV32 processor integration.
- Memory-mapped coprocessor interface.
- Command, status and result register handling.
- Firmware-driven accelerator execution.

### 2. Posit Arithmetic Hardware

- Parameterized Posit arithmetic datapaths.
- P(16,1) and P(32,2) configurations across development phases.
- Posit addition, subtraction, multiplication and division.
- Quire-based accumulation.

### 3. FMA–CORDIC Coprocessor

- Fused multiply-add computation.
- Quire accumulation.
- CORDIC rotation and vectoring modes.
- Shared arithmetic hardware for navigation-related operations.

### 4. CubeSat Navigation Processing

The proposed navigation workflow uses:

- GNSS position and velocity data.
- Gyroscope and accelerometer measurements.
- Magnetometer reference vectors.
- Star-tracker or Sun-sensor reference data.

The initial verification workflow uses simulated or replayed sensor datasets.

## 🔬 Hardware Development and Verification

The repository is organized into three development phases.

| Phase   | Focus                                                                  |
| ------- | ---------------------------------------------------------------------- |
| Phase 1 | RTL integration, arithmetic verification and initial CORDIC/SoC checks |
| Phase 2 | Expanded Posit datapath and FMA–CORDIC integration                     |
| Phase 3 | FPU-free P(16,1) datapath and FPGA implementation evaluation           |

Each phase has its own RTL, testbenches, reference models, scripts and reports.

## 📊 Verification Results

The following results are reported in the respective project phase documentation.

### Phase 1

- 337 automated verification cases reported in the Phase 1 verification documentation.
- Posit arithmetic and CORDIC reference comparisons.
- CubeSat navigation scenario checks.

### Phase 3 — P(16,1), FPU-Free Configuration

| Verification                         |         Result |
| ------------------------------------ | -------------: |
| P-CMAC verification testbench        | 254 / 254 PASS |
| SoC integration testbench            |     3 / 3 PASS |
| End-to-end navigation test           |           PASS |
| CPU trap during tested SoC scenarios |              0 |

The Phase 3 end-to-end test reports **987 clock cycles (39.48 μs)** at a 25 MHz system clock.

### Numerical Error Analysis



*Posit CORDIC numerical error analysis from the Phase 3 verification results.*

### Navigation Verification Plots

\<p align="center">
&#x20; \<img src="phase1/plots/nav_convergence_bcd.png" width="48%" alt="Navigation convergence">
&#x20; \<img src="phase1/plots/nav_faults_outage.png" width="48%" alt="Navigation fault and outage analysis">
\</p>

\<p align="center">
&#x20; \<img src="phase1/plots/nav_noise_sweep.png" width="70%" alt="Navigation noise sweep">
\</p>

## 📈 FPGA Implementation Comparison

Phase 3 compares the P(16,1), FPU-free implementation against the Phase 2 P(32,2) implementation with FPU.

**Target FPGA:** Xilinx Spartan-7 XC7S50CSGA324-1

| FPGA Metric             | Phase 2: P(32,2) + FPU | Phase 3: P(16,1), No FPU |
| ----------------------- | ---------------------: | -----------------------: |
| Slice LUTs              |                 18,461 |                    9,963 |
| Slice Registers         |                  6,322 |                    4,100 |
| DSP48 Blocks            |                     25 |                        7 |
| Block RAM               |                      4 |                        4 |
| Setup Slack (WNS)       |              +1.372 ns |               +12.894 ns |
| Estimated Fmax          |            \~25.89 MHz |              \~36.89 MHz |
| Estimated Dynamic Power |                0.040 W |                  0.034 W |

### Resource Utilization

| Resource      | Reduction in Phase 3 |
| ------------- | -------------------: |
| LUTs          |                46.0% |
| Flip-Flops    |                35.1% |
| DSP48 Blocks  |                72.0% |
| Dynamic Power |                15.0% |

### FPGA Performance Summary



*The numerical error plot complements the FPGA implementation metrics. Refer to the Phase 3 reports for detailed timing, utilization, power and DRC results.*

## 🧪 Tools and Technologies

\<p align="center">   \<img src="[https://img.shields.io/badge/Verilog-HDL-blue?style=flat-square](https://img.shields.io/badge/Verilog-HDL-blue?style=flat-square)" alt="Verilog">   \<img src="[https://img.shields.io/badge/SystemVerilog-Verification-green?style=flat-square](https://img.shields.io/badge/SystemVerilog-Verification-green?style=flat-square)" alt="SystemVerilog">   \<img src="[https://img.shields.io/badge/Xilinx-Vivado-red?style=flat-square&logo=amd](https://img.shields.io/badge/Xilinx-Vivado-red?style=flat-square\&logo=amd)" alt="Vivado">   \<img src="[https://img.shields.io/badge/Python-Reference%20Models-yellow?style=flat-square&logo=python](https://img.shields.io/badge/Python-Reference%20Models-yellow?style=flat-square\&logo=python)" alt="Python">   \<img src="[https://img.shields.io/badge/MATLAB-Navigation%20Simulation-orange?style=flat-square&logo=mathworks](https://img.shields.io/badge/MATLAB-Navigation%20Simulation-orange?style=flat-square\&logo=mathworks)" alt="MATLAB">   \<img src="[https://img.shields.io/badge/RISC--V-Processor-purple?style=flat-square](https://img.shields.io/badge/RISC--V-Processor-purple?style=flat-square)" alt="RISC-V"> \</p>

- **RTL Design:** Verilog, SystemVerilog
- **Processor:** PicoRV32 RISC-V
- **FPGA Design:** Xilinx Vivado
- **Reference Models:** Python
- **Simulation:** MATLAB
- **Verification:** Testbenches, directed tests, randomized tests and reference comparisons
- **Target Device:** Xilinx Spartan-7 XC7S50

## 📁 Repository Structure

```text
FlyAttitude/
│
├── README.md
│
├── phase1/
│   ├── rtl/
│   ├── tb/
│   ├── ref/
│   ├── vectors/
│   ├── plots/
│   ├── results/
│   ├── scripts/
│   └── README.md
│
├── phase2/
│   ├── rtl/
│   ├── firmware/
│   ├── tb/
│   ├── ref/
│   ├── vectors/
│   ├── plots/
│   └── README.md
│
└── phase3/
    ├── rtl/
    ├── firmware/
    ├── tb/
    ├── ref/
    ├── vectors/
    ├── plots/
    ├── reports/
    ├── results/
    ├── scripts/
    ├── run_all_p3.ps1
    └── README.md
```

*The phase folders contain the detailed implementation, verification and report files.*

## ▶️ Getting Started

### 1. Clone the Repository

```bash
git clone https://github.com/Shriram1302/FlyAttitude_An_Onboard_Attitude_and_Orbit_Navigator_for_a_CubeSat.git
cd FlyAttitude_An_Onboard_Attitude_and_Orbit_Navigator_for_a_CubeSat
```

### 2. Open the Required Phase

```bash
cd phase3
```

### 3. Run the Verification Flow

The Phase 3 automation script is:

```powershell
powershell -ExecutionPolicy Bypass -File run_all_p3.ps1
```

For synthesis and implementation, use:

```powershell
powershell -ExecutionPolicy Bypass -File run_all_p3.ps1 -RunSynth
```

**Requirements:** Xilinx Vivado with `xsim` support and the target FPGA project settings. Review each phase README for its specific setup and execution instructions.

## 🚧 Current Scope and Future Development

FlyAttitude is an ongoing FPGA-based development project. The repository documents RTL implementation, simulation verification and FPGA implementation evaluation.

Future development directions include:

- Physical GNSS, IMU and reference-sensor integration.
- Hardware-in-the-loop navigation validation.
- Continuous operation and reliability testing.
- Telemetry interface integration.
- Further optimization for area, timing and power.
- Exploration of radiation-aware and fault-tolerant hardware techniques.

**Note:** The current documented verification uses simulated or replayed sensor data. The project should not be interpreted as a flight-qualified or space-deployed navigation system.

## 👨‍💻 Project Team

**Team Name:** FlyLogic
**Team ID:** M2026-095
**Institution:** Bannari Amman Institute of Technology
**Event:** VConnecTech Engineering Marathon 2026

**Project Role:** Team Lead & SoC Integration

## 📚 Documentation

- [Phase 1 — RTL Verification](phase1/README.md)
- [Phase 2 — Posit FMA–CORDIC Development](phase2/README.md)
- [Phase 3 — P(16,1) FPU-Free Implementation](phase3/README.md)

## 🔗 Project Repository

[GitHub — FlyAttitude](https://github.com/Shriram1302/FlyAttitude_An_Onboard_Attitude_and_Orbit_Navigator_for_a_CubeSat)

---

\<p align="center">
&#x20; \<strong>FlyAttitude — Efficient Onboard Computation for Next-Generation Small Satellites 🚀\</strong>
\</p>
