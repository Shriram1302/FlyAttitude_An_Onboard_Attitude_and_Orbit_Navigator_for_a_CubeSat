# FlyAttitude Phase 2: P(32,2) Unified P-CMAC, 512-bit Quire & CubeSat SoC

This workspace (`phase2_test`) implements and verifies the Phase-2 **FlyAttitude** CubeSat onboard navigation hardware/software architecture using **Posit(32,2)** (`POSIT_N=32, POSIT_ES=2`, parameterized for later `P(16,1)` comparison), written in **pure Verilog-2001** and verified on **Xilinx Vivado 2018.3** targeting the **RealDigital Boolean Board (`xc7s50csga324-1`)**.

> [!NOTE]
> Research and simulation/FPGA prototype only; not certified flight hardware.

---

## 1. Key Deliverables Built in `phase2_test`

### A. Unified Posit FMA–CORDIC Coprocessor (`P-CMAC`) & Pipelined Arithmetic
- [posit_cordic_pcmac.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/rtl/pcmac/posit_cordic_pcmac.v) — MMIO (`0x5000_0000`) coprocessor sharing dual 3-stage pipelined Posit FMA lanes (`posar_fma_pipe`), a 3-stage pipelined Posit angle adder (`posar_add_pipe`), a Posit-native constant ROM ($2^{-i}, \arctan(2^{-i})$), and the parameterized 512-bit Quire (`posar_quire_param`). Supports FMA, ADD, SUB, MUL, QUIRE_MAC, CORDIC Rotation (`pi/2` quadrant pre-reduction), and CORDIC Vectoring (`Q2/Q3` quadrant mapping), plus `err_illegal`, `err_nar`, `err_timeout`, and `irq` reporting.
- [posar_fma.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/rtl/posar/posar_fma.v) & [posar_fma_pipe.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/rtl/posar/posar_fma_pipe.v) — Zero-intermediate-rounding Posit FMA ($a \cdot b + c$) and its 3-stage pipelined synthesis variant (`s1`: decode + $36\times 36$ DSP multiply, `s2`: align + 72-bit add/sub, `s3`: 72-bit LZC + norm -> RNE encoder).
- [posar_add_pipe.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/posar/posar_add_pipe.v) — Zero-DSP, 3-stage pipelined Posit angle adder/subtractor matching the P-CMAC CORDIC lockstep cadence.
- [posar_quire_param.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/posar/posar_quire_param.v) — Parameterized exact Quire accumulator (`512`-bit / `Q_FRAC=240` for `P(32,2)`; `256`-bit / `Q_FRAC=128` for `P(16,1)`), pipelined across Stage 1A (decode/DSP mul), Stage 1B (512-bit shift/negate), Stage 2 (512-bit exact fixed-point accumulation), Stage 3A (512-bit signed magnitude), and Stage 3B (LZC + RNE Posit conversion).

### B. Full CubeSat SoC & Navigation Firmware (`RV32IM`)
- [flyattitude_soc.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/soc/flyattitude_soc.v) & [soc_bus_interconnect.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/soc/soc_bus_interconnect.v) — Integrates PicoRV32 (`0x0000_0000` SRAM), UART (`0x1000_0000`), IEEE-754 FP64 baseline accelerator (`0x2000_0000`), Timer (`0x3000_0000`), GPIO (`0x4000_0000`), `P-CMAC` (`0x5000_0000`), I2C (`0x6000_0000`), and Sensor Mailbox (`0x7000_0000`).
- [sensor_mailbox.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/soc/sensor_mailbox.v) — 32-word MMIO mailbox with external sensor/fault injection interface and observable CubeSat navigation state registers.
- [flyattitude_nav.s](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/firmware/flyattitude_nav.s) & [assembler.py](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/firmware/assembler.py) — RV32IM bare-metal firmware (`268` instructions / `1072` bytes) performing P-CMAC boot self-tests (`FMA`, `QUIRE512`, `CORDIC_ROT`, `ILLEGAL_CMD`), state prediction/correction updates via P-CMAC, and stale/invalid sensor rejection (`degraded_mode` & `rej_cnt`).
- [soc_top_boolean.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/rtl/soc/soc_top_boolean.v) & [boolean_board.xdc](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/constrs/boolean_board.xdc) — RealDigital Boolean Board (`xc7s50csga324-1`) 25 MHz wrapper and XDC constraints.

### C. Pure Verilog-2001 Testbenches & Python Analysis
- [tb_pcmac_verif.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/tb/tb_pcmac_verif.v) — 254 directed & seeded test cases across `posar_fma`, `posar_quire_param`, P-CMAC MMIO arithmetic/quire/faults/reset, CORDIC Rotation, and CORDIC Vectoring.
- [tb_flyattitude_soc.v](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/tb/tb_flyattitude_soc.v) — Full-SoC testbench verifying CPU boot self-tests, valid Cycle 1/2 state corrections (`EST_RX=2.5`, `YAW=pi/2`), and Cycle 3 stale-fault rejection (`rej_cnt=1`, `degraded=1`, state preserved).
- [gen_vectors_p2.py](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/ref/gen_vectors_p2.py), [nav_sim.py](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/ref/nav_sim.py), [analyze_phase2.py](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION IN ECE/VLSI/Projects/CubeSat/phase2_test/ref/analyze_phase2.py)

---

## 2. Verified Simulation Results (Vivado 2018.3 `xsim`)

| Verification Suite | Total | Pass | Fail | Key Observed Metrics |
|---|---:|---:|---:|---|
| 1. `posar_fma` `P(32,2)` (`tb_pcmac_verif.v`) | 70 | 70 | 0 | Exact RNE match vs Python `Fraction` model |
| 2. `posar_quire_param` 512-bit (`tb_pcmac_verif.v`) | 40 | 40 | 0 | Exact 4-tap MAC & cancellation accumulation |
| 3. P-CMAC MMIO Arith / Quire / Faults / Reset | 44 | 44 | 0 | 40 Arith + `PCMAC_QUIRE_MMIO` + `PCMAC_ILLEGAL_CMD` + `PCMAC_NAR_FAULT` + `PCMAC_RST_ACTIVE` |
| 4. P-CMAC CORDIC Rotation (`tb_pcmac_verif.v`) | 50 | 50 | 0 | Max \|x,y\| err = `9.686e-07`, mean = `2.683e-07` |
| 5. P-CMAC CORDIC Vectoring (`tb_pcmac_verif.v`) | 50 | 50 | 0 | Max angle err = `1.341e-07` rad, max mag err = `1.526e-05` |
| **Total RTL / P-CMAC Cases** | **254** | **254** | **0** | **0 Assert Errors** ([pcmac_test_results.csv](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/results/pcmac_test_results.csv)) |
| Full SoC Verification (`tb_flyattitude_soc.v`) | 3 | 3 | 0 | `trap=0`, Cycle 1 & 2 state correction + Cycle 3 fault rejection |
| CubeSat Navigation Suite (`nav_sim.py`) | 10 | 10 | 0 | Nominal pos RMSE `0.475 m`, Scenario G `13` fault rejections, Scenario H `4` SW fallbacks |

---

## 3. Vivado Implementation Results — RealDigital Boolean Board (`xc7s50csga324-1` @ 25 MHz)

Extracted directly from [impl_utilization_hier.rpt](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/reports/impl_utilization_hier.rpt), [impl_timing.rpt](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/reports/impl_timing.rpt), and [impl_power.rpt](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/reports/impl_power.rpt):

| Module / Subsystem | Slice LUTs | Slice Registers (FFs) | RAMB36 | DSP48 |
|---|---:|---:|---:|---:|
| **`soc_top_boolean` (Full SoC)** | **18,461 (56.63%)** | **6,322 (9.70%)** | **4 (5.33%)** | **25 (20.83%)** |
| └─ `u_pcmac` (`posit_cordic_pcmac`) | 15,163 | 3,262 | 0 | 12 |
| &nbsp;&nbsp;&nbsp;&nbsp;├─ `u_quire` (`posar_quire_param`, 512-bit) | 8,061 | 1,678 | 0 | 4 |
| &nbsp;&nbsp;&nbsp;&nbsp;├─ `u_fma_lane1` (`posar_fma_pipe`) | 2,543 | 396 | 0 | 4 |
| &nbsp;&nbsp;&nbsp;&nbsp;├─ `u_fma_lane2` (`posar_fma_pipe`) | 2,492 | 396 | 0 | 4 |
| &nbsp;&nbsp;&nbsp;&nbsp;├─ `u_angle_adder` (`posar_add_pipe`) | 1,466 | 259 | 0 | 0 |
| &nbsp;&nbsp;&nbsp;&nbsp;└─ FSM / MMIO / CORDIC ROM | 601 | 533 | 0 | 0 |
| └─ `u_picorv32` (RV32IM CPU) | 2,102 | 841 | 0 | 4 |
| └─ `u_fp64_accel` (IEEE-754 DP baseline mult) | 585 | 755 | 0 | 9 |
| └─ `u_sensor_mailbox` + UART/I2C/Timer/GPIO/RAM/Interconnect | 611 | 1,459 | 4 | 0 |

- **Timing (`clk_sys` = 25.000 MHz, 40.000 ns period)**: **All user constraints met** — **WNS = `+1.372 ns`**, `TNS = 0.000 ns`, `WHS = +0.079 ns`, `THS = 0.000 ns` (`F_max ≈ 25.89 MHz`).
- **Estimated On-Chip Power (vectorless)**: **0.114 W total** (0.040 W Dynamic + 0.074 W Static, junction temp 25.6 °C).

---

## 4. How to Run

- **Full simulation + navigation + plots (PowerShell)**:
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\run_all_p2.ps1
  ```
- **Include full Vivado synthesis & implementation (`xc7s50csga324-1`)**:
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\run_all_p2.ps1 -RunSynth
  ```
- **Open in Vivado GUI**: open `vivado_project/flyattitude_phase2.xpr` generated by [create_vivado_project.tcl](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/scripts/create_vivado_project.tcl), or run [run_vivado_sim.tcl](file:///C:/Users/santh/OneDrive/Dokumen/EDUCATION%20IN%20ECE/VLSI/Projects/CubeSat/phase2_test/scripts/run_vivado_sim.tcl) in batch mode.
