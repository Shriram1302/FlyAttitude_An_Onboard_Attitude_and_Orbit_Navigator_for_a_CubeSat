# FlyAttitude RTL Verification & CubeSat State-Correction Framework

## 1. Architecture & RTL Inventory (Implemented vs. Missing/Placeholder)

This workspace (`phase1_test`) integrates and verifies the RTL reviewed from your three sources:

| Source | Implemented Modules | Status / Notes |
|---|---|---|
| **POSAR** (`rtl/posar/`) | `posar_pau.v`, `posar_pau_top.v`, `posar_quire.v`, `posar_decoder.v`, `posar_encoder.v`, `posar_addsub.v`, `posar_mul.v`, `posar_div.v`, `posar_lzc.v` | **Implemented.** `P(16,1)` & `P(32,2)` PAU (ADD/SUB/MUL/DIV) + `P(8,0)` exact Quire8 FMA. Note: `posar_pau_top.v` uses a sequential restoring divider (`NIT = N+8` cycles) for `N > 8`. |
| **RISV-SOC** (`rtl/soc/`) | `rocket_nav_soc.v`, `picorv32.v`, `soc_bus_interconnect.v`, `soc_ram.v`, `uart_controller.v`, `timer.v`, `gpio.v`, `i2c_controller.v`, `fp64_mmio_accel.v`, `double_multiplier.v`, `posit_mac_mmio_accel.v`, `posit_add.v`, `posit_mult.v` | **Implemented.** Note: `fpu_mmio_accel.v` & `fpu_sp.v` exist in `rtl/soc/` but are **not** instantiated in `rocket_nav_soc.v`. `i2c_controller.v` had a declaration-order error (`state`/`S_IDLE` used before declaration), fixed in the local `rtl/soc/` copy. |
| **GitHub Compass** (`rtl/cordic/`) | `CORDIC.v` (`Composs_output_3`), `bam_to_angle.v` | **Implemented (Vectoring Only).** 16-bit fixed-point vectoring-mode CORDIC (`x_in, y_in -> theta [32b BAM], magnitude [16b]`). |
| **Not Yet Implemented (Gaps)** | Shared **Posit-domain FMA–CORDIC** coprocessor, **CORDIC Rotation mode**, **P(16,1)/P(32,2) Quire**, **CubeSat GNSS/Star-Tracker/Sun-Sensor estimator firmware** | **UNDEFINED / NOT IN RTL.** Marked clearly rather than fabricated. Navigation & state-correction Scenarios A–H are verified in the independent Python simulator (`ref/nav_sim.py`) plus RTL HIL checks in `tb/tb_flyattitude_verif.sv`. |

---

## 2. How to Run in Vivado

### Option A — Vivado GUI (Interactive)
1. Generate (or open) the Vivado project:
   ```powershell
   vivado -mode batch -source scripts/create_vivado_project.tcl
   ```
2. Open `vivado_proj/flyattitude_verif.xpr` in **Xilinx Vivado**.
3. In **Flow Navigator -> Simulation -> Run Simulation -> Run Behavioral Simulation**, Vivado will run `tb_flyattitude_verif` (**337 automated test cases** across POSAR, Quire8, Posit MAC MMIO, CORDIC, and CubeSat HIL checks) and write `rtl_test_results.csv` inside the simulation run directory.
4. To run the full SoC boot smoke test (`rocket_nav_soc`), right-click `tb_soc_smoke.v` under Simulation Sources -> **Set as Top**, then re-run Behavioral Simulation.
*(Note: If you opened `flyattitude_verif.xpr` before the `.sv` → `.v` update, close the project in Vivado and run `vivado -mode batch -source scripts/run_vivado_sim.tcl`, or remove the missing `.sv` entries in Simulation Sources and add `tb/tb_flyattitude_verif.v` and `tb/tb_soc_smoke.v`.)*

### Option B — Vivado Batch Tcl
```powershell
vivado -mode batch -source scripts/run_vivado_sim.tcl
```

### Option C — Full Automated Suite (Vivado `xsim` + Python Reference + Scenarios + Plots)
```powershell
powershell -ExecutionPolicy Bypass -File run_all.ps1
```

---

## 3. Verification Artifacts

- **Testbenches & Assertions (Pure Verilog-2001)**: `tb/tb_flyattitude_verif.v` (337 cases + procedural protocol/reset assertions, DPR Table III summary), `tb/tb_soc_smoke.v`
- **Independent Reference Models**: `ref/posit_ref.py` (`fractions.Fraction` exact rational Posit & Quire8), `ref/cordic_ref.py`, `ref/nav_sim.py` (Scenarios A–H)
- **Test Vector Catalog**: `vectors/test_catalog.json` & `vectors/*.hex` (260 vector entries)
- **CSV Metrics**: `results/rtl_test_results.csv`, `results/nav_scenarios_summary.csv`, `results/SCEN_*_trace.csv`
- **Plots**: `plots/rtl_error_analysis.png`, `plots/nav_convergence_bcd.png`, `plots/nav_faults_outage.png`, `plots/nav_noise_sweep.png`
- **Summary**: `results/summary_report.txt`

---

## 4. RTL Fixes Applied

1. **`posit_mac_mmio_accel` (`1 / 30` → `30 / 30` PASS, 100% 0-ULP bit-exact)**:
   - **Root Cause**: Original PACoGen `posit_add.v` and `posit_mult.v` collided on shared helper module names (`reg_exp_op` width mismatch causing `0xXxxxxxxx`), and PACoGen's `N`-bit alignment shifter dropped sticky bits on 2 negative sums (1-ULP error).
   - **Applied Fix**: Switched `posit_mac_mmio_accel.v` to instantiate verified `posar_pau #(.N(32), .ES(2))` units for multiply and add. Now **30 / 30 PASS** with zero compiler warnings.

2. **`CORDIC.v` (`48 / 61` → `61 / 61` PASS, 100%)**:
   - **Root Cause**: `CORDIC.v` zero-extended negative `-y_in` in Q2 (`x < 0, y > 0`) and truncated near-unit vectors `(1,0)`, `(0,1)`.
   - **Applied Fix**: Added `FRAC_BITS = 12` (`WORK_W = INTERNAL_WIDTH + 12`) and full-width signed negation (`-x_in_scaled`, `-y_in_scaled`) in `rtl/cordic/CORDIC.v`. All **61 / 61** CORDIC cases pass.
