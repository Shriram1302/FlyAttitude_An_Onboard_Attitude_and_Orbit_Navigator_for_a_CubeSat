# FlyAttitude Phase-3: Low-Power 100 MHz FPU-Free Posit(16,1) CubeSat SoC

Phase-3 removes the IEEE-754 DP FPU (`u_fp64_accel` / `fp64_mmio_accel` / `double_multiplier`), converts the entire arithmetic/navigation datapath from **Posit(32,2)** (`512`-bit Quire, 24-iteration CORDIC) to **Posit(16,1)** (`256`-bit Quire, 16-iteration CORDIC), removes the `MMCME2_ADV` (`106 mW`), applies clock-enable gating + `power_opt_design`, and closes timing at **`100.000 MHz`** on the RealDigital Boolean Board (`xc7s50csga324-1`).

---

## Architecture, Timing & Low-Power Optimizations (`100 MHz`)
- **FPU Removed**: Deleted `u_fp64_accel` and stripped Slave 2 (`0x2000_xxxx`) from `soc_bus_interconnect.v` (unmapped `0x2000_xxxx` reads safely return `32'hDEADBEEF`).
- **Posit Format P(16,1)**: Updated `POSIT_N=16`, `POSIT_ES=1` across `posit_cordic_pcmac.v`, `flyattitude_soc.v`, and `soc_top_boolean.v`, with 256-bit `posar_quire_param` and 16-iteration CORDIC (`MAX_ITER=16`).
- **MMCM-Free Direct `100 MHz` Clocking**: `soc_top_boolean.v` drives `clk_sys` directly from `clk_100m` via `IBUF -> BUFG` (eliminating `1` MMCM and `0.106 W`), with `UART_BAUD_DIV=868` (`115200` baud) and `i2c_controller.v` default divider `250`.
- **Per-Unit Clock Enables (`en`) + `power_opt_design`**: `posit_cordic_pcmac.v` gates `u_quire`, `u_fma_lane1`, `u_fma_lane2`, `u_angle_adder`, and `posar_encoder_pipe` when idle (`u_quire` dynamic power reduced from `0.047 W` to `0.014 W`), and `run_synth_boolean.tcl` runs `power_opt_design`.
- **16x16 Single-DSP Multiply + 0-DSP CPU MUL**: Stripped constant `4'b0000` decoder LSBs before multiply (`posar_fma_pipe`, `posar_quire_param`) with `MREG+PREG`, and set PicoRV32 `ENABLE_FAST_MUL=0` (saving `4` DSPs and clearing `SYNTH-10` / `SYNTH-11`).
- **Balanced Pipelining for `100 MHz` Closure**: Logarithmic tree LZC (`posar_lzc.v`), 2-stage pipelined encoder (`posar_encoder_pipe.v`), 9-stage FMA/Adder (`PIPE_WAIT_MAX=10`), 14-stage 128b split-carry Quire (`QUIRE_WAIT_MAX=14`), PicoRV32 `TWO_CYCLE_COMPARE=1` / `TWO_CYCLE_ALU=1`, plus XDC I/O constraints clearing `TIMING-18`.

---

## Verification Results (Vivado `xsim` 2018.3)

| Testbench | Scope | Result | Key Metrics |
| :--- | :--- | :--- | :--- |
| `tb/tb_pcmac_verif.v` | Unit + P-CMAC MMIO (`254` vectors) | **254 / 254 PASS** (`0` fail) | FMA P(16,1) `70/70`, 256b Quire `40/40`, MMIO Arith/Faults `44/44`, CORDIC ROT `50/50` (max err `5.8600e-03`), CORDIC VEC `50/50` (angle max `9.7700e-04 rad`, mag max `3.1200e-02`) |
| `tb/tb_flyattitude_soc.v` | Full RV32IM + P-CMAC SoC | **3 / 3 PASS** (`trap=0`) | Cycle 1 `EST_RX=0x4000, YAW=0x3920`; Cycle 2 `EST_RX=0x5400 [2.5], YAW=0x4922 [pi/2]`; Cycle 3 fault rejection `rej_cnt=1, degraded=1, EST_RX=0x5400` |
| `tb/tb_onecase.v` | Single CubeSat Timing Benchmark (`100 MHz`) | **PASS** (`trap=0`) | **1,166 cycles (`11,660 ns` = `11.66 us`)**, `50` P-CMAC MMIO handshakes (`EST_RX=0x5000`, `PITCH_QY=0x2000`, `MAG_NORM=0x4000`, `YAW_RAD=0x4922`, `SUN_ROT_Y=0x4000`) |

---

## Measured Comparison: Phase-2 vs. Phase-3 (`25 MHz` Baseline & `100 MHz` Low-Power)
Target FPGA: Xilinx Spartan-7 `xc7s50csga324-1`.

| Metric | Phase-2 (`P(32,2)`+FPU @ `25 MHz`) | Phase-3 MMCM (`100 MHz`) | Phase-3 Low-Power No-MMCM (**`100 MHz`**) |
| :--- | :---: | :---: | :---: |
| **Clock Frequency (`clk_sys`)** | `25.000 MHz` (`40.0 ns`) | `100.000 MHz` (`10.0 ns`) | **`100.000 MHz` (`10.0 ns`, 0 MMCM)** |
| **Total Slice LUTs** (`32,600` avail) | `18,461` (`56.63%`) | `9,593` (`29.43%`) | **`9,485` (`29.10%`)** (`-48.6%` vs P2) |
| **Total Slice Registers / FFs** (`65,200` avail) | `6,322` (`9.70%`) | `6,697` (`10.27%`) | **`6,901` (`10.58%`)** |
| **DSP48 Blocks** (`120` avail) | `25` (`20.83%`) | `7` (`5.83%`) | **`3` (`2.50%`)** (`-88.0%` vs P2) |
| **Block RAM (`RAMB36`)** (`75` avail) | `4` (`5.33%`) | `4` (`5.33%`) | `4` (`5.33%`) |
| **MMCM / BUFG** | `0` / `2` | `1` / `3` | **`0` / `1`** |
| **Setup / Hold Slack (`WNS`/`WHS`)** | `+1.372 ns` / `+0.079 ns` | `+0.206 ns` / `+0.021 ns` | **`+0.005 ns` / `+0.040 ns`** (`0` failing) |
| **Total On-Chip Power** | `0.114 W` (@ `25 MHz`) | `0.297 W` (@ `100 MHz`) | **`0.146 W` (@ `100 MHz`)** (`-50.8%` vs MMCM) |
| **Dynamic Power** | `0.040 W` (@ `25 MHz`) | `0.225 W` (@ `100 MHz`) | **`0.074 W` (@ `100 MHz`)** (`-67.1%` vs MMCM) |
| **Static Power** | `0.074 W` | `0.072 W` | **`0.072 W`** |
| **End-to-End Nav Cycle (`tb_onecase`)** | — | `11.42 us` (`1,142` cyc) | **`11.66 us` (`1,166` cyc)** |
| **Methodology Violations (`impl_methodology.rpt`)** | — | `45` *(Vivado GUI)* | **`0` Violations** |
| **Implementation DRC (`impl_drc.rpt`)** | Clean | `0` Errors (`12` `DPIP`/`REQP`) | **`0` Errors** (`6` `DPIP-1` warns, `8` `REQP` advisories) |

---

## Quick Run Commands

```powershell
# Run full simulation suite (254 P-CMAC tests + 3 SoC checks + tb_onecase) + Python report
powershell -ExecutionPolicy Bypass -File run_all_p3.ps1

# Also run Vivado 2018.3 Synthesis & Implementation (xc7s50csga324-1)
powershell -ExecutionPolicy Bypass -File run_all_p3.ps1 -RunSynth
```
