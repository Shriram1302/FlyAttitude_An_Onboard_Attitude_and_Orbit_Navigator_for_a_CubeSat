# =============================================================================
# FlyAttitude Automated Verification Runner (Windows PowerShell + Vivado 2018.3)
# Runs:
#   1. Independent vector generation (260 vector entries -> 337 RTL checks)
#   2. Vivado xsim RTL testbench (tb_flyattitude_verif.sv)
#   3. Vivado xsim SoC boot smoke test (tb_soc_smoke.sv)
#   4. CubeSat Navigation Scenarios A-H (Python reference + plots)
#   5. Consolidated analysis, plots, and pass/fail summary
# =============================================================================

$ErrorActionPreference = "Stop"
$ws = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ws

Write-Host "`n[1/5] Generating 260 directed & seeded-random test vectors..." -ForegroundColor Cyan
python "$ws\ref\gen_vectors.py"

New-Item -ItemType Directory -Force -Path "$ws\sim_work" | Out-Null
Copy-Item "$ws\vectors\*.hex" "$ws\sim_work\" -Force
Push-Location "$ws\sim_work"

Write-Host "`n[2/5] Compiling and running tb_flyattitude_verif (337 Verilog-2001 test cases) in Vivado xsim..." -ForegroundColor Cyan
$unitVFiles = @()
$unitVFiles += (Get-ChildItem "$ws\rtl\posar\*.v" | ForEach-Object { $_.FullName })
$unitVFiles += (Get-ChildItem "$ws\rtl\cordic\*.v" | ForEach-Object { $_.FullName })
$unitVFiles += "$ws\rtl\soc\posit_mac_mmio_accel.v"

& xvlog -i "$ws\rtl\posar" @unitVFiles "$ws\tb\tb_flyattitude_verif.v"
if ($LASTEXITCODE -ne 0) { throw "xvlog failed for tb_flyattitude_verif" }

& xelab -debug typical tb_flyattitude_verif -s sim_verif
if ($LASTEXITCODE -eq 0) { } else { throw "xelab failed for tb_flyattitude_verif" }

& xsim sim_verif -runall | Tee-Object -FilePath "$ws\results\xsim_unit_verif.log"
Copy-Item "$ws\sim_work\rtl_test_results.csv" "$ws\results\rtl_test_results.csv" -Force

Write-Host "`n[3/5] Compiling and running tb_soc_smoke (rocket_nav_soc) in Vivado xsim..." -ForegroundColor Cyan
Copy-Item "$ws\rtl\soc\firmware.hex" "$ws\sim_work\firmware.hex" -Force
$socVFiles = @(
    "$ws\rtl\posar\posar_lzc.v",
    "$ws\rtl\posar\posar_decoder.v",
    "$ws\rtl\posar\posar_encoder.v",
    "$ws\rtl\posar\posar_addsub.v",
    "$ws\rtl\posar\posar_mul.v",
    "$ws\rtl\posar\posar_div.v",
    "$ws\rtl\posar\posar_pau.v",
    "$ws\rtl\soc\picorv32.v",
    "$ws\rtl\soc\soc_bus_interconnect.v",
    "$ws\rtl\soc\soc_ram.v",
    "$ws\rtl\soc\uart_controller.v",
    "$ws\rtl\soc\timer.v",
    "$ws\rtl\soc\gpio.v",
    "$ws\rtl\soc\i2c_controller.v",
    "$ws\rtl\soc\fp64_mmio_accel.v",
    "$ws\rtl\soc\double_multiplier.v",
    "$ws\rtl\soc\posit_mac_mmio_accel.v",
    "$ws\rtl\soc\rocket_nav_soc.v"
)
& xvlog -i "$ws\rtl\posar" @socVFiles "$ws\tb\tb_soc_smoke.v"
if ($LASTEXITCODE -ne 0) { throw "xvlog failed for tb_soc_smoke" }
& xelab -debug typical tb_soc_smoke -s sim_soc
if ($LASTEXITCODE -ne 0) { throw "xelab failed for tb_soc_smoke" }
& xsim sim_soc -runall | Tee-Object -FilePath "$ws\results\xsim_soc_smoke.log"

Pop-Location

Write-Host "`n[4/5] Running CubeSat navigation scenarios A-H..." -ForegroundColor Cyan
python "$ws\ref\nav_sim.py"

Write-Host "`n[5/5] Generating RTL error plots & consolidated summary report..." -ForegroundColor Cyan
python "$ws\ref\analyze_results.py"
