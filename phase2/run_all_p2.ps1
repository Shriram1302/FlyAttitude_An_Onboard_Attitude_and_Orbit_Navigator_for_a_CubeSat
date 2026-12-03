# ============================================================================
# FlyAttitude Phase-2 End-to-End Verification Runner (P(32,2) Unified P-CMAC)
# Usage: powershell -ExecutionPolicy Bypass -File .\run_all_p2.ps1 [-RunSynth]
# ============================================================================
param(
    [switch]$RunSynth
)

$ErrorActionPreference = "Stop"
$p2 = Split-Path -Parent $MyInvocation.MyCommand.Path
$vivBin = "C:\Xilinx\Vivado\2018.3\bin"
if (-not (Test-Path "$vivBin\xvlog.bat")) {
    $cmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
    if ($cmd) { $vivBin = Split-Path -Parent $cmd.Source }
    else { throw "Vivado xvlog.bat not found." }
}

Write-Host "`n[1/5] Generating Phase-2 P(32,2) FMA, 512b Quire & CORDIC Vectors..." -ForegroundColor Cyan
python "$p2\ref\gen_vectors_p2.py"
if ($LASTEXITCODE -ne 0) { throw "Vector generation failed." }

Write-Host "`n[2/5] Assembling FlyAttitude Navigation Firmware (RV32IM)..." -ForegroundColor Cyan
python "$p2\firmware\assembler.py" "$p2\firmware\flyattitude_nav.s" "$p2\rtl\soc\firmware.hex"
if ($LASTEXITCODE -ne 0) { throw "Firmware assembly failed." }

New-Item -ItemType Directory -Force -Path "$p2\sim_work" | Out-Null
New-Item -ItemType Directory -Force -Path "$p2\results" | Out-Null
New-Item -ItemType Directory -Force -Path "$p2\plots" | Out-Null
Copy-Item "$p2\vectors\*.hex" "$p2\sim_work\" -Force
Copy-Item "$p2\rtl\soc\firmware.hex" "$p2\sim_work\" -Force

Write-Host "`n[3/5] Compiling & Running P-CMAC + 512b Quire + FMA Testbench (254 cases)..." -ForegroundColor Cyan
Push-Location "$p2\sim_work"
& "$vivBin\xvlog.bat" -i "$p2\rtl\posar" `
  "$p2\rtl\posar\posar_lzc.v" "$p2\rtl\posar\posar_decoder.v" "$p2\rtl\posar\posar_encoder.v" `
  "$p2\rtl\posar\posar_addsub.v" "$p2\rtl\posar\posar_mul.v" "$p2\rtl\posar\posar_div.v" `
  "$p2\rtl\posar\posar_pau.v" "$p2\rtl\posar\posar_fma.v" "$p2\rtl\posar\posar_fma_pipe.v" "$p2\rtl\posar\posar_add_pipe.v" "$p2\rtl\posar\posar_quire_param.v" `
  "$p2\rtl\pcmac\posit_cordic_pcmac.v" "$p2\tb\tb_pcmac_verif.v"
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xvlog P-CMAC failed." }
& "$vivBin\xelab.bat" -debug typical tb_pcmac_verif -s sim_pcmac
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xelab P-CMAC failed." }
& "$vivBin\xsim.bat" sim_pcmac -runall
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xsim P-CMAC failed." }
Copy-Item "$p2\sim_work\pcmac_test_results.csv" "$p2\results\pcmac_test_results.csv" -Force

Write-Host "`n[4/5] Compiling & Running Full PicoRV32 + P-CMAC SoC Testbench..." -ForegroundColor Cyan
& "$vivBin\xvlog.bat" -i "$p2\rtl\posar" `
  "$p2\rtl\posar\posar_lzc.v" "$p2\rtl\posar\posar_decoder.v" "$p2\rtl\posar\posar_encoder.v" `
  "$p2\rtl\posar\posar_addsub.v" "$p2\rtl\posar\posar_mul.v" "$p2\rtl\posar\posar_div.v" `
  "$p2\rtl\posar\posar_pau.v" "$p2\rtl\posar\posar_fma.v" "$p2\rtl\posar\posar_fma_pipe.v" "$p2\rtl\posar\posar_add_pipe.v" "$p2\rtl\posar\posar_quire_param.v" `
  "$p2\rtl\pcmac\posit_cordic_pcmac.v" "$p2\rtl\soc\picorv32.v" "$p2\rtl\soc\soc_ram.v" `
  "$p2\rtl\soc\uart_controller.v" "$p2\rtl\soc\timer.v" "$p2\rtl\soc\gpio.v" `
  "$p2\rtl\soc\i2c_controller.v" "$p2\rtl\soc\double_multiplier.v" "$p2\rtl\soc\fp64_mmio_accel.v" `
  "$p2\rtl\soc\sensor_mailbox.v" "$p2\rtl\soc\soc_bus_interconnect.v" "$p2\rtl\soc\flyattitude_soc.v" `
  "$p2\tb\tb_flyattitude_soc.v"
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xvlog SoC failed." }
& "$vivBin\xelab.bat" -debug typical tb_flyattitude_soc -s sim_soc
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xelab SoC failed." }
& "$vivBin\xsim.bat" sim_soc -runall
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xsim SoC failed." }
Pop-Location

if ($RunSynth) {
    Write-Host "`n[Optional] Running Vivado Synthesis & Implementation (xc7s50csga324-1)..." -ForegroundColor Yellow
    & "$vivBin\vivado.bat" -mode batch -nojournal -nolog -source "$p2\scripts\run_synth_boolean.tcl"
    if ($LASTEXITCODE -ne 0) { throw "Vivado synthesis/implementation failed." }
}

Write-Host "`n[5/5] Running CubeSat Navigation Scenarios (A-H) & Generating Reports/Plots..." -ForegroundColor Cyan
python "$p2\ref\nav_sim.py"
if ($LASTEXITCODE -ne 0) { throw "nav_sim.py failed." }
python "$p2\ref\analyze_phase2.py"
if ($LASTEXITCODE -ne 0) { throw "analyze_phase2.py failed." }
