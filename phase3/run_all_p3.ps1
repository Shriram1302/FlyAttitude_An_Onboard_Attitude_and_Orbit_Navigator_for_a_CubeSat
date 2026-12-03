# ============================================================================
# FlyAttitude Phase-3 End-to-End Runner (P(16,1) Unified P-CMAC, FPU-Free)
# Usage: powershell -ExecutionPolicy Bypass -File .\run_all_p3.ps1 [-RunSynth]
# ============================================================================
param(
    [switch]$RunSynth
)

$ErrorActionPreference = "Stop"
$p3 = Split-Path -Parent $MyInvocation.MyCommand.Path
$vivBin = "C:\Xilinx\Vivado\2018.3\bin"
if (-not (Test-Path "$vivBin\xvlog.bat")) {
    $cmd = Get-Command xvlog.bat -ErrorAction SilentlyContinue
    if ($cmd) { $vivBin = Split-Path -Parent $cmd.Source }
    else { throw "Vivado xvlog.bat not found." }
}

Write-Host "`n[1/5] Generating Phase-3 P(16,1) FMA, 256b Quire & CORDIC Vectors..." -ForegroundColor Cyan
python "$p3\ref\gen_vectors_p3.py"
if ($LASTEXITCODE -ne 0) { throw "Vector generation failed." }

Write-Host "`n[2/5] Assembling FlyAttitude P(16,1) Navigation Firmware (RV32IM)..." -ForegroundColor Cyan
python "$p3\firmware\assembler.py" "$p3\firmware\flyattitude_nav.s" "$p3\rtl\soc\firmware.hex"
if ($LASTEXITCODE -ne 0) { throw "Firmware assembly failed." }

New-Item -ItemType Directory -Force -Path "$p3\sim_work" | Out-Null
New-Item -ItemType Directory -Force -Path "$p3\results" | Out-Null
New-Item -ItemType Directory -Force -Path "$p3\plots" | Out-Null
Copy-Item "$p3\vectors\*.hex" "$p3\sim_work\" -Force
Copy-Item "$p3\rtl\soc\firmware.hex" "$p3\sim_work\" -Force

Write-Host "`n[3/5] Compiling & Running P(16,1) P-CMAC + 256b Quire Testbench (254 cases)..." -ForegroundColor Cyan
Push-Location "$p3\sim_work"
& "$vivBin\xvlog.bat" -i "$p3\rtl\posar" `
  "$p3\rtl\posar\posar_lzc.v" "$p3\rtl\posar\posar_decoder.v" "$p3\rtl\posar\posar_encoder.v" "$p3\rtl\posar\posar_encoder_pipe.v" `
  "$p3\rtl\posar\posar_addsub.v" "$p3\rtl\posar\posar_mul.v" "$p3\rtl\posar\posar_div.v" `
  "$p3\rtl\posar\posar_pau.v" "$p3\rtl\posar\posar_fma.v" "$p3\rtl\posar\posar_fma_pipe.v" `
  "$p3\rtl\posar\posar_add_pipe.v" "$p3\rtl\posar\posar_quire_param.v" `
  "$p3\rtl\pcmac\posit_cordic_pcmac.v" "$p3\tb\tb_pcmac_verif.v"
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xvlog P-CMAC failed." }
& "$vivBin\xelab.bat" -debug typical tb_pcmac_verif -s sim_p3_pcmac
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xelab P-CMAC failed." }
& "$vivBin\xsim.bat" sim_p3_pcmac -runall
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xsim P-CMAC failed." }
Copy-Item "$p3\sim_work\pcmac_test_results.csv" "$p3\results\pcmac_test_results.csv" -Force

Write-Host "`n[4/5] Compiling & Running FPU-Free P(16,1) SoC Testbenches..." -ForegroundColor Cyan
& "$vivBin\xvlog.bat" -i "$p3\rtl\posar" `
  "$p3\rtl\soc\picorv32.v" "$p3\rtl\soc\soc_ram.v" "$p3\rtl\soc\uart_controller.v" `
  "$p3\rtl\soc\timer.v" "$p3\rtl\soc\gpio.v" "$p3\rtl\soc\i2c_controller.v" `
  "$p3\rtl\soc\sensor_mailbox.v" "$p3\rtl\soc\soc_bus_interconnect.v" "$p3\rtl\soc\flyattitude_soc.v" `
  "$p3\tb\tb_flyattitude_soc.v" "$p3\tb\tb_onecase.v"
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xvlog SoC failed." }
& "$vivBin\xelab.bat" -debug typical tb_flyattitude_soc -s sim_p3_soc
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xelab SoC failed." }
& "$vivBin\xsim.bat" sim_p3_soc -runall
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xsim SoC failed." }

@'
run all
quit
'@ | Set-Content "$p3\sim_work\run_one.tcl"
& "$vivBin\xelab.bat" -debug typical tb_onecase -s sim_p3_onecase
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xelab tb_onecase failed." }
& "$vivBin\xsim.bat" sim_p3_onecase -tclbatch run_one.tcl
if ($LASTEXITCODE -ne 0) { Pop-Location; throw "xsim tb_onecase failed." }
Pop-Location

if ($RunSynth) {
    Write-Host "`n[Optional] Running Vivado Synthesis & Implementation (xc7s50csga324-1)..." -ForegroundColor Yellow
    & "$vivBin\vivado.bat" -mode batch -nojournal -nolog -source "$p3\scripts\run_synth_boolean.tcl"
    if ($LASTEXITCODE -ne 0) { throw "Vivado synthesis/implementation failed." }
}

Write-Host "`n[5/5] Generating Phase-3 Analysis & Error Plots..." -ForegroundColor Cyan
python "$p3\ref\analyze_phase3.py"
if ($LASTEXITCODE -ne 0) { throw "analyze_phase3.py failed." }
