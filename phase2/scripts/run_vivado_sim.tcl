# ============================================================================
# FlyAttitude Phase-2: Run Vivado GUI/Batch Behavioral Simulations
# Usage:
#   vivado -mode batch -source scripts/run_vivado_sim.tcl
# ============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set proj_xpr   "$root_dir/vivado_project/flyattitude_phase2.xpr"

source "$script_dir/create_vivado_project.tcl"

# 1. Run Unit + P-CMAC Coprocessor TB (254 cases)
set_property top tb_pcmac_verif [get_filesets sim_1]
set_property xsim.simulate.runtime {all} [get_filesets sim_1]
update_compile_order -fileset sim_1
launch_simulation
close_sim -force

# Copy CSV into results/
set sim_behav_dir "$root_dir/vivado_project/flyattitude_phase2.sim/sim_1/behav/xsim"
if {[file exists "$sim_behav_dir/pcmac_test_results.csv"]} {
    file copy -force "$sim_behav_dir/pcmac_test_results.csv" "$root_dir/results/pcmac_test_results.csv"
}

# 2. Run Full PicoRV32 + P-CMAC SoC TB
set_property top tb_flyattitude_soc [get_filesets sim_1]
set_property xsim.simulate.runtime {all} [get_filesets sim_1]
update_compile_order -fileset sim_1
launch_simulation
close_sim -force

puts "INFO: Both Vivado xsim simulations completed."
