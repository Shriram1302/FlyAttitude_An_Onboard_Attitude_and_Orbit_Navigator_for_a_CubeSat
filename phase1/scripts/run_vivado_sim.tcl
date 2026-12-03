# =============================================================================
# Vivado Batch Simulation Script for FlyAttitude Verification
# Usage: vivado -mode batch -source scripts/run_vivado_sim.tcl
# =============================================================================

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set proj_file  "$root_dir/vivado_proj/flyattitude_verif.xpr"

if {![file exists $proj_file]} {
    source "$script_dir/create_vivado_project.tcl"
}

open_project $proj_file
# Ensure pure Verilog-2001 testbenches are synced if project already existed
catch {remove_files -fileset sim_1 [get_files -of_objects [get_filesets sim_1] *.sv]}
add_files -norecurse -fileset sim_1 [glob "$root_dir/tb/*.v"]
set_property top tb_flyattitude_verif [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_1]
update_compile_order -fileset sim_1

launch_simulation

set sim_csv "$root_dir/vivado_proj/flyattitude_verif.sim/sim_1/behav/xsim/rtl_test_results.csv"
if {[file exists $sim_csv]} {
    file copy -force $sim_csv "$root_dir/results/rtl_test_results.csv"
    puts "Copied simulation CSV to $root_dir/results/rtl_test_results.csv"
}

close_sim -force
close_project
