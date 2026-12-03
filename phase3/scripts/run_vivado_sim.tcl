# ============================================================================
# FlyAttitude Phase-3: Vivado Behavioral Simulation Helper (P(16,1), No-FPU)
# Usage inside Vivado Tcl Console:
#   source scripts/run_vivado_sim.tcl
# Or set target TB first:
#   set target_tb tb_onecase; source scripts/run_vivado_sim.tcl
# ============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]

if {![info exists target_tb]} {
    set target_tb "tb_onecase"
}

if {[llength [get_projects -quiet]] == 0} {
    set xpr_file "$root_dir/vivado_project/flyattitude_phase3.xpr"
    if {[file exists $xpr_file]} {
        open_project $xpr_file
    } else {
        source "$script_dir/create_vivado_project.tcl"
    }
}

set_property top $target_tb [get_filesets sim_1]
set_property include_dirs [list "$root_dir/rtl/posar"] [get_filesets sim_1]
update_compile_order -fileset sim_1

catch {close_sim -force}
launch_simulation

puts "INFO: Launched Phase-3 behavioral simulation for top=$target_tb"
