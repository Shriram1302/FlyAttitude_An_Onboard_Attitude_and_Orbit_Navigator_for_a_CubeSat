# ============================================================================
# FlyAttitude Phase-2: Vivado Synthesis & Implementation (Boolean Board xc7s50)
# Captures LUT, FF, DSP, BRAM, Hierarchical Breakdown, WNS/WHS & Power Reports
# ============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set proj_xpr   "$root_dir/vivado_project/flyattitude_phase2.xpr"
set rpt_dir    "$root_dir/reports"

file mkdir $rpt_dir

# Always refresh project sources so newly added RTL files are included
source "$script_dir/create_vivado_project.tcl"

# Reset & Launch Synthesis
reset_run synth_1
launch_runs synth_1 -jobs 8
wait_on_run synth_1

if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "Synthesis failed: [get_property STATUS [get_runs synth_1]]"
}

open_run synth_1
report_utilization -file "$rpt_dir/synth_utilization.rpt"
report_utilization -hierarchical -hierarchical_depth 3 -file "$rpt_dir/synth_utilization_hier.rpt"
report_timing_summary -file "$rpt_dir/synth_timing.rpt"

# Launch Implementation (opt, place, route)
launch_runs impl_1 -jobs 8
wait_on_run impl_1

if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "Implementation failed: [get_property STATUS [get_runs impl_1]]"
}

open_run impl_1
report_utilization -file "$rpt_dir/impl_utilization.rpt"
report_utilization -hierarchical -hierarchical_depth 3 -file "$rpt_dir/impl_utilization_hier.rpt"
report_timing_summary -file "$rpt_dir/impl_timing.rpt"
report_power -file "$rpt_dir/impl_power.rpt"
report_clocks -file "$rpt_dir/impl_clocks.rpt"

puts "INFO: Synthesis and Implementation complete. Reports saved to $rpt_dir"
