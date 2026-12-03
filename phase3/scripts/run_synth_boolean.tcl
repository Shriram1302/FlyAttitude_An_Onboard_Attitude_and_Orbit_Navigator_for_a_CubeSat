# ============================================================================
# FlyAttitude Phase-3: Vivado Synthesis & Implementation (Boolean xc7s50)
# Captures Utilization, Hierarchical Utilization, Timing, Power & DRC Reports.
# Falls back to Non-Project flow if vivado_project is open in Vivado GUI.
# ============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set rpt_dir    "$root_dir/reports"

file mkdir $rpt_dir

if {[catch {source "$script_dir/create_vivado_project.tcl"} proj_err]} {
    puts "WARN: vivado_project is locked ($proj_err). Running Non-Project Synth/Impl flow..."

    set posar_srcs [glob -nocomplain "$root_dir/rtl/posar/*.v"]
    set pcmac_srcs [glob -nocomplain "$root_dir/rtl/pcmac/*.v"]
    set soc_srcs   [glob -nocomplain "$root_dir/rtl/soc/*.v"]

    read_verilog [concat $posar_srcs $pcmac_srcs $soc_srcs]
    read_mem [list "$root_dir/rtl/soc/firmware.hex"]
    read_xdc [list "$root_dir/constrs/boolean_board.xdc"]

    synth_design -top soc_top_boolean -part xc7s50csga324-1 \
        -include_dirs [list "$root_dir/rtl/posar" "$root_dir/rtl/soc"]

    report_utilization -file "$rpt_dir/synth_utilization.rpt"
    report_utilization -hierarchical -hierarchical_depth 3 -file "$rpt_dir/synth_utilization_hier.rpt"
    report_timing_summary -file "$rpt_dir/synth_timing.rpt"

    opt_design
    power_opt_design
    place_design
    phys_opt_design
    route_design

    report_utilization -file "$rpt_dir/impl_utilization.rpt"
    report_utilization -hierarchical -hierarchical_depth 3 -file "$rpt_dir/impl_utilization_hier.rpt"
    report_timing_summary -file "$rpt_dir/impl_timing.rpt"
    report_power -file "$rpt_dir/impl_power.rpt"
    report_clocks -file "$rpt_dir/impl_clocks.rpt"
    report_drc -file "$rpt_dir/impl_drc.rpt"
    report_methodology -file "$rpt_dir/impl_methodology.rpt"
} else {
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

    set_property STEPS.POWER_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]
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
    report_drc -file "$rpt_dir/impl_drc.rpt"
    report_methodology -file "$rpt_dir/impl_methodology.rpt"
}

puts "INFO: Phase-3 Synthesis, Implementation, and DRC complete. Reports saved to $rpt_dir"
