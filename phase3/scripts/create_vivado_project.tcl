# ============================================================================
# FlyAttitude Phase-3: Create Vivado 2018.3 Project (P(16,1), FPU-Free)
# Target: RealDigital Boolean Board (xc7s50csga324-1)
# ============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set proj_dir   "$root_dir/vivado_project"
set proj_name  "flyattitude_phase3"

file mkdir $proj_dir
file mkdir "$root_dir/reports"
file mkdir "$root_dir/results"

create_project -force $proj_name $proj_dir -part xc7s50csga324-1

set posar_srcs [glob -nocomplain "$root_dir/rtl/posar/*.v"]
set posar_hdrs [glob -nocomplain "$root_dir/rtl/posar/*.vh"]
set pcmac_srcs [glob -nocomplain "$root_dir/rtl/pcmac/*.v"]
set soc_srcs   [glob -nocomplain "$root_dir/rtl/soc/*.v"]

add_files -fileset sources_1 -norecurse $posar_srcs
add_files -fileset sources_1 -norecurse $posar_hdrs
add_files -fileset sources_1 -norecurse $pcmac_srcs
add_files -fileset sources_1 -norecurse $soc_srcs
add_files -fileset sources_1 -norecurse [list "$root_dir/rtl/soc/firmware.hex"]

set_property include_dirs [list "$root_dir/rtl/posar"] [get_filesets sources_1]
set_property top soc_top_boolean [get_filesets sources_1]

add_files -fileset constrs_1 -norecurse [list "$root_dir/constrs/boolean_board.xdc"]

set tb_srcs  [glob -nocomplain "$root_dir/tb/*.v"]
set vec_srcs [glob -nocomplain "$root_dir/vectors/*.hex"]
add_files -fileset sim_1 -norecurse $tb_srcs
add_files -fileset sim_1 -norecurse $vec_srcs
add_files -fileset sim_1 -norecurse [list "$root_dir/rtl/soc/firmware.hex"]

set_property include_dirs [list "$root_dir/rtl/posar"] [get_filesets sim_1]
set_property top tb_pcmac_verif [get_filesets sim_1]
set_property xsim.simulate.runtime {all} [get_filesets sim_1]

update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "INFO: Vivado project $proj_name created at $proj_dir (P(16,1), No-FPU, xc7s50csga324-1)"
