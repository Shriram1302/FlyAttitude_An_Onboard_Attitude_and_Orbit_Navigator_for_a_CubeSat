# =============================================================================
# Vivado 2018.3 Project Creation Script for FlyAttitude Verification
# Usage: vivado -mode batch -source scripts/create_vivado_project.tcl
#    or: open Vivado GUI -> Tools -> Run Tcl Script -> create_vivado_project.tcl
# =============================================================================

set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set proj_dir   "$root_dir/vivado_proj"
set proj_name  "flyattitude_verif"

create_project $proj_name $proj_dir -part xc7s50csga324-1 -force

# Add RTL sources (POSAR, CORDIC, SoC) - exclude unused legacy PACoGen recursive-LOD files
add_files -fileset sources_1 [glob "$root_dir/rtl/posar/*.v"]
add_files -fileset sources_1 [glob "$root_dir/rtl/posar/*.vh"]
add_files -fileset sources_1 [glob "$root_dir/rtl/cordic/*.v"]
add_files -fileset sources_1 [list \
    "$root_dir/rtl/soc/picorv32.v" \
    "$root_dir/rtl/soc/soc_bus_interconnect.v" \
    "$root_dir/rtl/soc/soc_ram.v" \
    "$root_dir/rtl/soc/uart_controller.v" \
    "$root_dir/rtl/soc/timer.v" \
    "$root_dir/rtl/soc/gpio.v" \
    "$root_dir/rtl/soc/i2c_controller.v" \
    "$root_dir/rtl/soc/fp64_mmio_accel.v" \
    "$root_dir/rtl/soc/double_multiplier.v" \
    "$root_dir/rtl/soc/posit_mac_mmio_accel.v" \
    "$root_dir/rtl/soc/rocket_nav_soc.v" \
]
add_files -fileset sources_1 [list "$root_dir/rtl/soc/firmware.hex"]

# Mark header and hex files appropriately
set_property file_type {Verilog Header} [get_files *posar_defs.vh]
set_property file_type {Memory Initialization Files} [get_files *firmware.hex]

# Add Verilog-2001 testbenches and vector hex files to sim_1
add_files -fileset sim_1 [glob "$root_dir/tb/*.v"]
add_files -fileset sim_1 [glob "$root_dir/vectors/*.hex"]
add_files -fileset sim_1 [list "$root_dir/rtl/soc/firmware.hex"]

# Ensure include directory for posar_defs.vh is set for both synthesis and simulation
set_property include_dirs [list "$root_dir/rtl/posar"] [current_fileset]
set_property include_dirs [list "$root_dir/rtl/posar"] [get_filesets sim_1]

# Set simulation and design tops
set_property top rocket_nav_soc [current_fileset]
set_property top tb_flyattitude_verif [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {all} -objects [get_filesets sim_1]

update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "====================================================================="
puts " Vivado project created: $proj_dir/$proj_name.xpr"
puts " Simulation Top        : tb_flyattitude_verif (337 test cases)"
puts " Alternate Sim Top     : tb_soc_smoke (rocket_nav_soc boot test)"
puts "====================================================================="
close_project
