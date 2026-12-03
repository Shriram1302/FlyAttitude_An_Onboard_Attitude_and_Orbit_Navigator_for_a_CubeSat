run all
puts "TCL_PAUSE_TIME = [current_time]"
puts "BEFORE_100NS: rst_n=[get_value rst_n] gpio_in=[get_value gpio_in] est_rx=[get_value est_rx] est_pitch_qy=[get_value est_pitch_qy] est_yaw_rad=[get_value est_yaw_rad] est_mag_norm=[get_value est_mag_norm] gpio_out=[get_value gpio_out]"
run 100ns
puts "TCL_CONT_TIME  = [current_time]"
puts "AFTER_100NS : rst_n=[get_value rst_n] gpio_in=[get_value gpio_in] est_rx=[get_value est_rx] est_pitch_qy=[get_value est_pitch_qy] est_yaw_rad=[get_value est_yaw_rad] est_mag_norm=[get_value est_mag_norm] gpio_out=[get_value gpio_out]"
quit
