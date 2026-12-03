`timescale 1ns / 1ps

// =============================================================================
// FlyAttitude Phase-3 CubeSat Multi-Sensor Benchmark (tb_onecase, P(16,1), No FPU)
// Reports exact clock cycles and execution time at 100 MHz (10 ns period).
// =============================================================================

module tb_onecase;

    localparam CLK_PERIOD_NS = 10;

    reg        clk;
    reg        rst_n;
    reg        uart_rx;
    wire       uart_tx;
    reg  [7:0] gpio_in;
    wire [7:0] gpio_out;
    tri1       i2c_sda;
    tri1       i2c_scl;

    reg        sens_ext_we;
    reg  [4:0] sens_ext_idx;
    reg [31:0] sens_ext_wdata;

    wire [31:0] nav_status, nav_rx, nav_qw, nav_yaw, nav_rej_cnt;
    wire        pcmac_irq, trap;

    flyattitude_soc #(
        .POSIT_N          (16),
        .POSIT_ES         (1),
        .MEM_WORDS        (4096),
        .MEM_HEX_FILE     ("firmware.hex"),
        .DEFAULT_BAUD_DIV (16'd8)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .uart_rx        (uart_rx),
        .uart_tx        (uart_tx),
        .gpio_in        (gpio_in),
        .gpio_out       (gpio_out),
        .i2c_sda        (i2c_sda),
        .i2c_scl        (i2c_scl),
        .sens_ext_we    (sens_ext_we),
        .sens_ext_idx   (sens_ext_idx),
        .sens_ext_wdata (sens_ext_wdata),
        .nav_status     (nav_status),
        .nav_rx         (nav_rx),
        .nav_qw         (nav_qw),
        .nav_yaw        (nav_yaw),
        .nav_rej_cnt    (nav_rej_cnt),
        .pcmac_irq      (pcmac_irq),
        .trap           (trap)
    );

    wire [31:0] sens_gnss_rx  = dut.u_sensor_mailbox.regs[2];
    wire [31:0] sens_gyro_wy  = dut.u_sensor_mailbox.regs[9];
    wire [31:0] sens_sun_x    = dut.u_sensor_mailbox.regs[11];
    wire [31:0] sens_sun_y    = dut.u_sensor_mailbox.regs[12];
    wire [31:0] sens_att_qy   = dut.u_sensor_mailbox.regs[13];
    wire [31:0] sens_mag_bx   = dut.u_sensor_mailbox.regs[15];
    wire [31:0] sens_mag_by   = dut.u_sensor_mailbox.regs[16];

    wire [31:0] est_rx        = dut.u_sensor_mailbox.regs[18];
    wire [31:0] est_pitch_qy  = dut.u_sensor_mailbox.regs[23];
    wire [31:0] est_yaw_rad   = dut.u_sensor_mailbox.regs[25];
    wire [31:0] est_mag_norm  = dut.u_sensor_mailbox.regs[27];
    wire [31:0] est_sun_rot_x = dut.u_sensor_mailbox.regs[28];
    wire [31:0] est_sun_rot_y = dut.u_sensor_mailbox.regs[29];

    reg [31:0] total_cycles, pcmac_bus_txns;
    reg [31:0] cyc_at_first_pcmac, cyc_at_gnss_done, cyc_at_pitch_done;
    reg [31:0] cyc_at_quire_done, cyc_at_yaw_done, cyc_at_sun_done, cyc_at_lock;
    reg        measuring, seen_pcmac, seen_gnss, seen_pitch, seen_quire, seen_yaw, seen_sun;

    initial clk = 1'b0;
    always #(CLK_PERIOD_NS / 2) clk = ~clk;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            total_cycles <= 0; pcmac_bus_txns <= 0;
            cyc_at_first_pcmac <= 0; cyc_at_gnss_done <= 0; cyc_at_pitch_done <= 0;
            cyc_at_quire_done <= 0; cyc_at_yaw_done <= 0; cyc_at_sun_done <= 0; cyc_at_lock <= 0;
            seen_pcmac <= 0; seen_gnss <= 0; seen_pitch <= 0; seen_quire <= 0;
            seen_yaw <= 0; seen_sun <= 0; measuring <= 1'b1;
        end else if (measuring) begin
            total_cycles <= total_cycles + 32'd1;
            if (dut.pcmac_valid && dut.pcmac_ready) pcmac_bus_txns <= pcmac_bus_txns + 32'd1;
            if (!seen_pcmac && dut.pcmac_valid)      begin seen_pcmac <= 1'b1; cyc_at_first_pcmac <= total_cycles; end
            if (!seen_gnss  && est_rx != 32'd0)      begin seen_gnss  <= 1'b1; cyc_at_gnss_done   <= total_cycles + 1; end
            if (!seen_pitch && est_pitch_qy != 0)    begin seen_pitch <= 1'b1; cyc_at_pitch_done  <= total_cycles + 1; end
            if (!seen_quire && est_mag_norm != 0)    begin seen_quire <= 1'b1; cyc_at_quire_done  <= total_cycles + 1; end
            if (!seen_yaw   && est_yaw_rad != 0)     begin seen_yaw   <= 1'b1; cyc_at_yaw_done    <= total_cycles + 1; end
            if (!seen_sun   && est_sun_rot_y != 0)   begin seen_sun   <= 1'b1; cyc_at_sun_done    <= total_cycles + 1; end
            if (gpio_out == 8'h55) begin
                cyc_at_lock <= total_cycles + 1;
                measuring   <= 1'b0;
            end
        end
    end

    task inject_sensor;
        input [4:0]  idx;
        input [31:0] val;
        begin
            @(posedge clk);
            sens_ext_we    <= 1'b1;
            sens_ext_idx   <= idx;
            sens_ext_wdata <= val;
            @(posedge clk);
            sens_ext_we    <= 1'b0;
        end
    endtask

    integer c_boot, c_gnss, c_pitch, c_quire, c_vec, c_rot, c_total;

    initial begin
        $timeformat(-9, 1, " ns", 8);
        rst_n          = 1'b0;
        uart_rx        = 1'b1;
        gpio_in        = 8'h80;
        sens_ext_we    = 1'b0;
        sens_ext_idx   = 5'd0;
        sens_ext_wdata = 32'd0;

        #80;
        rst_n = 1'b1;

        // P(16,1) CubeSat Multi-Sensor Packet
        inject_sensor(5'd2,  32'h0000_6000); // GNSS_RX  = 4.0 m
        inject_sensor(5'd9,  32'h0000_3000); // GYRO_WY  = 0.5 rad/s
        inject_sensor(5'd11, 32'h0000_4000); // SUN_X    = 1.0
        inject_sensor(5'd12, 32'h0000_0000); // SUN_Y    = 0.0
        inject_sensor(5'd13, 32'h0000_2800); // ATT_QY   = 0.375 rad
        inject_sensor(5'd15, 32'h0000_0000); // MAG_BX   = 0.0
        inject_sensor(5'd16, 32'h0000_4000); // MAG_BY   = 1.0
        inject_sensor(5'd0,  32'h0000_0007); // SENS_FLAGS = valid
        inject_sensor(5'd1,  32'd1);         // SENS_TS    = 1

        wait (gpio_out == 8'h55 || trap == 1'b1);
        repeat (2) @(posedge clk);

        c_boot  = cyc_at_first_pcmac;
        c_gnss  = cyc_at_gnss_done  - cyc_at_first_pcmac;
        c_pitch = cyc_at_pitch_done - cyc_at_gnss_done;
        c_quire = cyc_at_quire_done - cyc_at_pitch_done;
        c_vec   = cyc_at_yaw_done   - cyc_at_quire_done;
        c_rot   = cyc_at_sun_done   - cyc_at_yaw_done;
        c_total = cyc_at_lock;

        $display("============================================================================");
        $display(" TB_ONECASE P(16,1) NO-FPU : CUBESAT TIMING & CYCLE REPORT (%.1f MHz / %0d ns)",
                 1000.0 / CLK_PERIOD_NS, CLK_PERIOD_NS);
        $display("----------------------------------------------------------------------------");
        $display("  Stage                                   | Cycles |  Time (ns)  | Output");
        $display(" -----------------------------------------+--------+-------------+--------------");
        $display("  1. Boot + Mailbox Init & Poll           |  %4d  | %8d ns | nav_loop ready", c_boot, c_boot * CLK_PERIOD_NS);
        $display("  2. GNSS Orbit X Update   (P-CMAC FMA)   |  %4d  | %8d ns | EST_RX  =0x%04h", c_gnss, c_gnss * CLK_PERIOD_NS, est_rx[15:0]);
        $display("  3. IMU Gyro + Pitch Blend (P-CMAC FMA)  |  %4d  | %8d ns | PITCH_QY=0x%04h", c_pitch, c_pitch * CLK_PERIOD_NS, est_pitch_qy[15:0]);
        $display("  4. Mag Norm^2 Check      (256b Quire)   |  %4d  | %8d ns | MAG_NORM=0x%04h", c_quire, c_quire * CLK_PERIOD_NS, est_mag_norm[15:0]);
        $display("  5. Mag Heading Yaw       (CORDIC VEC)   |  %4d  | %8d ns | YAW_RAD =0x%04h", c_vec, c_vec * CLK_PERIOD_NS, est_yaw_rad[15:0]);
        $display("  6. Sun Vec Rotation      (CORDIC ROT)   |  %4d  | %8d ns | SUN_ROT_Y=0x%04h", c_rot, c_rot * CLK_PERIOD_NS, est_sun_rot_y[15:0]);
        $display(" -----------------------------------------+--------+-------------+--------------");
        $display("  TOTAL END-TO-END (Reset Release -> Lock)|  %4d  | %8d ns | %.2f us @ %.1fMHz",
                 c_total, c_total * CLK_PERIOD_NS, (c_total * CLK_PERIOD_NS) / 1000.0, 1000.0 / CLK_PERIOD_NS);
        $display("  P-CMAC MMIO Bus Transfers               : %0d handshakes | trap=%0b | Verdict=%s",
                 pcmac_bus_txns, trap,
                 (est_rx[15:0]===16'h5000 && est_pitch_qy[15:0]===16'h2000 &&
                  est_mag_norm[15:0]===16'h4000 && est_yaw_rad[15:0]===16'h4922 && !trap) ? "PASS" : "FAIL");
        $display("============================================================================");
        $display("[INFO] Paused at %0t. Type `run 100ns` in Tcl Console to advance 100ns.", $time);

        $stop;
    end

endmodule
