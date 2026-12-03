`timescale 1ns / 1ps

// =============================================================================
// FlyAttitude Phase-2 Full-System SoC Testbench (Verilog-2001)
// Verifies PicoRV32IM executing CubeSat navigation firmware (firmware.hex)
// with Unified P-CMAC Coprocessor (0x5000_0000) and Sensor Mailbox (0x7000_0000)
// =============================================================================

module tb_flyattitude_soc;

    reg clk;
    reg rst_n;
    reg uart_rx;
    wire uart_tx;
    reg  [7:0] gpio_in;
    wire [7:0] gpio_out;
    tri1 i2c_sda;
    tri1 i2c_scl;

    reg        sens_ext_we;
    reg  [4:0] sens_ext_idx;
    reg [31:0] sens_ext_wdata;

    wire [31:0] nav_status, nav_rx, nav_qw, nav_yaw, nav_rej_cnt;
    wire        pcmac_irq, trap;

    localparam SIM_BAUD_DIV = 16'd8;

    flyattitude_soc #(
        .POSIT_N          (32),
        .POSIT_ES         (2),
        .MEM_WORDS        (4096),
        .MEM_HEX_FILE     ("firmware.hex"),
        .DEFAULT_BAUD_DIV (SIM_BAUD_DIV)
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

    initial clk = 1'b0;
    always #10 clk = ~clk; // 50 MHz

    // UART receiver decoder
    integer bit_idx, bit_period_ns;
    reg [7:0] rx_byte;

    initial begin
        bit_period_ns = SIM_BAUD_DIV * 20;
    end

    always begin
        @(negedge uart_tx);
        #(bit_period_ns / 2);
        if (uart_tx == 1'b0) begin
            for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin
                #bit_period_ns;
                rx_byte[bit_idx] = uart_tx;
            end
            #bit_period_ns;
            $write("%c", rx_byte);
        end
    end

    task inject_reg;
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

    always @(posedge clk) begin
        if (trap) begin
            $display("\n[SOC-FAIL] CPU TRAP detected at %0t ns!", $time);
            $finish;
        end
    end

    integer pass_cnt, fail_cnt;

    initial begin
        rst_n          = 1'b0;
        uart_rx        = 1'b1;
        gpio_in        = 8'h00;
        sens_ext_we    = 1'b0;
        sens_ext_idx   = 5'd0;
        sens_ext_wdata = 32'd0;
        pass_cnt       = 0;
        fail_cnt       = 0;

        $display("============================================================================");
        $display(" FLYATTITUDE PHASE-2 FULL SOC VERIFICATION (PicoRV32 + P-CMAC + NAV FW)");
        $display("============================================================================");

        #100;
        rst_n = 1'b1;

        // Wait for Cycle 1 Mission Lock (gpio_out == 0x55) or Error (0xEE)
        wait (gpio_out == 8'h55 || gpio_out == 8'hEE);
        #2000;

        if (gpio_out == 8'h55 && nav_rx == 32'h4000_0000) begin
            $display("\n[SOC-CHECK 1 PASS] Boot self-tests + Cycle 1 Nav Update OK (EST_RX=0x%08h, YAW=0x%08h)",
                     nav_rx, nav_yaw);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("\n[SOC-CHECK 1 FAIL] gpio=0x%02h EST_RX=0x%08h", gpio_out, nav_rx);
            fail_cnt = fail_cnt + 1;
        end

        // Cycle 2: Inject valid GNSS_RX=4.0 (0x5000_0000), MAG=(0.0, 1.0) -> expect EST_RX=2.5 (0x4A00_0000), YAW=pi/2 (0x4490_FDAA)
        inject_reg(5'd2,  32'h5000_0000); // GNSS_RX = 4.0
        inject_reg(5'd15, 32'h0000_0000); // MAG_BX = 0.0
        inject_reg(5'd16, 32'h4000_0000); // MAG_BY = 1.0
        inject_reg(5'd0,  32'h0000_0007); // valid flags
        inject_reg(5'd1,  32'd2);         // TS = 2

        wait (nav_status[7:4] == 4'd2);
        #500;
        if (nav_rx == 32'h4A00_0000 && nav_yaw == 32'h4490_FDAA && nav_status[1:0] == 2'b01) begin
            $display("[SOC-CHECK 2 PASS] Cycle 2 State Correction OK (EST_RX=0x%08h [2.5], YAW=0x%08h [pi/2])",
                     nav_rx, nav_yaw);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("[SOC-CHECK 2 FAIL] status=0x%08h EST_RX=0x%08h YAW=0x%08h", nav_status, nav_rx, nav_yaw);
            fail_cnt = fail_cnt + 1;
        end

        // Cycle 3: Inject faulty stale GNSS sample (FLAGS=0x08 stale, GNSS_RX=0x60000000 [16.0], TS=3)
        // Expect EST_REJ_CNT==1, degraded_mode=1 (status[1]==1), EST_RX UNCHANGED (0x4A000000)
        inject_reg(5'd2, 32'h6000_0000); // bad GNSS_RX = 16.0
        inject_reg(5'd0, 32'h0000_0008); // stale flag set!
        inject_reg(5'd1, 32'd3);         // TS = 3

        wait (nav_status[7:4] == 4'd3);
        #500;
        if (nav_rej_cnt == 32'd1 && nav_status[1] == 1'b1 && nav_rx == 32'h4A00_0000) begin
            $display("[SOC-CHECK 3 PASS] Cycle 3 Fault Rejection OK (rej_cnt=%0d, degraded=%0b, EST_RX preserved=0x%08h)",
                     nav_rej_cnt, nav_status[1], nav_rx);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("[SOC-CHECK 3 FAIL] rej_cnt=%0d status=0x%08h EST_RX=0x%08h", nav_rej_cnt, nav_status, nav_rx);
            fail_cnt = fail_cnt + 1;
        end

        $display("============================================================================");
        $display(" PHASE-2 SOC VERIFICATION SUMMARY: %0d PASS / %0d FAIL (trap=%0b)",
                 pass_cnt, fail_cnt, trap);
        $display("============================================================================");
        $finish;
    end

    // Safety timeout
    initial begin
        #3000000;
        $display("\n[SOC-TIMEOUT] Simulation exceeded 3 ms");
        $finish;
    end

endmodule
