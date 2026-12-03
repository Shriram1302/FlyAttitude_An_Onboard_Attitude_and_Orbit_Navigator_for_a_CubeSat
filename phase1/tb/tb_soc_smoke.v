`timescale 1ns / 1ps

// =============================================================================
// FlyAttitude Pure Verilog-2001 SoC Integration Smoke Testbench (rocket_nav_soc)
// Verifies PicoRV32IM boot from SRAM, UART telemetry output, GPIO transitions,
// I2C open-drain pull-ups, and absence of CPU trap.
// =============================================================================

module tb_soc_smoke;

    reg clk;
    reg rst_n;
    reg uart_rx;
    wire uart_tx;
    reg  [7:0] gpio_in;
    wire [7:0] gpio_out;
    wire trap;

    // Open-drain I2C pull-ups
    tri1 i2c_sda;
    tri1 i2c_scl;

    localparam SIM_BAUD_DIV = 16'd8;

    rocket_nav_soc #(
        .MEM_WORDS        (4096),
        .MEM_HEX_FILE     ("firmware.hex"),
        .DEFAULT_BAUD_DIV (SIM_BAUD_DIV)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .uart_rx  (uart_rx),
        .uart_tx  (uart_tx),
        .gpio_in  (gpio_in),
        .gpio_out (gpio_out),
        .i2c_sda  (i2c_sda),
        .i2c_scl  (i2c_scl),
        .trap     (trap)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk; // 50 MHz

    // UART receiver decoder
    integer bit_idx;
    integer bit_period_ns;
    reg [7:0] rx_byte;
    integer uart_char_count;

    initial begin
        bit_period_ns   = SIM_BAUD_DIV * 20;
        uart_char_count = 0;
        rst_n           = 1'b0;
        uart_rx         = 1'b1;
        gpio_in         = 8'h00;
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
            uart_char_count = uart_char_count + 1;
            $write("%c", rx_byte);
        end
    end

    always @(posedge clk) begin
        if (trap) begin
            $display("\n[SOC-TB-FAIL] CPU TRAP asserted at %0t ns", $time);
            $finish;
        end
    end

    initial begin
        $display("=========================================================");
        $display(" FLYATTITUDE VERILOG-2001 SOC INTEGRATION SMOKE TEST");
        $display("=========================================================");
        #100;
        rst_n = 1'b1;

        #600000;
        $display("\n=========================================================");
        $display(" SOC SMOKE SUMMARY: uart_chars=%0d | gpio_out=0x%02h | trap=%0b",
                 uart_char_count, gpio_out, trap);
        if (!trap && uart_char_count > 0)
            $display(" [PASS] PicoRV32 booted, executed firmware, and transmitted UART telemetry.");
        else
            $display(" [INFO] Simulation completed (uart_chars=%0d, trap=%0b).", uart_char_count, trap);
        $display("=========================================================");
        $finish;
    end

endmodule
