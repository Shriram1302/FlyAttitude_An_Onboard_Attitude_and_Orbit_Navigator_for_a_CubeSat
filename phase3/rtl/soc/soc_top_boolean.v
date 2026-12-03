`timescale 1ns / 1ps

// ============================================================================
// RealDigital Boolean Board (xc7s50csga324-1) Top Wrapper for FlyAttitude SoC
// Uses direct 100 MHz onboard oscillator through IBUF + BUFG (no MMCM),
// saving 106 mW MMCM dynamic power while closing 100 MHz timing cleanly.
// ============================================================================

module soc_top_boolean #(
    parameter        POSIT_N       = 16,
    parameter        POSIT_ES      = 1,
    parameter [15:0] UART_BAUD_DIV = 16'd868 // 100 MHz / 115200 baud
) (
    input  wire        clk_100m,
    input  wire [ 3:0] btn,
    input  wire [15:0] sw,
    output wire [15:0] led,
    input  wire        uart_rx,
    output wire        uart_tx,
    inout  wire        i2c_sda,
    inout  wire        i2c_scl
);

    wire clk_100m_ibuf;
    IBUF u_ibuf_clk100m (
        .I(clk_100m),
        .O(clk_100m_ibuf)
    );

    wire clk_sys;
    BUFG u_bufg_clk100 (
        .I(clk_100m_ibuf),
        .O(clk_sys)
    );

    // Active-high btn[0] reset -> active-low synchronous reset (BRAM DRC REQP-1839 safe)
    reg [2:0] rst_sync = 3'b000;
    always @(posedge clk_sys) begin
        if (btn[0]) rst_sync <= 3'b000;
        else        rst_sync <= {rst_sync[1:0], 1'b1};
    end
    wire rst_n = rst_sync[2];

    wire [7:0]  gpio_out;
    wire [31:0] nav_status, nav_rx, nav_qw, nav_yaw, nav_rej_cnt;
    wire        pcmac_irq, trap;

    flyattitude_soc #(
        .POSIT_N          (POSIT_N),
        .POSIT_ES         (POSIT_ES),
        .MEM_WORDS        (4096),
        .MEM_HEX_FILE     ("firmware.hex"),
        .DEFAULT_BAUD_DIV (UART_BAUD_DIV)
    ) u_soc (
        .clk            (clk_sys),
        .rst_n          (rst_n),
        .uart_rx        (uart_rx),
        .uart_tx        (uart_tx),
        .gpio_in        (sw[7:0]),
        .gpio_out       (gpio_out),
        .i2c_sda        (i2c_sda),
        .i2c_scl        (i2c_scl),
        .sens_ext_we    (1'b0),
        .sens_ext_idx   (5'd0),
        .sens_ext_wdata (32'd0),
        .nav_status     (nav_status),
        .nav_rx         (nav_rx),
        .nav_qw         (nav_qw),
        .nav_yaw        (nav_yaw),
        .nav_rej_cnt    (nav_rej_cnt),
        .pcmac_irq      (pcmac_irq),
        .trap           (trap)
    );

    assign led[7:0]   = gpio_out;
    assign led[13:8]  = nav_status[5:0];
    assign led[14]    = pcmac_irq;
    assign led[15]    = trap;

endmodule
