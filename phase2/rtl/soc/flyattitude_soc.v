`timescale 1ns / 1ps

// ============================================================================
// FlyAttitude Phase-2 CubeSat Navigation SoC (flyattitude_soc)
// Integrates:
//   - PicoRV32 (RV32IM) CPU
//   - Unified Posit FMA-CORDIC Coprocessor (P-CMAC, parameterized P(32,2)/P(16,1))
//   - 16 KB On-Chip SRAM
//   - Telemetry UART, 64-bit Mission Timer, GPIO, I2C, FP64 Multiplier
//   - CubeSat Sensor Stream & State Telemetry MMIO Mailbox
// ============================================================================

module flyattitude_soc #(
    parameter POSIT_N          = 32,
    parameter POSIT_ES         = 2,
    parameter MEM_WORDS        = 4096,
    parameter MEM_HEX_FILE     = "firmware.hex",
    parameter DEFAULT_BAUD_DIV = 16'd434
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        uart_rx,
    output wire        uart_tx,

    input  wire [ 7:0] gpio_in,
    output wire [ 7:0] gpio_out,

    inout  wire        i2c_sda,
    inout  wire        i2c_scl,

    // External sensor injection port (for simulation / HIL)
    input  wire        sens_ext_we,
    input  wire [ 4:0] sens_ext_idx,
    input  wire [31:0] sens_ext_wdata,

    // Observable navigation outputs
    output wire [31:0] nav_status,
    output wire [31:0] nav_rx,
    output wire [31:0] nav_qw,
    output wire [31:0] nav_yaw,
    output wire [31:0] nav_rej_cnt,
    output wire        pcmac_irq,
    output wire        trap
);

    wire        cpu_mem_valid, cpu_mem_instr, cpu_mem_ready;
    wire [31:0] cpu_mem_addr, cpu_mem_wdata, cpu_mem_rdata;
    wire [ 3:0] cpu_mem_wstrb;

    wire        ram_valid,   ram_ready;   wire [31:0] ram_addr,   ram_wdata,   ram_rdata;   wire [3:0] ram_wstrb;
    wire        uart_valid,  uart_ready;  wire [31:0] uart_addr,  uart_wdata,  uart_rdata;  wire [3:0] uart_wstrb;
    wire        fpu_valid,   fpu_ready;   wire [31:0] fpu_addr,   fpu_wdata,   fpu_rdata;   wire [3:0] fpu_wstrb;
    wire        timer_valid, timer_ready; wire [31:0] timer_addr, timer_wdata, timer_rdata; wire [3:0] timer_wstrb;
    wire        gpio_valid,  gpio_ready;  wire [31:0] gpio_addr,  gpio_wdata,  gpio_rdata;  wire [3:0] gpio_wstrb;
    wire        pcmac_valid, pcmac_ready; wire [31:0] pcmac_addr, pcmac_wdata, pcmac_rdata; wire [3:0] pcmac_wstrb;
    wire        i2c_valid,   i2c_ready;   wire [31:0] i2c_addr,   i2c_wdata,   i2c_rdata;   wire [3:0] i2c_wstrb;
    wire        sens_valid,  sens_ready;  wire [31:0] sens_addr,  sens_wdata,  sens_rdata;  wire [3:0] sens_wstrb;

    wire        timer_tick_irq;

    picorv32 #(
        .ENABLE_COUNTERS     (1'b1),
        .ENABLE_COUNTERS64   (1'b1),
        .ENABLE_REGS_16_31   (1'b1),
        .ENABLE_REGS_DUALPORT(1'b1),
        .LATCHED_MEM_RDATA   (1'b0),
        .TWO_STAGE_SHIFT     (1'b1),
        .BARREL_SHIFTER      (1'b1),
        .TWO_CYCLE_COMPARE   (1'b0),
        .TWO_CYCLE_ALU       (1'b0),
        .COMPRESSED_ISA      (1'b0),
        .CATCH_MISALIGN      (1'b1),
        .CATCH_ILLINSN       (1'b1),
        .ENABLE_PCPI         (1'b0),
        .ENABLE_MUL          (1'b1),
        .ENABLE_FAST_MUL     (1'b1),
        .ENABLE_DIV          (1'b1),
        .ENABLE_IRQ          (1'b0),
        .ENABLE_TRACE        (1'b0),
        .PROGADDR_RESET      (32'h0000_0000),
        .STACKADDR           (32'h0000_3FFC)
    ) u_picorv32 (
        .clk         (clk),
        .resetn      (rst_n),
        .trap        (trap),
        .mem_valid   (cpu_mem_valid),
        .mem_instr   (cpu_mem_instr),
        .mem_ready   (cpu_mem_ready),
        .mem_addr    (cpu_mem_addr),
        .mem_wdata   (cpu_mem_wdata),
        .mem_wstrb   (cpu_mem_wstrb),
        .mem_rdata   (cpu_mem_rdata),
        .mem_la_read (), .mem_la_write(), .mem_la_addr(), .mem_la_wdata(), .mem_la_wstrb(),
        .pcpi_valid  (), .pcpi_insn(), .pcpi_rs1(), .pcpi_rs2(),
        .pcpi_wr     (1'b0), .pcpi_rd(32'd0), .pcpi_wait(1'b0), .pcpi_ready(1'b0),
        .irq         (32'd0), .eoi(), .trace_valid(), .trace_data()
    );

    soc_bus_interconnect u_interconnect (
        .clk           (clk),
        .rst_n         (rst_n),
        .cpu_mem_valid (cpu_mem_valid), .cpu_mem_instr(cpu_mem_instr), .cpu_mem_ready(cpu_mem_ready),
        .cpu_mem_addr  (cpu_mem_addr),  .cpu_mem_wdata(cpu_mem_wdata), .cpu_mem_wstrb(cpu_mem_wstrb), .cpu_mem_rdata(cpu_mem_rdata),
        .ram_valid     (ram_valid),   .ram_ready(ram_ready),     .ram_addr(ram_addr),     .ram_wdata(ram_wdata),     .ram_wstrb(ram_wstrb),     .ram_rdata(ram_rdata),
        .uart_valid    (uart_valid),  .uart_ready(uart_ready),   .uart_addr(uart_addr),   .uart_wdata(uart_wdata),   .uart_wstrb(uart_wstrb),   .uart_rdata(uart_rdata),
        .fpu_valid     (fpu_valid),   .fpu_ready(fpu_ready),     .fpu_addr(fpu_addr),     .fpu_wdata(fpu_wdata),     .fpu_wstrb(fpu_wstrb),     .fpu_rdata(fpu_rdata),
        .timer_valid   (timer_valid), .timer_ready(timer_ready), .timer_addr(timer_addr), .timer_wdata(timer_wdata), .timer_wstrb(timer_wstrb), .timer_rdata(timer_rdata),
        .gpio_valid    (gpio_valid),  .gpio_ready(gpio_ready),   .gpio_addr(gpio_addr),   .gpio_wdata(gpio_wdata),   .gpio_wstrb(gpio_wstrb),   .gpio_rdata(gpio_rdata),
        .pcmac_valid   (pcmac_valid), .pcmac_ready(pcmac_ready), .pcmac_addr(pcmac_addr), .pcmac_wdata(pcmac_wdata), .pcmac_wstrb(pcmac_wstrb), .pcmac_rdata(pcmac_rdata),
        .i2c_valid     (i2c_valid),   .i2c_ready(i2c_ready),     .i2c_addr(i2c_addr),     .i2c_wdata(i2c_wdata),     .i2c_wstrb(i2c_wstrb),     .i2c_rdata(i2c_rdata),
        .sens_valid    (sens_valid),  .sens_ready(sens_ready),   .sens_addr(sens_addr),   .sens_wdata(sens_wdata),   .sens_wstrb(sens_wstrb),   .sens_rdata(sens_rdata)
    );

    soc_ram #(.WORDS(MEM_WORDS), .INIT_FILE(MEM_HEX_FILE)) u_ram (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(ram_valid), .mem_instr(cpu_mem_instr), .mem_ready(ram_ready),
        .mem_addr(ram_addr), .mem_wdata(ram_wdata), .mem_wstrb(ram_wstrb), .mem_rdata(ram_rdata)
    );

    uart_controller #(.DEFAULT_BAUD_DIV(DEFAULT_BAUD_DIV)) u_uart (
        .clk(clk), .rst_n(rst_n), .uart_rx(uart_rx), .uart_tx(uart_tx),
        .mem_valid(uart_valid), .mem_instr(cpu_mem_instr), .mem_ready(uart_ready),
        .mem_addr(uart_addr), .mem_wdata(uart_wdata), .mem_wstrb(uart_wstrb), .mem_rdata(uart_rdata)
    );

    fp64_mmio_accel u_fp64_accel (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(fpu_valid), .mem_instr(cpu_mem_instr), .mem_ready(fpu_ready),
        .mem_addr(fpu_addr), .mem_wdata(fpu_wdata), .mem_wstrb(fpu_wstrb), .mem_rdata(fpu_rdata)
    );

    posit_cordic_pcmac #(.N(POSIT_N), .ES(POSIT_ES)) u_pcmac (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(pcmac_valid), .mem_instr(cpu_mem_instr), .mem_ready(pcmac_ready),
        .mem_addr(pcmac_addr), .mem_wdata(pcmac_wdata), .mem_wstrb(pcmac_wstrb), .mem_rdata(pcmac_rdata),
        .irq(pcmac_irq)
    );

    timer u_timer (
        .clk(clk), .rst_n(rst_n), .tick_irq(timer_tick_irq),
        .mem_valid(timer_valid), .mem_instr(cpu_mem_instr), .mem_ready(timer_ready),
        .mem_addr(timer_addr), .mem_wdata(timer_wdata), .mem_wstrb(timer_wstrb), .mem_rdata(timer_rdata)
    );

    gpio u_gpio (
        .clk(clk), .rst_n(rst_n), .gpio_out(gpio_out), .gpio_in(gpio_in),
        .mem_valid(gpio_valid), .mem_instr(cpu_mem_instr), .mem_ready(gpio_ready),
        .mem_addr(gpio_addr), .mem_wdata(gpio_wdata), .mem_wstrb(gpio_wstrb), .mem_rdata(gpio_rdata)
    );

    i2c_controller u_i2c (
        .clk(clk), .rst_n(rst_n), .i2c_sda(i2c_sda), .i2c_scl(i2c_scl),
        .mem_valid(i2c_valid), .mem_instr(cpu_mem_instr), .mem_ready(i2c_ready),
        .mem_addr(i2c_addr), .mem_wdata(i2c_wdata), .mem_wstrb(i2c_wstrb), .mem_rdata(i2c_rdata)
    );

    sensor_mailbox u_sensor_mailbox (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(sens_valid), .mem_instr(cpu_mem_instr), .mem_ready(sens_ready),
        .mem_addr(sens_addr), .mem_wdata(sens_wdata), .mem_wstrb(sens_wstrb), .mem_rdata(sens_rdata),
        .ext_we(sens_ext_we), .ext_reg_idx(sens_ext_idx), .ext_wdata(sens_ext_wdata),
        .est_status_out(nav_status), .est_rx_out(nav_rx), .est_qw_out(nav_qw),
        .est_yaw_out(nav_yaw), .rej_cnt_out(nav_rej_cnt)
    );

endmodule
