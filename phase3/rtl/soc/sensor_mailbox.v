`timescale 1ns/1ps

// ============================================================================
// Simulated CubeSat Sensor Stream & State Telemetry MMIO Mailbox (0x7000_0000)
// Allows testbench / external bridge to supply timestamped GNSS, IMU,
// Magnetometer, and Attitude-Reference packets (in P(32,2)) and inspect
// PicoRV32's estimated state, validity flags, and fault rejection counters.
// ============================================================================

module sensor_mailbox (
    input  wire        clk,
    input  wire        rst_n,

    // PicoRV32 MMIO Slave Interface
    input  wire        mem_valid,
    input  wire        mem_instr,
    output reg         mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [ 3:0] mem_wstrb,
    output reg  [31:0] mem_rdata,

    // Testbench / External Sensor Injection Port (active when ext_we=1)
    input  wire        ext_we,
    input  wire [ 4:0] ext_reg_idx,
    input  wire [31:0] ext_wdata,

    // Observable Navigation State Outputs
    output wire [31:0] est_status_out,
    output wire [31:0] est_rx_out,
    output wire [31:0] est_qw_out,
    output wire [31:0] est_yaw_out,
    output wire [31:0] rej_cnt_out
);

    // 32 x 32-bit mailbox registers
    //  0..16  : Sensor inputs (written by TB or SPI/I2C bridge)
    // 17..31  : Estimator outputs (written by PicoRV32 firmware)
    //   0: SENS_FLAGS   ([0]=gnss_valid, [1]=gyro_valid, [2]=att_valid, [3]=stale)
    //   1: SENS_TS      (timestamp)
    //   2: GNSS_RX, 3: GNSS_RY, 4: GNSS_RZ
    //   5: GNSS_VX, 6: GNSS_VY, 7: GNSS_VZ
    //   8: GYRO_WX, 9: GYRO_WY, 10: GYRO_WZ
    //  11: ATT_QW, 12: ATT_QX, 13: ATT_QY, 14: ATT_QZ
    //  15: MAG_BX, 16: MAG_BY
    //  17: EST_STATUS  ([0]=valid, [1]=degraded, [2]=coproc_err, [7:4]=update_seq)
    //  18: EST_RX, 19: EST_RY, 20: EST_RZ
    //  21: EST_QW, 22: EST_QX, 23: EST_QY, 24: EST_QZ
    //  25: EST_YAW_RAD (from P-CMAC CORDIC vectoring)
    //  26: EST_REJ_CNT (rejected stale/invalid sensor count)
    //  27: EST_DOT_RES (P-CMAC Quire/FMA check result)
    //  28: EST_ROT_X   (P-CMAC CORDIC rotation X result)
    //  29: EST_ROT_Y   (P-CMAC CORDIC rotation Y result)
    reg [31:0] regs [0:31];

    integer k;
    wire [4:0] reg_idx = mem_addr[6:2];

    assign est_status_out = regs[17];
    assign est_rx_out     = regs[18];
    assign est_qw_out     = regs[21];
    assign est_yaw_out    = regs[25];
    assign rej_cnt_out    = regs[26];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            mem_rdata <= 32'd0;
            for (k = 0; k < 32; k = k + 1) regs[k] <= 32'd0;
            // Default valid nominal packet on reset for standalone boot (P(16,1) format)
            regs[0]  <= 32'h0000_0007; // gnss_valid | gyro_valid | att_valid
            regs[1]  <= 32'd1;         // ts = 1
            regs[2]  <= 32'h0000_5000; // GNSS_RX = 2.0
            regs[3]  <= 32'h0000_4000; // GNSS_RY = 1.0
            regs[4]  <= 32'h0000_3000; // GNSS_RZ = 0.5
            regs[11] <= 32'h0000_4000; // ATT_QW / SUN_X = 1.0
            regs[15] <= 32'h0000_4000; // MAG_BX  = 1.0
            regs[16] <= 32'h0000_4000; // MAG_BY  = 1.0 (45 deg)
        end else begin
            mem_ready <= 1'b0;

            if (ext_we) begin
                regs[ext_reg_idx] <= ext_wdata;
            end

            if (mem_valid && !mem_ready) begin
                if (|mem_wstrb) begin
                    if (mem_wstrb[0]) regs[reg_idx][ 7: 0] <= mem_wdata[ 7: 0];
                    if (mem_wstrb[1]) regs[reg_idx][15: 8] <= mem_wdata[15: 8];
                    if (mem_wstrb[2]) regs[reg_idx][23:16] <= mem_wdata[23:16];
                    if (mem_wstrb[3]) regs[reg_idx][31:24] <= mem_wdata[31:24];
                    mem_ready <= 1'b1;
                end else begin
                    mem_rdata <= regs[reg_idx];
                    mem_ready <= 1'b1;
                end
            end
        end
    end

endmodule
