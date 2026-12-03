`timescale 1ns / 1ps

module fp64_mmio_accel (
    input  wire        clk,
    input  wire        rst_n,

    // MMIO Slave Interface
    input  wire        mem_valid,
    input  wire        mem_instr,
    output reg         mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [ 3:0] mem_wstrb,
    output reg  [31:0] mem_rdata
);

    reg [31:0] reg_op_a_lo, reg_op_a_hi;
    reg [31:0] reg_op_b_lo, reg_op_b_hi;
    reg [31:0] reg_res_lo, reg_res_hi;
    reg        busy, done;
    
    reg        fpu_start;

    wire [63:0] fpu_a = {reg_op_a_hi, reg_op_a_lo};
    wire [63:0] fpu_b = {reg_op_b_hi, reg_op_b_lo};
    wire [63:0] fpu_z;
    
    reg  a_stb, b_stb, z_ack;
    wire a_ack, b_ack, z_stb;

    double_multiplier u_mult (
        .clk(clk),
        .rst(~rst_n),
        .input_a(fpu_a),
        .input_a_stb(a_stb),
        .input_a_ack(a_ack),
        .input_b(fpu_b),
        .input_b_stb(b_stb),
        .input_b_ack(b_ack),
        .output_z(fpu_z),
        .output_z_stb(z_stb),
        .output_z_ack(z_ack)
    );

    // State machine for FPU control
    reg [2:0] state;
    localparam S_IDLE = 3'd0;
    localparam S_WAIT_ACK = 3'd1;
    localparam S_WAIT_RES = 3'd2;
    localparam S_DONE = 3'd3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            a_stb <= 1'b0;
            b_stb <= 1'b0;
            z_ack <= 1'b0;
            busy <= 1'b0;
            done <= 1'b0;
            reg_res_lo <= 32'd0;
            reg_res_hi <= 32'd0;
        end else begin
            case (state)
                S_IDLE: begin
                    z_ack <= 1'b0;
                    if (fpu_start) begin
                        a_stb <= 1'b1;
                        b_stb <= 1'b1;
                        busy <= 1'b1;
                        done <= 1'b0;
                        state <= S_WAIT_ACK;
                    end
                end
                S_WAIT_ACK: begin
                    if (a_ack && a_stb) a_stb <= 1'b0;
                    if (b_ack && b_stb) b_stb <= 1'b0;
                    if (!a_stb && !b_stb && !fpu_start) begin
                        state <= S_WAIT_RES;
                    end
                end
                S_WAIT_RES: begin
                    if (z_stb) begin
                        reg_res_lo <= fpu_z[31:0];
                        reg_res_hi <= fpu_z[63:32];
                        z_ack <= 1'b1;
                        state <= S_DONE;
                    end
                end
                S_DONE: begin
                    z_ack <= 1'b0;
                    busy <= 1'b0;
                    done <= 1'b1;
                    state <= S_IDLE;
                end
            endcase
        end
    end

    wire [3:0] reg_addr = mem_addr[5:2];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            mem_rdata <= 32'd0;
            reg_op_a_lo <= 32'd0;
            reg_op_a_hi <= 32'd0;
            reg_op_b_lo <= 32'd0;
            reg_op_b_hi <= 32'd0;
            fpu_start <= 1'b0;
        end else begin
            fpu_start <= 1'b0;
            mem_ready <= 1'b0;

            if (mem_valid && !mem_ready) begin
                if (|mem_wstrb) begin
                    case (reg_addr)
                        4'h0: begin // 0x00 OPA_LO
                            if (mem_wstrb[0]) reg_op_a_lo[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_a_lo[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_a_lo[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_a_lo[31:24] <= mem_wdata[31:24];
                        end
                        4'h1: begin // 0x04 OPA_HI
                            if (mem_wstrb[0]) reg_op_a_hi[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_a_hi[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_a_hi[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_a_hi[31:24] <= mem_wdata[31:24];
                        end
                        4'h2: begin // 0x08 OPB_LO
                            if (mem_wstrb[0]) reg_op_b_lo[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_b_lo[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_b_lo[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_b_lo[31:24] <= mem_wdata[31:24];
                        end
                        4'h3: begin // 0x0C OPB_HI
                            if (mem_wstrb[0]) reg_op_b_hi[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_b_hi[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_b_hi[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_b_hi[31:24] <= mem_wdata[31:24];
                        end
                        4'h4: begin // 0x10 CTRL
                            if (mem_wdata[0]) fpu_start <= 1'b1;
                        end
                        default: ;
                    endcase
                    mem_ready <= 1'b1;
                end else begin
                    case (reg_addr)
                        4'h0: begin mem_rdata <= reg_op_a_lo; mem_ready <= 1'b1; end
                        4'h1: begin mem_rdata <= reg_op_a_hi; mem_ready <= 1'b1; end
                        4'h2: begin mem_rdata <= reg_op_b_lo; mem_ready <= 1'b1; end
                        4'h3: begin mem_rdata <= reg_op_b_hi; mem_ready <= 1'b1; end
                        4'h4: begin mem_rdata <= {30'd0, done, busy}; mem_ready <= 1'b1; end
                        4'h5: begin // 0x14 RES_LO
                            if (busy || fpu_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= reg_res_lo; mem_ready <= 1'b1; end
                        end
                        4'h6: begin // 0x18 RES_HI
                            if (busy || fpu_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= reg_res_hi; mem_ready <= 1'b1; end
                        end
                        default: begin mem_rdata <= 32'd0; mem_ready <= 1'b1; end
                    endcase
                end
            end
        end
    end

endmodule
