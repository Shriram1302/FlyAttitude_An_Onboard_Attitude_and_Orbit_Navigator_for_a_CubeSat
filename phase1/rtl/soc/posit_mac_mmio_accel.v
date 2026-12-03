`timescale 1ns / 1ps

module posit_mac_mmio_accel (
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

    reg [31:0] reg_op_a;
    reg [31:0] reg_op_b;
    reg [31:0] reg_accum;
    reg        busy, done;
    
    reg        mac_start, mac_clear;

    // Multiplier (POSAR P(32,2) combinational PAU, op=2'b10 MUL)
    reg  [31:0] mult_in_a, mult_in_b;
    reg         mult_start;
    wire [31:0] mult_out;

    posar_pau #(.N(32), .ES(2)) u_mult (
        .a      (mult_in_a),
        .b      (mult_in_b),
        .op     (2'b10),
        .result (mult_out),
        .zero   (),
        .nar    ()
    );

    // Adder (POSAR P(32,2) combinational PAU, op=2'b00 ADD)
    reg  [31:0] add_in_a, add_in_b;
    reg         add_start;
    wire [31:0] add_out;

    posar_pau #(.N(32), .ES(2)) u_add (
        .a      (add_in_a),
        .b      (add_in_b),
        .op     (2'b00),
        .result (add_out),
        .zero   (),
        .nar    ()
    );

    // State machine
    reg [2:0] state;
    localparam S_IDLE = 3'd0;
    localparam S_MULT = 3'd1;
    localparam S_ADD  = 3'd2;
    localparam S_DONE = 3'd3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            mult_in_a <= 32'd0;
            mult_in_b <= 32'd0;
            mult_start <= 1'b0;
            add_in_a <= 32'd0;
            add_in_b <= 32'd0;
            add_start <= 1'b0;
            reg_accum <= 32'd0;
            busy <= 1'b0;
            done <= 1'b0;
        end else begin
            if (mac_clear) begin
                reg_accum <= 32'd0;
            end
            
            case (state)
                S_IDLE: begin
                    if (mac_start) begin
                        mult_in_a <= reg_op_a;
                        mult_in_b <= reg_op_b;
                        mult_start <= 1'b1;
                        busy <= 1'b1;
                        done <= 1'b0;
                        state <= S_MULT;
                    end
                end
                S_MULT: begin
                    mult_start <= 1'b0;
                    add_in_a <= reg_accum;
                    add_in_b <= mult_out;
                    add_start <= 1'b1;
                    state <= S_ADD;
                end
                S_ADD: begin
                    add_start <= 1'b0;
                    reg_accum <= add_out;
                    state <= S_DONE;
                end
                S_DONE: begin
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
            reg_op_a <= 32'd0;
            reg_op_b <= 32'd0;
            mac_start <= 1'b0;
            mac_clear <= 1'b0;
        end else begin
            mac_start <= 1'b0;
            mac_clear <= 1'b0;
            mem_ready <= 1'b0;

            if (mem_valid && !mem_ready) begin
                if (|mem_wstrb) begin
                    case (reg_addr)
                        4'h0: begin // 0x00 OPA
                            if (mem_wstrb[0]) reg_op_a[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_a[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_a[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_a[31:24] <= mem_wdata[31:24];
                        end
                        4'h1: begin // 0x04 OPB
                            if (mem_wstrb[0]) reg_op_b[ 7: 0] <= mem_wdata[ 7: 0];
                            if (mem_wstrb[1]) reg_op_b[15: 8] <= mem_wdata[15: 8];
                            if (mem_wstrb[2]) reg_op_b[23:16] <= mem_wdata[23:16];
                            if (mem_wstrb[3]) reg_op_b[31:24] <= mem_wdata[31:24];
                        end
                        4'h2: begin // 0x08 CTRL
                            if (mem_wdata[0]) mac_start <= 1'b1;
                            if (mem_wdata[1]) mac_clear <= 1'b1;
                        end
                        default: ;
                    endcase
                    mem_ready <= 1'b1;
                end else begin
                    case (reg_addr)
                        4'h0: begin mem_rdata <= reg_op_a; mem_ready <= 1'b1; end
                        4'h1: begin mem_rdata <= reg_op_b; mem_ready <= 1'b1; end
                        4'h2: begin mem_rdata <= {30'd0, done, busy}; mem_ready <= 1'b1; end
                        4'h3: begin // 0x0C ACCUM
                            if (busy || mac_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= reg_accum; mem_ready <= 1'b1; end
                        end
                        default: begin mem_rdata <= 32'd0; mem_ready <= 1'b1; end
                    endcase
                end
            end
        end
    end

endmodule
