`timescale 1ns/1ps

module posar_mul #(
    parameter N      = 8,
    parameter ES     = 0,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire                   sign_a,
    input  wire signed [EW-1:0]   total_exp_a,
    input  wire [WORK_W-1:0]      sig_a,
    input  wire                   zero_a,
    input  wire                   nar_a,

    input  wire                   sign_b,
    input  wire signed [EW-1:0]   total_exp_b,
    input  wire [WORK_W-1:0]      sig_b,
    input  wire                   zero_b,
    input  wire                   nar_b,

    output reg                    sign_r,
    output reg  signed [EW-1:0]   total_exp_r,
    output reg  [WORK_W-1:0]      sig_r,
    output reg                    sticky_r,
    output reg                    zero_r,
    output reg                    nar_r
);

    wire is_nar_any  = nar_a | nar_b;
    wire is_zero_any = zero_a | zero_b;

    wire [(2*WORK_W)-1:0] product = sig_a * sig_b;
    wire product_ovf = product[(2*WORK_W)-1];

    wire [WORK_W-1:0]    sig_norm = product_ovf ? product[(2*WORK_W)-1 -: WORK_W] :
                                                  product[(2*WORK_W)-2 -: WORK_W];

    wire signed [EW-1:0] exp_sum  = total_exp_a + total_exp_b;
    wire signed [EW-1:0] exp_norm = product_ovf ? (exp_sum + 1'b1) : exp_sum;

    wire sticky_norm = product_ovf ? |(product[WORK_W-1 : 0]) :
                                     |(product[WORK_W-2 : 0]);

    always @(*) begin
        if (is_nar_any) begin
            nar_r       = 1'b1;
            zero_r      = 1'b0;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else if (is_zero_any) begin
            nar_r       = 1'b0;
            zero_r      = 1'b1;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else begin
            nar_r       = 1'b0;
            zero_r      = 1'b0;
            sign_r      = sign_a ^ sign_b;
            total_exp_r = exp_norm;
            sig_r       = sig_norm;
            sticky_r    = sticky_norm;
        end
    end

endmodule
