`timescale 1ns/1ps
`include "posar_defs.vh"

module posar_pau #(
    parameter N      = 8,
    parameter ES     = (N <= 8) ? 0 : ((N <= 16) ? 1 : ((N <= 32) ? 2 : 3)),
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire [N-1:0] a,
    input  wire [N-1:0] b,
    input  wire [1:0]   op,
    output wire [N-1:0] result,
    output wire         zero,
    output wire         nar
);

    // Decoded Operand A
    wire                 sign_a;
    wire signed [EW-1:0] total_exp_a;
    wire [WORK_W-1:0]    sig_a;
    wire                 zero_a;
    wire                 nar_a;

    posar_decoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_dec_a (
        .posit_in  (a),
        .sign      (sign_a),
        .total_exp (total_exp_a),
        .sig       (sig_a),
        .is_zero   (zero_a),
        .is_nar    (nar_a)
    );

    // Decoded Operand B
    wire                 sign_b;
    wire signed [EW-1:0] total_exp_b;
    wire [WORK_W-1:0]    sig_b;
    wire                 zero_b;
    wire                 nar_b;

    posar_decoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_dec_b (
        .posit_in  (b),
        .sign      (sign_b),
        .total_exp (total_exp_b),
        .sig       (sig_b),
        .is_zero   (zero_b),
        .is_nar    (nar_b)
    );

    // --- Add / Subtract Unit ---
    wire                 sign_addsub;
    wire signed [EW-1:0] total_exp_addsub;
    wire [WORK_W-1:0]    sig_addsub;
    wire                 sticky_addsub;
    wire                 zero_addsub;
    wire                 nar_addsub;

    posar_addsub #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_addsub (
        .sign_a      (sign_a),
        .total_exp_a (total_exp_a),
        .sig_a       (sig_a),
        .zero_a      (zero_a),
        .nar_a       (nar_a),
        .sign_b      (sign_b),
        .total_exp_b (total_exp_b),
        .sig_b       (sig_b),
        .zero_b      (zero_b),
        .nar_b       (nar_b),
        .sub_sel     (op[0]),
        .sign_r      (sign_addsub),
        .total_exp_r (total_exp_addsub),
        .sig_r       (sig_addsub),
        .sticky_r    (sticky_addsub),
        .zero_r      (zero_addsub),
        .nar_r       (nar_addsub)
    );

    // --- Multiplier Unit ---
    wire                 sign_mul;
    wire signed [EW-1:0] total_exp_mul;
    wire [WORK_W-1:0]    sig_mul;
    wire                 sticky_mul;
    wire                 zero_mul;
    wire                 nar_mul;

    posar_mul #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_mul (
        .sign_a      (sign_a),
        .total_exp_a (total_exp_a),
        .sig_a       (sig_a),
        .zero_a      (zero_a),
        .nar_a       (nar_a),
        .sign_b      (sign_b),
        .total_exp_b (total_exp_b),
        .sig_b       (sig_b),
        .zero_b      (zero_b),
        .nar_b       (nar_b),
        .sign_r      (sign_mul),
        .total_exp_r (total_exp_mul),
        .sig_r       (sig_mul),
        .sticky_r    (sticky_mul),
        .zero_r      (zero_mul),
        .nar_r       (nar_mul)
    );

    // --- Divider Unit ---
    wire                 sign_div;
    wire signed [EW-1:0] total_exp_div;
    wire [WORK_W-1:0]    sig_div;
    wire                 sticky_div;
    wire                 zero_div;
    wire                 nar_div;

    posar_div #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_div (
        .sign_a      (sign_a),
        .total_exp_a (total_exp_a),
        .sig_a       (sig_a),
        .zero_a      (zero_a),
        .nar_a       (nar_a),
        .sign_b      (sign_b),
        .total_exp_b (total_exp_b),
        .sig_b       (sig_b),
        .zero_b      (zero_b),
        .nar_b       (nar_b),
        .sign_r      (sign_div),
        .total_exp_r (total_exp_div),
        .sig_r       (sig_div),
        .sticky_r    (sticky_div),
        .zero_r      (zero_div),
        .nar_r       (nar_div)
    );

    // --- Operation Multiplexer ---
    reg                  sel_sign;
    reg  signed [EW-1:0] sel_total_exp;
    reg  [WORK_W-1:0]    sel_sig;
    reg                  sel_sticky;
    reg                  sel_zero;
    reg                  sel_nar;

    always @(*) begin
        case (op)
            `POSAR_OP_ADD,
            `POSAR_OP_SUB: begin
                sel_sign      = sign_addsub;
                sel_total_exp = total_exp_addsub;
                sel_sig       = sig_addsub;
                sel_sticky    = sticky_addsub;
                sel_zero      = zero_addsub;
                sel_nar       = nar_addsub;
            end
            `POSAR_OP_MUL: begin
                sel_sign      = sign_mul;
                sel_total_exp = total_exp_mul;
                sel_sig       = sig_mul;
                sel_sticky    = sticky_mul;
                sel_zero      = zero_mul;
                sel_nar       = nar_mul;
            end
            `POSAR_OP_DIV: begin
                sel_sign      = sign_div;
                sel_total_exp = total_exp_div;
                sel_sig       = sig_div;
                sel_sticky    = sticky_div;
                sel_zero      = zero_div;
                sel_nar       = nar_div;
            end
            default: begin
                sel_sign      = 1'b0;
                sel_total_exp = {EW{1'b0}};
                sel_sig       = {WORK_W{1'b0}};
                sel_sticky    = 1'b0;
                sel_zero      = 1'b0;
                sel_nar       = 1'b1;
            end
        endcase
    end

    // --- Rounding and Posit Encoder ---
    posar_encoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_enc (
        .sign      (sel_sign),
        .total_exp (sel_total_exp),
        .sig       (sel_sig),
        .sticky    (sel_sticky),
        .zero_flag (sel_zero),
        .nar_flag  (sel_nar),
        .bits      (result)
    );

    assign zero = (result == {N{1'b0}});
    assign nar  = (result == {1'b1, {(N-1){1'b0}}});

endmodule
