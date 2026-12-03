`timescale 1ns/1ps

module posar_decoder #(
    parameter N      = 8,
    parameter ES     = 0,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire [N-1:0]         posit_in,
    output wire                 sign,
    output reg  signed [EW-1:0] total_exp,
    output reg  [WORK_W-1:0]    sig,
    output wire                 is_zero,
    output wire                 is_nar
);

    localparam MAG_W   = N - 1;
    localparam EXP_W   = (ES > 0) ? ES : 1;
    localparam LZC_W   = $clog2(MAG_W + 1);
    localparam MW      = $clog2(N + 1);
    localparam SHIFT_W = $clog2(N + ES + 8) + 1;

    assign is_zero = (posit_in == {N{1'b0}});
    assign is_nar  = (posit_in == {1'b1, {(N-1){1'b0}}});
    assign sign    = posit_in[N-1];

    // 2's complement magnitude for negative numbers
    wire [N-1:0] mag_full;
    assign mag_full = sign ? (-posit_in) : posit_in;

    wire [MAG_W-1:0] mag_bits;
    assign mag_bits = mag_full[MAG_W-1:0];

    // Regime sign and run detection
    wire r;
    assign r = mag_bits[MAG_W-1];

    wire [MAG_W-1:0] xored;
    assign xored = mag_bits ^ {(MAG_W){r}};

    wire [LZC_W-1:0] lzc_count;
    wire             lzc_valid;

    posar_lzc #(
        .WIDTH (MAG_W),
        .CW    (LZC_W)
    ) u_lzc (
        .data_in (xored),
        .count   (lzc_count),
        .valid   (lzc_valid)
    );

    // Run length m: safely zero-extend lzc_count to MW bits without out-of-bounds indexing
    wire [MW-1:0] lzc_count_ext;
    assign lzc_count_ext = lzc_count;

    wire [MW-1:0] m;
    assign m = (!lzc_valid) ? MAG_W : lzc_count_ext;

    // Regime value k
    wire signed [EW-1:0] m_signed;
    assign m_signed = m;

    wire signed [EW-1:0] k;
    assign k = r ? (m_signed - 1'b1) : (-m_signed);

    // Regime field length
    wire [MW:0] regime_len;
    assign regime_len = (!lzc_valid) ? MAG_W : (m + 1'b1);

    // Exponent extraction with zero-padding for arbitrary ES
    wire [MAG_W-1:0] mag_after_reg;
    assign mag_after_reg = mag_bits << regime_len;

    wire [EXP_W-1:0] exp_bits;
    wire [(MAG_W + EXP_W)-1:0] mag_after_reg_padded;
    assign mag_after_reg_padded = {mag_after_reg, {EXP_W{1'b0}}};

    generate
        if (ES > 0) begin : gen_exp
            assign exp_bits = mag_after_reg_padded[(MAG_W + EXP_W)-1 -: ES];
        end else begin : gen_no_exp
            assign exp_bits = 1'b0;
        end
    endgenerate

    // Combined total scale / exponent: E = (k * 2^ES) + exp
    wire [EW-1:0] exp_zero_ext;
    assign exp_zero_ext = exp_bits;
    wire signed [EW-1:0] exp_signed;
    assign exp_signed = exp_zero_ext;

    wire signed [EW-1:0] total_exp_calc;
    assign total_exp_calc = (k <<< ES) + exp_signed;

    // Fraction extraction with wide shift index
    wire [SHIFT_W-1:0] shift_reg_exp;
    assign shift_reg_exp = regime_len + ES;

    wire [MAG_W-1:0] mag_after_exp;
    assign mag_after_exp = (shift_reg_exp >= MAG_W) ? {MAG_W{1'b0}} : (mag_bits << shift_reg_exp);

    // Assemble significand: 1.fraction (with 4 guard bits at bottom)
    wire [WORK_W-1:0] sig_normal;
    assign sig_normal = {1'b1, mag_after_exp, 4'b0000};

    // Output assignments with special cases
    always @(*) begin
        if (is_zero || is_nar) begin
            total_exp = {EW{1'b0}};
            sig       = {WORK_W{1'b0}};
        end else begin
            total_exp = total_exp_calc;
            sig       = sig_normal;
        end
    end

endmodule
