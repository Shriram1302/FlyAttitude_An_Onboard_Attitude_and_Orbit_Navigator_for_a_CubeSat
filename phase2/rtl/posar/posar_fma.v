`timescale 1ns/1ps

// ============================================================================
// Parameterized Posit Fused Multiply-Add (FMA): result = round_RNE(a * b + c)
// Pure Verilog-2001 Synthesizable Implementation (Zero Intermediate Rounding)
// Default: P(32,2) (N=32, ES=2); parameterizable to P(16,1) (N=16, ES=1)
// ============================================================================

module posar_fma #(
    parameter N      = 32,
    parameter ES     = 2,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire [N-1:0] a_in,
    input  wire [N-1:0] b_in,
    input  wire [N-1:0] c_in,
    output wire [N-1:0] result,
    output wire         zero,
    output wire         nar
);

    localparam PROD_W = 2 * WORK_W;
    localparam LZ_W   = $clog2(PROD_W + 1);

    // ------------------------------------------------------------------------
    // 1. Decode Operands A, B, C
    // ------------------------------------------------------------------------
    wire                 sign_a, zero_a, nar_a;
    wire signed [EW-1:0] exp_a;
    wire [WORK_W-1:0]    sig_a;

    posar_decoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_dec_a (
        .posit_in(a_in), .sign(sign_a), .total_exp(exp_a),
        .sig(sig_a), .is_zero(zero_a), .is_nar(nar_a)
    );

    wire                 sign_b, zero_b, nar_b;
    wire signed [EW-1:0] exp_b;
    wire [WORK_W-1:0]    sig_b;

    posar_decoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_dec_b (
        .posit_in(b_in), .sign(sign_b), .total_exp(exp_b),
        .sig(sig_b), .is_zero(zero_b), .is_nar(nar_b)
    );

    wire                 sign_c, zero_c, nar_c;
    wire signed [EW-1:0] exp_c;
    wire [WORK_W-1:0]    sig_c;

    posar_decoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_dec_c (
        .posit_in(c_in), .sign(sign_c), .total_exp(exp_c),
        .sig(sig_c), .is_zero(zero_c), .is_nar(nar_c)
    );

    // ------------------------------------------------------------------------
    // 2. Exact Unrounded Product P = A * B (full 2*WORK_W bits preserved)
    // ------------------------------------------------------------------------
    wire                 nar_p  = nar_a | nar_b;
    wire                 zero_p = zero_a | zero_b;
    wire                 sign_p = sign_a ^ sign_b;

    wire [PROD_W-1:0]    prod_raw = sig_a * sig_b;
    wire                 prod_ovf = prod_raw[PROD_W-1];
    wire [PROD_W-1:0]    sig_p    = prod_ovf ? prod_raw : {prod_raw[PROD_W-2:0], 1'b0};
    wire signed [EW-1:0] exp_p    = exp_a + exp_b + (prod_ovf ? {{(EW-1){1'b0}}, 1'b1} : {EW{1'b0}});

    // ------------------------------------------------------------------------
    // 3. Fused Addition P + C at Full PROD_W Precision
    // ------------------------------------------------------------------------
    wire [PROD_W-1:0] sig_c_ext = {sig_c, {WORK_W{1'b0}}};

    wire p_is_larger = ($signed(exp_p) > $signed(exp_c)) ||
                       ((exp_p == exp_c) && (sig_p >= sig_c_ext));

    wire                 sign_dom = p_is_larger ? sign_p    : sign_c;
    wire signed [EW-1:0] exp_dom  = p_is_larger ? exp_p     : exp_c;
    wire [PROD_W-1:0]    sig_dom  = p_is_larger ? sig_p     : sig_c_ext;

    wire                 sign_oth = p_is_larger ? sign_c    : sign_p;
    wire signed [EW-1:0] exp_oth  = p_is_larger ? exp_c     : exp_p;
    wire [PROD_W-1:0]    sig_oth  = p_is_larger ? sig_c_ext : sig_p;

    wire signed [EW-1:0] diff_exp  = exp_dom - exp_oth;
    wire [EW-1:0]        shift_amt = (diff_exp > (PROD_W + 2)) ? (PROD_W + 2) : diff_exp[EW-1:0];

    wire [(2*PROD_W + 2)-1:0] oth_wide    = {sig_oth, {(PROD_W + 2){1'b0}}} >> shift_amt;
    wire [PROD_W-1:0]         sig_oth_aln = oth_wide[(2*PROD_W + 2)-1 -: PROD_W];
    wire                      sticky_aln  = |(oth_wide[PROD_W + 1 : 0]);

    wire same_sign = (sign_dom == sign_oth);

    // Same-sign addition
    wire [PROD_W:0]      sum_ext    = {1'b0, sig_dom} + {1'b0, sig_oth_aln};
    wire                 carry_add  = sum_ext[PROD_W];
    wire [PROD_W-1:0]    sig_add    = carry_add ? sum_ext[PROD_W:1] : sum_ext[PROD_W-1:0];
    wire signed [EW-1:0] exp_add    = carry_add ? (exp_dom + 1'b1) : exp_dom;
    wire                 sticky_add = carry_add ? (sticky_aln | sum_ext[0]) : sticky_aln;

    // Opposite-sign subtraction
    wire [PROD_W:0]   diff_ext    = {sig_dom, 1'b0} - {sig_oth_aln, sticky_aln};
    wire [PROD_W-1:0] diff_mag    = diff_ext[PROD_W:1];
    wire              diff_sticky = diff_ext[0];

    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;
    posar_lzc #(.WIDTH(PROD_W), .CW(LZ_W)) u_lzc_sub (
        .data_in(diff_mag), .count(lz_sub), .valid(lz_valid)
    );

    wire [PROD_W-1:0]    sig_sub     = diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext  = {{(EW-LZ_W){1'b0}}, lz_sub};
    wire signed [EW-1:0] exp_sub     = exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    wire [PROD_W-1:0]    sig_core    = same_sign ? sig_add    : sig_sub;
    wire signed [EW-1:0] exp_core    = same_sign ? exp_add    : exp_sub;
    wire                 sticky_core = same_sign ? sticky_add : diff_sticky;
    wire                 zero_core   = same_sign ? 1'b0       : sub_is_zero;
    wire                 sign_core   = same_sign ? sign_dom   : (sub_is_zero ? 1'b0 : sign_dom);

    // ------------------------------------------------------------------------
    // 4. Special-Case Mux & Single Final Rounding via Posit Encoder
    // ------------------------------------------------------------------------
    reg                  fin_sign;
    reg signed [EW-1:0]  fin_exp;
    reg [WORK_W-1:0]     fin_sig;
    reg                  fin_sticky;
    reg                  fin_zero;
    reg                  fin_nar;

    always @(*) begin
        if (nar_p || nar_c) begin
            fin_nar    = 1'b1;
            fin_zero   = 1'b0;
            fin_sign   = 1'b0;
            fin_exp    = {EW{1'b0}};
            fin_sig    = {WORK_W{1'b0}};
            fin_sticky = 1'b0;
        end else if (zero_p && zero_c) begin
            fin_nar    = 1'b0;
            fin_zero   = 1'b1;
            fin_sign   = 1'b0;
            fin_exp    = {EW{1'b0}};
            fin_sig    = {WORK_W{1'b0}};
            fin_sticky = 1'b0;
        end else if (zero_p) begin
            fin_nar    = 1'b0;
            fin_zero   = 1'b0;
            fin_sign   = sign_c;
            fin_exp    = exp_c;
            fin_sig    = sig_c;
            fin_sticky = 1'b0;
        end else if (zero_c) begin
            fin_nar    = 1'b0;
            fin_zero   = 1'b0;
            fin_sign   = sign_p;
            fin_exp    = exp_p;
            fin_sig    = sig_p[PROD_W-1 -: WORK_W];
            fin_sticky = |(sig_p[WORK_W-1:0]);
        end else begin
            fin_nar    = 1'b0;
            fin_zero   = zero_core;
            fin_sign   = sign_core;
            fin_exp    = exp_core;
            fin_sig    = sig_core[PROD_W-1 -: WORK_W];
            fin_sticky = sticky_core | (|(sig_core[WORK_W-1:0]));
        end
    end

    posar_encoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_enc (
        .sign      (fin_sign),
        .total_exp (fin_exp),
        .sig       (fin_sig),
        .sticky    (fin_sticky),
        .zero_flag (fin_zero),
        .nar_flag  (fin_nar),
        .bits      (result)
    );

    assign zero = (result == {N{1'b0}});
    assign nar  = (result == {1'b1, {(N-1){1'b0}}});

endmodule
