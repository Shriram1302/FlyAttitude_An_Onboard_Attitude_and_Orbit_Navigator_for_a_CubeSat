`timescale 1ns/1ps

// ============================================================================
// 3-Stage Pipelined Posit Fused Multiply-Add (FMA): result = round_RNE(a*b+c)
// Pure Verilog-2001 Synthesizable Implementation (Zero Intermediate Rounding)
// Latency: 3 clock edges from (a_in, b_in, c_in) to s3_* + comb posar_encoder
//          -> Caller samples (result, zero, nar) cleanly on the 4th clock edge.
// ============================================================================

module posar_fma_pipe #(
    parameter N      = 32,
    parameter ES     = 2,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire         clk,
    input  wire         rst_n,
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
    // STAGE 1: Decode A, B, C + Full 36x36 Exact Product P = A * B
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

    wire                 nar_p  = nar_a | nar_b;
    wire                 zero_p = zero_a | zero_b;
    wire                 sign_p = sign_a ^ sign_b;

    wire [PROD_W-1:0]    prod_raw = sig_a * sig_b;
    wire                 prod_ovf = prod_raw[PROD_W-1];
    wire [PROD_W-1:0]    sig_p    = prod_ovf ? prod_raw : {prod_raw[PROD_W-2:0], 1'b0};
    wire signed [EW-1:0] exp_p    = exp_a + exp_b + (prod_ovf ? {{(EW-1){1'b0}}, 1'b1} : {EW{1'b0}});

    reg                  s1_nar_p, s1_zero_p, s1_sign_p;
    reg signed [EW-1:0]  s1_exp_p;
    reg [PROD_W-1:0]     s1_sig_p;
    reg                  s1_nar_c, s1_zero_c, s1_sign_c;
    reg signed [EW-1:0]  s1_exp_c;
    reg [WORK_W-1:0]     s1_sig_c;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_nar_p  <= 1'b0; s1_zero_p <= 1'b1; s1_sign_p <= 1'b0;
            s1_exp_p  <= {EW{1'b0}}; s1_sig_p <= {PROD_W{1'b0}};
            s1_nar_c  <= 1'b0; s1_zero_c <= 1'b1; s1_sign_c <= 1'b0;
            s1_exp_c  <= {EW{1'b0}}; s1_sig_c <= {WORK_W{1'b0}};
        end else begin
            s1_nar_p  <= nar_p;  s1_zero_p <= zero_p; s1_sign_p <= sign_p;
            s1_exp_p  <= exp_p;  s1_sig_p  <= sig_p;
            s1_nar_c  <= nar_c;  s1_zero_c <= zero_c; s1_sign_c <= sign_c;
            s1_exp_c  <= exp_c;  s1_sig_c  <= sig_c;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2: Exponent Diff, PROD_W-bit Align Shift & Exact Add/Subtract
    // ------------------------------------------------------------------------
    wire [PROD_W-1:0] s1_sig_c_ext = {s1_sig_c, {WORK_W{1'b0}}};

    wire p_is_larger = ($signed(s1_exp_p) > $signed(s1_exp_c)) ||
                       ((s1_exp_p == s1_exp_c) && (s1_sig_p >= s1_sig_c_ext));

    wire                 sign_dom = p_is_larger ? s1_sign_p    : s1_sign_c;
    wire signed [EW-1:0] exp_dom  = p_is_larger ? s1_exp_p     : s1_exp_c;
    wire [PROD_W-1:0]    sig_dom  = p_is_larger ? s1_sig_p     : s1_sig_c_ext;

    wire                 sign_oth = p_is_larger ? s1_sign_c    : s1_sign_p;
    wire signed [EW-1:0] exp_oth  = p_is_larger ? s1_exp_c     : s1_exp_p;
    wire [PROD_W-1:0]    sig_oth  = p_is_larger ? s1_sig_c_ext : s1_sig_p;

    wire signed [EW-1:0] diff_exp  = exp_dom - exp_oth;
    wire [EW-1:0]        shift_amt = (diff_exp > (PROD_W + 2)) ? (PROD_W + 2) : diff_exp[EW-1:0];

    wire [(2*PROD_W + 2)-1:0] oth_wide    = {sig_oth, {(PROD_W + 2){1'b0}}} >> shift_amt;
    wire [PROD_W-1:0]         sig_oth_aln = oth_wide[(2*PROD_W + 2)-1 -: PROD_W];
    wire                      sticky_aln  = |(oth_wide[PROD_W + 1 : 0]);

    wire same_sign = (sign_dom == sign_oth);

    wire [PROD_W:0]      sum_ext    = {1'b0, sig_dom} + {1'b0, sig_oth_aln};
    wire                 carry_add  = sum_ext[PROD_W];
    wire [PROD_W-1:0]    sig_add    = carry_add ? sum_ext[PROD_W:1] : sum_ext[PROD_W-1:0];
    wire signed [EW-1:0] exp_add    = carry_add ? (exp_dom + 1'b1) : exp_dom;
    wire                 sticky_add = carry_add ? (sticky_aln | sum_ext[0]) : sticky_aln;

    wire [PROD_W:0]      diff_ext    = {sig_dom, 1'b0} - {sig_oth_aln, sticky_aln};
    wire [PROD_W-1:0]    diff_mag    = diff_ext[PROD_W:1];
    wire                 diff_sticky = diff_ext[0];

    reg                  s2_same_sign, s2_sign_dom;
    reg signed [EW-1:0]  s2_exp_dom;
    reg [PROD_W-1:0]     s2_sig_add, s2_diff_mag;
    reg signed [EW-1:0]  s2_exp_add;
    reg                  s2_sticky_add, s2_diff_sticky;
    reg                  s2_nar_any, s2_both_zero, s2_only_c, s2_only_p;
    reg                  s2_sp_sign;
    reg signed [EW-1:0]  s2_sp_exp;
    reg [WORK_W-1:0]     s2_sp_sig;
    reg                  s2_sp_sticky;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_same_sign   <= 1'b1; s2_sign_dom   <= 1'b0; s2_exp_dom   <= {EW{1'b0}};
            s2_sig_add     <= {PROD_W{1'b0}}; s2_diff_mag <= {PROD_W{1'b0}};
            s2_exp_add     <= {EW{1'b0}}; s2_sticky_add <= 1'b0; s2_diff_sticky <= 1'b0;
            s2_nar_any     <= 1'b0; s2_both_zero <= 1'b1; s2_only_c <= 1'b0; s2_only_p <= 1'b0;
            s2_sp_sign     <= 1'b0; s2_sp_exp <= {EW{1'b0}};
            s2_sp_sig      <= {WORK_W{1'b0}}; s2_sp_sticky <= 1'b0;
        end else begin
            s2_same_sign   <= same_sign;
            s2_sign_dom    <= sign_dom;
            s2_exp_dom     <= exp_dom;
            s2_sig_add     <= sig_add;
            s2_exp_add     <= exp_add;
            s2_sticky_add  <= sticky_add;
            s2_diff_mag    <= diff_mag;
            s2_diff_sticky <= diff_sticky;
            s2_nar_any     <= s1_nar_p | s1_nar_c;
            s2_both_zero   <= s1_zero_p & s1_zero_c;
            s2_only_c      <= s1_zero_p & ~s1_zero_c;
            s2_only_p      <= s1_zero_c & ~s1_zero_p;
            s2_sp_sign     <= s1_zero_p ? s1_sign_c : s1_sign_p;
            s2_sp_exp      <= s1_zero_p ? s1_exp_c  : s1_exp_p;
            s2_sp_sig      <= s1_zero_p ? s1_sig_c  : s1_sig_p[PROD_W-1 -: WORK_W];
            s2_sp_sticky   <= s1_zero_p ? 1'b0      : (|(s1_sig_p[WORK_W-1:0]));
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3: LZC, Post-Cancel Normalize & Special-Case Selection
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;
    posar_lzc #(.WIDTH(PROD_W), .CW(LZ_W)) u_lzc_sub (
        .data_in(s2_diff_mag), .count(lz_sub), .valid(lz_valid)
    );

    wire [PROD_W-1:0]    sig_sub     = s2_diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext  = {{(EW-LZ_W){1'b0}}, lz_sub};
    wire signed [EW-1:0] exp_sub     = s2_exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    wire [PROD_W-1:0]    sig_core    = s2_same_sign ? s2_sig_add    : sig_sub;
    wire signed [EW-1:0] exp_core    = s2_same_sign ? s2_exp_add    : exp_sub;
    wire                 sticky_core = s2_same_sign ? s2_sticky_add : s2_diff_sticky;
    wire                 zero_core   = s2_same_sign ? 1'b0          : sub_is_zero;
    wire                 sign_core   = s2_same_sign ? s2_sign_dom   : (sub_is_zero ? 1'b0 : s2_sign_dom);

    reg                  fin_sign;
    reg signed [EW-1:0]  fin_exp;
    reg [WORK_W-1:0]     fin_sig;
    reg                  fin_sticky;
    reg                  fin_zero;
    reg                  fin_nar;

    always @(*) begin
        if (s2_nar_any) begin
            fin_nar = 1'b1; fin_zero = 1'b0; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s2_both_zero) begin
            fin_nar = 1'b0; fin_zero = 1'b1; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s2_only_c || s2_only_p) begin
            fin_nar = 1'b0; fin_zero = 1'b0; fin_sign = s2_sp_sign;
            fin_exp = s2_sp_exp; fin_sig = s2_sp_sig; fin_sticky = s2_sp_sticky;
        end else begin
            fin_nar = 1'b0; fin_zero = zero_core; fin_sign = sign_core;
            fin_exp = exp_core; fin_sig = sig_core[PROD_W-1 -: WORK_W];
            fin_sticky = sticky_core | (|(sig_core[WORK_W-1:0]));
        end
    end

    reg                  s3_fin_sign, s3_fin_sticky, s3_fin_zero, s3_fin_nar;
    reg signed [EW-1:0]  s3_fin_exp;
    reg [WORK_W-1:0]     s3_fin_sig;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s3_fin_sign <= 1'b0; s3_fin_sticky <= 1'b0;
            s3_fin_zero <= 1'b1; s3_fin_nar    <= 1'b0;
            s3_fin_exp  <= {EW{1'b0}}; s3_fin_sig <= {WORK_W{1'b0}};
        end else begin
            s3_fin_sign   <= fin_sign;
            s3_fin_sticky <= fin_sticky;
            s3_fin_zero   <= fin_zero;
            s3_fin_nar    <= fin_nar;
            s3_fin_exp    <= fin_exp;
            s3_fin_sig    <= fin_sig;
        end
    end

    // ------------------------------------------------------------------------
    // OUTPUT STAGE: RNE Posit Encoder (Combinational out of S3 Regs)
    // ------------------------------------------------------------------------
    posar_encoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_enc (
        .sign      (s3_fin_sign),
        .total_exp (s3_fin_exp),
        .sig       (s3_fin_sig),
        .sticky    (s3_fin_sticky),
        .zero_flag (s3_fin_zero),
        .nar_flag  (s3_fin_nar),
        .bits      (result)
    );

    assign zero = (result == {N{1'b0}});
    assign nar  = (result == {1'b1, {(N-1){1'b0}}});

endmodule
