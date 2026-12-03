`timescale 1ns/1ps

// ============================================================================
// 9-Stage High-Fmax, Low-Power Pipelined Posit FMA: round_RNE(a*b+c)
// Pure Verilog-2001 Synthesizable Implementation (Zero Intermediate Rounding)
// - Uses clock enable `en` across all registers + DSP48E1 CEA/CEB/CEM/CEP.
// - Strips constant 4'b0000 decoder padding before multiply so P(16,1) uses a
//   single 16x16 DSP48E1 with AREG=1, BREG=1, MREG=1, PREG=1 (0 DPIP-1/SYNTH-11).
// Latency: 9 clock edges from (a_in, b_in, c_in) to registered (result, zero, nar).
// ============================================================================

module posar_fma_pipe #(
    parameter N      = 32,
    parameter ES     = 2,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         en,
    input  wire [N-1:0] a_in,
    input  wire [N-1:0] b_in,
    input  wire [N-1:0] c_in,
    output wire [N-1:0] result,
    output wire         zero,
    output wire         nar
);

    localparam MUL_W    = WORK_W - 4; // posar_decoder appends 4'b0000 LSBs
    localparam MUL_PW   = 2 * MUL_W;
    localparam PROD_W   = 2 * WORK_W;
    localparam LZ_W     = $clog2(PROD_W + 1);

    // ------------------------------------------------------------------------
    // STAGE 1: Decode A, B, C (registers before DSP48E1 A/B -> AREG=1, BREG=1)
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

    reg [MUL_W-1:0]      s1_mul_a, s1_mul_b;
    reg [WORK_W-1:0]     s1_sig_c;
    reg signed [EW-1:0]  s1_exp_ab, s1_exp_c;
    reg                  s1_nar_p, s1_zero_p, s1_sign_p;
    reg                  s1_nar_c, s1_zero_c, s1_sign_c;

    always @(posedge clk) begin
        if (en) begin
            s1_mul_a <= sig_a[WORK_W-1:4];
            s1_mul_b <= sig_b[WORK_W-1:4];
        end
        if (!rst_n) begin
            s1_sig_c <= {WORK_W{1'b0}};
            s1_exp_ab <= {EW{1'b0}}; s1_exp_c <= {EW{1'b0}};
            s1_nar_p <= 1'b0; s1_zero_p <= 1'b1; s1_sign_p <= 1'b0;
            s1_nar_c <= 1'b0; s1_zero_c <= 1'b1; s1_sign_c <= 1'b0;
        end else if (en) begin
            s1_exp_ab <= exp_a + exp_b;
            s1_nar_p  <= nar_a | nar_b;
            s1_zero_p <= zero_a | zero_b;
            s1_sign_p <= sign_a ^ sign_b;
            s1_sig_c  <= sig_c;
            s1_exp_c  <= exp_c;
            s1_nar_c  <= nar_c;
            s1_zero_c <= zero_c;
            s1_sign_c <= sign_c;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2A: DSP48E1 Exact Product MREG
    // ------------------------------------------------------------------------
    wire [MUL_PW-1:0] mul_core = s1_mul_a * s1_mul_b;

    reg [MUL_PW-1:0]     s2a_mul_mreg;
    reg signed [EW-1:0]  s2a_exp_ab, s2a_exp_c;
    reg                  s2a_nar_p, s2a_zero_p, s2a_sign_p;
    reg                  s2a_nar_c, s2a_zero_c, s2a_sign_c;
    reg [WORK_W-1:0]     s2a_sig_c;

    always @(posedge clk) begin
        if (en) s2a_mul_mreg <= mul_core;
        if (!rst_n) begin
            s2a_exp_ab <= {EW{1'b0}}; s2a_exp_c <= {EW{1'b0}};
            s2a_nar_p <= 1'b0; s2a_zero_p <= 1'b1; s2a_sign_p <= 1'b0;
            s2a_nar_c <= 1'b0; s2a_zero_c <= 1'b1; s2a_sign_c <= 1'b0;
            s2a_sig_c <= {WORK_W{1'b0}};
        end else if (en) begin
            s2a_exp_ab <= s1_exp_ab;
            s2a_nar_p  <= s1_nar_p;
            s2a_zero_p <= s1_zero_p;
            s2a_sign_p <= s1_sign_p;
            s2a_sig_c  <= s1_sig_c;
            s2a_exp_c  <= s1_exp_c;
            s2a_nar_c  <= s1_nar_c;
            s2a_zero_c <= s1_zero_c;
            s2a_sign_c <= s1_sign_c;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2B: DSP48E1 Output PREG (2 post-mul stages -> 0 SYNTH-11)
    // ------------------------------------------------------------------------
    reg [MUL_PW-1:0]     s2_mul_preg;
    reg signed [EW-1:0]  s2_exp_ab, s2_exp_c;
    reg                  s2_nar_p, s2_zero_p, s2_sign_p;
    reg                  s2_nar_c, s2_zero_c, s2_sign_c;
    reg [WORK_W-1:0]     s2_sig_c;

    always @(posedge clk) begin
        if (en) s2_mul_preg <= s2a_mul_mreg;
        if (!rst_n) begin
            s2_exp_ab <= {EW{1'b0}}; s2_exp_c <= {EW{1'b0}};
            s2_nar_p <= 1'b0; s2_zero_p <= 1'b1; s2_sign_p <= 1'b0;
            s2_nar_c <= 1'b0; s2_zero_c <= 1'b1; s2_sign_c <= 1'b0;
            s2_sig_c <= {WORK_W{1'b0}};
        end else if (en) begin
            s2_exp_ab <= s2a_exp_ab;
            s2_nar_p  <= s2a_nar_p;
            s2_zero_p <= s2a_zero_p;
            s2_sign_p <= s2a_sign_p;
            s2_sig_c  <= s2a_sig_c;
            s2_exp_c  <= s2a_exp_c;
            s2_nar_c  <= s2a_nar_c;
            s2_zero_c <= s2a_zero_c;
            s2_sign_c <= s2a_sign_c;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3: Product Normalize & Dominant Compare (Splits from Barrel Shift)
    // ------------------------------------------------------------------------
    wire [PROD_W-1:0]    s2_prod_raw = {s2_mul_preg, 8'd0};
    wire                 prod_ovf    = s2_prod_raw[PROD_W-1];
    wire [PROD_W-1:0]    sig_p       = prod_ovf ? s2_prod_raw : {s2_prod_raw[PROD_W-2:0], 1'b0};
    wire signed [EW-1:0] exp_p       = s2_exp_ab + (prod_ovf ? {{(EW-1){1'b0}}, 1'b1} : {EW{1'b0}});
    wire [PROD_W-1:0]    sig_c_ext   = {s2_sig_c, {WORK_W{1'b0}}};

    wire p_is_larger = ($signed(exp_p) > $signed(s2_exp_c)) ||
                       ((exp_p == s2_exp_c) && (sig_p >= sig_c_ext));

    wire                 sign_dom  = p_is_larger ? s2_sign_p : s2_sign_c;
    wire signed [EW-1:0] exp_dom   = p_is_larger ? exp_p     : s2_exp_c;
    wire [PROD_W-1:0]    sig_dom   = p_is_larger ? sig_p     : sig_c_ext;
    wire                 sign_oth  = p_is_larger ? s2_sign_c : s2_sign_p;
    wire signed [EW-1:0] exp_oth   = p_is_larger ? s2_exp_c  : exp_p;
    wire [PROD_W-1:0]    sig_oth   = p_is_larger ? sig_c_ext : sig_p;
    wire signed [EW-1:0] diff_exp  = exp_dom - exp_oth;
    wire [EW-1:0]        shift_amt = (diff_exp > (PROD_W + 2)) ? (PROD_W + 2) : diff_exp[EW-1:0];

    reg                  s3_same_sign, s3_sign_dom;
    reg signed [EW-1:0]  s3_exp_dom;
    reg [PROD_W-1:0]     s3_sig_dom, s3_sig_oth;
    reg [EW-1:0]         s3_shift_amt;
    reg                  s3_nar_any, s3_both_zero, s3_only_c, s3_only_p;
    reg                  s3_sp_sign, s3_sp_sticky;
    reg signed [EW-1:0]  s3_sp_exp;
    reg [WORK_W-1:0]     s3_sp_sig;

    always @(posedge clk) begin
        if (!rst_n) begin
            s3_same_sign <= 1'b1; s3_sign_dom <= 1'b0; s3_exp_dom <= {EW{1'b0}};
            s3_sig_dom <= {PROD_W{1'b0}}; s3_sig_oth <= {PROD_W{1'b0}}; s3_shift_amt <= {EW{1'b0}};
            s3_nar_any <= 1'b0; s3_both_zero <= 1'b1; s3_only_c <= 1'b0; s3_only_p <= 1'b0;
            s3_sp_sign <= 1'b0; s3_sp_exp <= {EW{1'b0}}; s3_sp_sig <= {WORK_W{1'b0}}; s3_sp_sticky <= 1'b0;
        end else if (en) begin
            s3_same_sign <= (sign_dom == sign_oth);
            s3_sign_dom  <= sign_dom;
            s3_exp_dom   <= exp_dom;
            s3_sig_dom   <= sig_dom;
            s3_sig_oth   <= sig_oth;
            s3_shift_amt <= shift_amt;
            s3_nar_any   <= s2_nar_p | s2_nar_c;
            s3_both_zero <= s2_zero_p & s2_zero_c;
            s3_only_c    <= s2_zero_p & ~s2_zero_c;
            s3_only_p    <= s2_zero_c & ~s2_zero_p;
            s3_sp_sign   <= s2_zero_p ? s2_sign_c : s2_sign_p;
            s3_sp_exp    <= s2_zero_p ? s2_exp_c  : exp_p;
            s3_sp_sig    <= s2_zero_p ? s2_sig_c  : sig_p[PROD_W-1 -: WORK_W];
            s3_sp_sticky <= s2_zero_p ? 1'b0      : (|(sig_p[WORK_W-1:0]));
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 4: Significand Alignment Barrel Shift & Sticky
    // ------------------------------------------------------------------------
    wire [(2*PROD_W + 2)-1:0] oth_wide    = {s3_sig_oth, {(PROD_W + 2){1'b0}}} >> s3_shift_amt;
    wire [PROD_W-1:0]         sig_oth_aln = oth_wide[(2*PROD_W + 2)-1 -: PROD_W];
    wire                      sticky_aln  = |(oth_wide[PROD_W + 1 : 0]);

    reg                  s4_same_sign, s4_sign_dom, s4_sticky_aln;
    reg signed [EW-1:0]  s4_exp_dom;
    reg [PROD_W-1:0]     s4_sig_dom, s4_sig_oth_aln;
    reg                  s4_nar_any, s4_both_zero, s4_only_c, s4_only_p;
    reg                  s4_sp_sign, s4_sp_sticky;
    reg signed [EW-1:0]  s4_sp_exp;
    reg [WORK_W-1:0]     s4_sp_sig;

    always @(posedge clk) begin
        if (!rst_n) begin
            s4_same_sign <= 1'b1; s4_sign_dom <= 1'b0; s4_sticky_aln <= 1'b0;
            s4_exp_dom <= {EW{1'b0}}; s4_sig_dom <= {PROD_W{1'b0}}; s4_sig_oth_aln <= {PROD_W{1'b0}};
            s4_nar_any <= 1'b0; s4_both_zero <= 1'b1; s4_only_c <= 1'b0; s4_only_p <= 1'b0;
            s4_sp_sign <= 1'b0; s4_sp_exp <= {EW{1'b0}}; s4_sp_sig <= {WORK_W{1'b0}}; s4_sp_sticky <= 1'b0;
        end else if (en) begin
            s4_same_sign   <= s3_same_sign;
            s4_sign_dom    <= s3_sign_dom;
            s4_exp_dom     <= s3_exp_dom;
            s4_sig_dom     <= s3_sig_dom;
            s4_sig_oth_aln <= sig_oth_aln;
            s4_sticky_aln  <= sticky_aln;
            s4_nar_any     <= s3_nar_any;
            s4_both_zero   <= s3_both_zero;
            s4_only_c      <= s3_only_c;
            s4_only_p      <= s3_only_p;
            s4_sp_sign     <= s3_sp_sign;
            s4_sp_exp      <= s3_sp_exp;
            s4_sp_sig      <= s3_sp_sig;
            s4_sp_sticky   <= s3_sp_sticky;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 5: Exact Add / Subtract
    // ------------------------------------------------------------------------
    wire [PROD_W:0]      sum_ext    = {1'b0, s4_sig_dom} + {1'b0, s4_sig_oth_aln};
    wire                 carry_add  = sum_ext[PROD_W];
    wire [PROD_W-1:0]    sig_add    = carry_add ? sum_ext[PROD_W:1] : sum_ext[PROD_W-1:0];
    wire signed [EW-1:0] exp_add    = carry_add ? (s4_exp_dom + 1'b1) : s4_exp_dom;
    wire                 sticky_add = carry_add ? (s4_sticky_aln | sum_ext[0]) : s4_sticky_aln;

    wire [PROD_W:0]      diff_ext    = {s4_sig_dom, 1'b0} - {s4_sig_oth_aln, s4_sticky_aln};
    wire [PROD_W-1:0]    diff_mag    = diff_ext[PROD_W:1];
    wire                 diff_sticky = diff_ext[0];

    reg                  s5_same_sign, s5_sign_dom;
    reg signed [EW-1:0]  s5_exp_dom, s5_exp_add;
    reg [PROD_W-1:0]     s5_sig_add, s5_diff_mag;
    reg                  s5_sticky_add, s5_diff_sticky;
    reg                  s5_nar_any, s5_both_zero, s5_only_c, s5_only_p;
    reg                  s5_sp_sign, s5_sp_sticky;
    reg signed [EW-1:0]  s5_sp_exp;
    reg [WORK_W-1:0]     s5_sp_sig;

    always @(posedge clk) begin
        if (!rst_n) begin
            s5_same_sign <= 1'b1; s5_sign_dom <= 1'b0; s5_exp_dom <= {EW{1'b0}};
            s5_sig_add <= {PROD_W{1'b0}}; s5_diff_mag <= {PROD_W{1'b0}};
            s5_exp_add <= {EW{1'b0}}; s5_sticky_add <= 1'b0; s5_diff_sticky <= 1'b0;
            s5_nar_any <= 1'b0; s5_both_zero <= 1'b1; s5_only_c <= 1'b0; s5_only_p <= 1'b0;
            s5_sp_sign <= 1'b0; s5_sp_exp <= {EW{1'b0}}; s5_sp_sig <= {WORK_W{1'b0}}; s5_sp_sticky <= 1'b0;
        end else if (en) begin
            s5_same_sign   <= s4_same_sign;
            s5_sign_dom    <= s4_sign_dom;
            s5_exp_dom     <= s4_exp_dom;
            s5_sig_add     <= sig_add;
            s5_exp_add     <= exp_add;
            s5_sticky_add  <= sticky_add;
            s5_diff_mag    <= diff_mag;
            s5_diff_sticky <= diff_sticky;
            s5_nar_any     <= s4_nar_any;
            s5_both_zero   <= s4_both_zero;
            s5_only_c      <= s4_only_c;
            s5_only_p      <= s4_only_p;
            s5_sp_sign     <= s4_sp_sign;
            s5_sp_exp      <= s4_sp_exp;
            s5_sp_sig      <= s4_sp_sig;
            s5_sp_sticky   <= s4_sp_sticky;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 6: Tree LZC, Post-Cancel Normalize & Special-Case Selection
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;
    posar_lzc #(.WIDTH(PROD_W), .CW(LZ_W)) u_lzc_sub (
        .data_in(s5_diff_mag), .count(lz_sub), .valid(lz_valid)
    );

    wire [PROD_W-1:0]    sig_sub     = s5_diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext  = {{(EW-LZ_W){1'b0}}, lz_sub};
    wire signed [EW-1:0] exp_sub     = s5_exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    wire [PROD_W-1:0]    sig_core    = s5_same_sign ? s5_sig_add    : sig_sub;
    wire signed [EW-1:0] exp_core    = s5_same_sign ? s5_exp_add    : exp_sub;
    wire                 sticky_core = s5_same_sign ? s5_sticky_add : s5_diff_sticky;
    wire                 zero_core   = s5_same_sign ? 1'b0          : sub_is_zero;
    wire                 sign_core   = s5_same_sign ? s5_sign_dom   : (sub_is_zero ? 1'b0 : s5_sign_dom);

    reg                  fin_sign, fin_sticky, fin_zero, fin_nar;
    reg signed [EW-1:0]  fin_exp;
    reg [WORK_W-1:0]     fin_sig;

    always @(*) begin
        if (s5_nar_any) begin
            fin_nar = 1'b1; fin_zero = 1'b0; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s5_both_zero) begin
            fin_nar = 1'b0; fin_zero = 1'b1; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s5_only_c || s5_only_p) begin
            fin_nar = 1'b0; fin_zero = 1'b0; fin_sign = s5_sp_sign;
            fin_exp = s5_sp_exp; fin_sig = s5_sp_sig; fin_sticky = s5_sp_sticky;
        end else begin
            fin_nar = 1'b0; fin_zero = zero_core; fin_sign = sign_core;
            fin_exp = exp_core; fin_sig = sig_core[PROD_W-1 -: WORK_W];
            fin_sticky = sticky_core | (|(sig_core[WORK_W-1:0]));
        end
    end

    reg                  s6_fin_sign, s6_fin_sticky, s6_fin_zero, s6_fin_nar;
    reg signed [EW-1:0]  s6_fin_exp;
    reg [WORK_W-1:0]     s6_fin_sig;

    always @(posedge clk) begin
        if (!rst_n) begin
            s6_fin_sign <= 1'b0; s6_fin_sticky <= 1'b0;
            s6_fin_zero <= 1'b1; s6_fin_nar    <= 1'b0;
            s6_fin_exp  <= {EW{1'b0}}; s6_fin_sig <= {WORK_W{1'b0}};
        end else if (en) begin
            s6_fin_sign   <= fin_sign;
            s6_fin_sticky <= fin_sticky;
            s6_fin_zero   <= fin_zero;
            s6_fin_nar    <= fin_nar;
            s6_fin_exp    <= fin_exp;
            s6_fin_sig    <= fin_sig;
        end
    end

    // ------------------------------------------------------------------------
    // STAGES 7-8: 2-Stage Pipelined RNE Posit Encoder
    // ------------------------------------------------------------------------
    posar_encoder_pipe #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_enc (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (en),
        .sign      (s6_fin_sign),
        .total_exp (s6_fin_exp),
        .sig       (s6_fin_sig),
        .sticky    (s6_fin_sticky),
        .zero_flag (s6_fin_zero),
        .nar_flag  (s6_fin_nar),
        .bits      (result),
        .zero_out  (zero),
        .nar_out   (nar)
    );

endmodule
