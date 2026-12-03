`timescale 1ns/1ps

// ============================================================================
// 3-Stage Pipelined Posit Adder/Subtractor (Zero DSPs, RNE Rounded)
// Matches the 4-clock-edge read cadence of posar_fma_pipe for lockstep
// execution inside the P-CMAC CORDIC datapath.
// ============================================================================

module posar_add_pipe #(
    parameter N      = 32,
    parameter ES     = 2,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire [N-1:0] a_in,
    input  wire [N-1:0] b_in,
    input  wire         sub_sel,
    output wire [N-1:0] result,
    output wire         zero,
    output wire         nar
);

    localparam LZ_W = $clog2(WORK_W + 1);

    // ------------------------------------------------------------------------
    // STAGE 1: Decode Operands A & B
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

    reg                  s1_sign_a, s1_zero_a, s1_nar_a;
    reg signed [EW-1:0]  s1_exp_a;
    reg [WORK_W-1:0]     s1_sig_a;
    reg                  s1_sign_b, s1_zero_b, s1_nar_b;
    reg signed [EW-1:0]  s1_exp_b;
    reg [WORK_W-1:0]     s1_sig_b;
    reg                  s1_sub;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_sign_a <= 1'b0; s1_zero_a <= 1'b1; s1_nar_a <= 1'b0;
            s1_exp_a  <= {EW{1'b0}}; s1_sig_a <= {WORK_W{1'b0}};
            s1_sign_b <= 1'b0; s1_zero_b <= 1'b1; s1_nar_b <= 1'b0;
            s1_exp_b  <= {EW{1'b0}}; s1_sig_b <= {WORK_W{1'b0}};
            s1_sub    <= 1'b0;
        end else begin
            s1_sign_a <= sign_a; s1_zero_a <= zero_a; s1_nar_a <= nar_a;
            s1_exp_a  <= exp_a;  s1_sig_a  <= sig_a;
            s1_sign_b <= sign_b; s1_zero_b <= zero_b; s1_nar_b <= nar_b;
            s1_exp_b  <= exp_b;  s1_sig_b  <= sig_b;
            s1_sub    <= sub_sel;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2: Dominant Compare, Significand Align & Exact Add/Sub
    // ------------------------------------------------------------------------
    wire eff_sign_b = s1_sign_b ^ s1_sub;

    wire a_is_larger = ($signed(s1_exp_a) > $signed(s1_exp_b)) ||
                       ((s1_exp_a == s1_exp_b) && (s1_sig_a >= s1_sig_b));

    wire                 sign_dom = a_is_larger ? s1_sign_a  : eff_sign_b;
    wire signed [EW-1:0] exp_dom  = a_is_larger ? s1_exp_a   : s1_exp_b;
    wire [WORK_W-1:0]    sig_dom  = a_is_larger ? s1_sig_a   : s1_sig_b;

    wire                 sign_oth = a_is_larger ? eff_sign_b : s1_sign_a;
    wire signed [EW-1:0] exp_oth  = a_is_larger ? s1_exp_b   : s1_exp_a;
    wire [WORK_W-1:0]    sig_oth  = a_is_larger ? s1_sig_b   : s1_sig_a;

    wire signed [EW-1:0] diff_exp  = exp_dom - exp_oth;
    wire [EW-1:0]        shift_amt = (diff_exp > (WORK_W + 2)) ? (WORK_W + 2) : diff_exp[EW-1:0];

    wire [(2*WORK_W + 2)-1:0] sig_oth_wide    = {sig_oth, {(WORK_W + 2){1'b0}}} >> shift_amt;
    wire [WORK_W-1:0]         sig_oth_aligned = sig_oth_wide[(2*WORK_W + 2)-1 -: WORK_W];
    wire                      sticky_shifted  = |(sig_oth_wide[WORK_W + 1 : 0]);

    wire same_sign = (sign_dom == sign_oth);

    wire [WORK_W:0]      sum_ext    = {1'b0, sig_dom} + {1'b0, sig_oth_aligned};
    wire                 carry      = sum_ext[WORK_W];
    wire [WORK_W-1:0]    sig_add    = carry ? sum_ext[WORK_W:1] : sum_ext[WORK_W-1:0];
    wire signed [EW-1:0] exp_add    = carry ? (exp_dom + 1'b1) : exp_dom;
    wire                 sticky_add = carry ? (sticky_shifted | sum_ext[0]) : sticky_shifted;

    wire [WORK_W:0]      diff_ext    = {sig_dom, 1'b0} - {sig_oth_aligned, sticky_shifted};
    wire [WORK_W-1:0]    diff_mag    = diff_ext[WORK_W:1];
    wire                 diff_sticky = diff_ext[0];

    reg                  s2_same_sign, s2_sign_dom;
    reg signed [EW-1:0]  s2_exp_dom;
    reg [WORK_W-1:0]     s2_sig_add, s2_diff_mag;
    reg signed [EW-1:0]  s2_exp_add;
    reg                  s2_sticky_add, s2_diff_sticky;
    reg                  s2_nar_any, s2_both_zero, s2_only_a, s2_only_b;
    reg                  s2_sp_sign;
    reg signed [EW-1:0]  s2_sp_exp;
    reg [WORK_W-1:0]     s2_sp_sig;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_same_sign   <= 1'b1; s2_sign_dom   <= 1'b0; s2_exp_dom <= {EW{1'b0}};
            s2_sig_add     <= {WORK_W{1'b0}}; s2_diff_mag <= {WORK_W{1'b0}};
            s2_exp_add     <= {EW{1'b0}}; s2_sticky_add <= 1'b0; s2_diff_sticky <= 1'b0;
            s2_nar_any     <= 1'b0; s2_both_zero <= 1'b1; s2_only_a <= 1'b0; s2_only_b <= 1'b0;
            s2_sp_sign     <= 1'b0; s2_sp_exp <= {EW{1'b0}}; s2_sp_sig <= {WORK_W{1'b0}};
        end else begin
            s2_same_sign   <= same_sign;
            s2_sign_dom    <= sign_dom;
            s2_exp_dom     <= exp_dom;
            s2_sig_add     <= sig_add;
            s2_exp_add     <= exp_add;
            s2_sticky_add  <= sticky_add;
            s2_diff_mag    <= diff_mag;
            s2_diff_sticky <= diff_sticky;
            s2_nar_any     <= s1_nar_a | s1_nar_b;
            s2_both_zero   <= s1_zero_a & s1_zero_b;
            s2_only_b      <= s1_zero_a & ~s1_zero_b;
            s2_only_a      <= s1_zero_b & ~s1_zero_a;
            s2_sp_sign     <= s1_zero_a ? eff_sign_b : s1_sign_a;
            s2_sp_exp      <= s1_zero_a ? s1_exp_b   : s1_exp_a;
            s2_sp_sig      <= s1_zero_a ? s1_sig_b   : s1_sig_a;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3: LZC, Normalize & Special-Case Mux
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;

    posar_lzc #(.WIDTH(WORK_W), .CW(LZ_W)) u_lzc_sub (
        .data_in(s2_diff_mag), .count(lz_sub), .valid(lz_valid)
    );

    wire [WORK_W-1:0]    sig_sub     = s2_diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext  = {{(EW-LZ_W){1'b0}}, lz_sub};
    wire signed [EW-1:0] exp_sub     = s2_exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    wire [WORK_W-1:0]    sig_core    = s2_same_sign ? s2_sig_add    : sig_sub;
    wire signed [EW-1:0] exp_core    = s2_same_sign ? s2_exp_add    : exp_sub;
    wire                 sticky_core = s2_same_sign ? s2_sticky_add : s2_diff_sticky;
    wire                 zero_core   = s2_same_sign ? 1'b0          : sub_is_zero;
    wire                 sign_core   = s2_same_sign ? s2_sign_dom   : (sub_is_zero ? 1'b0 : s2_sign_dom);

    reg                  fin_sign, fin_sticky, fin_zero, fin_nar;
    reg signed [EW-1:0]  fin_exp;
    reg [WORK_W-1:0]     fin_sig;

    always @(*) begin
        if (s2_nar_any) begin
            fin_nar = 1'b1; fin_zero = 1'b0; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s2_both_zero) begin
            fin_nar = 1'b0; fin_zero = 1'b1; fin_sign = 1'b0;
            fin_exp = {EW{1'b0}}; fin_sig = {WORK_W{1'b0}}; fin_sticky = 1'b0;
        end else if (s2_only_a || s2_only_b) begin
            fin_nar = 1'b0; fin_zero = 1'b0; fin_sign = s2_sp_sign;
            fin_exp = s2_sp_exp; fin_sig = s2_sp_sig; fin_sticky = 1'b0;
        end else begin
            fin_nar = 1'b0; fin_zero = zero_core; fin_sign = sign_core;
            fin_exp = exp_core; fin_sig = sig_core; fin_sticky = sticky_core;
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
    // OUTPUT STAGE: RNE Posit Encoder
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
