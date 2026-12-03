`timescale 1ns/1ps

// ============================================================================
// 9-Stage High-Fmax, Low-Power Pipelined Posit Adder/Subtractor (Zero DSPs)
// Matches the 9-clock-edge latency of posar_fma_pipe for lockstep execution
// inside the P-CMAC CORDIC datapath, with clock enable `en` gating.
// ============================================================================

module posar_add_pipe #(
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

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_sign_a <= 1'b0; s1_zero_a <= 1'b1; s1_nar_a <= 1'b0;
            s1_exp_a  <= {EW{1'b0}}; s1_sig_a <= {WORK_W{1'b0}};
            s1_sign_b <= 1'b0; s1_zero_b <= 1'b1; s1_nar_b <= 1'b0;
            s1_exp_b  <= {EW{1'b0}}; s1_sig_b <= {WORK_W{1'b0}};
            s1_sub    <= 1'b0;
        end else if (en) begin
            s1_sign_a <= sign_a; s1_zero_a <= zero_a; s1_nar_a <= nar_a;
            s1_exp_a  <= exp_a;  s1_sig_a  <= sig_a;
            s1_sign_b <= sign_b; s1_zero_b <= zero_b; s1_nar_b <= nar_b;
            s1_exp_b  <= exp_b;  s1_sig_b  <= sig_b;
            s1_sub    <= sub_sel;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2A: Dominant Compare
    // ------------------------------------------------------------------------
    wire eff_sign_b = s1_sign_b ^ s1_sub;

    wire a_is_larger = ($signed(s1_exp_a) > $signed(s1_exp_b)) ||
                       ((s1_exp_a == s1_exp_b) && (s1_sig_a >= s1_sig_b));

    reg                  s2a_a_larger, s2a_eff_sb;
    reg                  s2a_sign_a, s2a_zero_a, s2a_nar_a, s2a_zero_b, s2a_nar_b;
    reg signed [EW-1:0]  s2a_exp_a, s2a_exp_b;
    reg [WORK_W-1:0]     s2a_sig_a, s2a_sig_b;

    always @(posedge clk) begin
        if (!rst_n) begin
            s2a_a_larger <= 1'b1; s2a_eff_sb <= 1'b0;
            s2a_sign_a <= 1'b0; s2a_zero_a <= 1'b1; s2a_nar_a <= 1'b0;
            s2a_zero_b <= 1'b1; s2a_nar_b <= 1'b0;
            s2a_exp_a <= {EW{1'b0}}; s2a_exp_b <= {EW{1'b0}};
            s2a_sig_a <= {WORK_W{1'b0}}; s2a_sig_b <= {WORK_W{1'b0}};
        end else if (en) begin
            s2a_a_larger <= a_is_larger;
            s2a_eff_sb   <= eff_sign_b;
            s2a_sign_a   <= s1_sign_a;
            s2a_zero_a   <= s1_zero_a;
            s2a_nar_a    <= s1_nar_a;
            s2a_zero_b   <= s1_zero_b;
            s2a_nar_b    <= s1_nar_b;
            s2a_exp_a    <= s1_exp_a;
            s2a_exp_b    <= s1_exp_b;
            s2a_sig_a    <= s1_sig_a;
            s2a_sig_b    <= s1_sig_b;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2B: Operand Swap & Exponent Difference
    // ------------------------------------------------------------------------
    wire                 sign_dom  = s2a_a_larger ? s2a_sign_a : s2a_eff_sb;
    wire signed [EW-1:0] exp_dom   = s2a_a_larger ? s2a_exp_a  : s2a_exp_b;
    wire [WORK_W-1:0]    sig_dom   = s2a_a_larger ? s2a_sig_a  : s2a_sig_b;

    wire                 sign_oth  = s2a_a_larger ? s2a_eff_sb : s2a_sign_a;
    wire signed [EW-1:0] exp_oth   = s2a_a_larger ? s2a_exp_b  : s2a_exp_a;
    wire [WORK_W-1:0]    sig_oth   = s2a_a_larger ? s2a_sig_b  : s2a_sig_a;

    wire signed [EW-1:0] diff_exp  = exp_dom - exp_oth;
    wire [EW-1:0]        shift_amt = (diff_exp > (WORK_W + 2)) ? (WORK_W + 2) : diff_exp[EW-1:0];

    reg                  s2_same_sign, s2_sign_dom;
    reg signed [EW-1:0]  s2_exp_dom, s2_sp_exp;
    reg [WORK_W-1:0]     s2_sig_dom, s2_sig_oth, s2_sp_sig;
    reg [EW-1:0]         s2_shift_amt;
    reg                  s2_nar_any, s2_both_zero, s2_only_a, s2_only_b, s2_sp_sign;

    always @(posedge clk) begin
        if (!rst_n) begin
            s2_same_sign <= 1'b1; s2_sign_dom <= 1'b0; s2_exp_dom <= {EW{1'b0}};
            s2_sig_dom <= {WORK_W{1'b0}}; s2_sig_oth <= {WORK_W{1'b0}}; s2_shift_amt <= {EW{1'b0}};
            s2_nar_any <= 1'b0; s2_both_zero <= 1'b1; s2_only_a <= 1'b0; s2_only_b <= 1'b0;
            s2_sp_sign <= 1'b0; s2_sp_exp <= {EW{1'b0}}; s2_sp_sig <= {WORK_W{1'b0}};
        end else if (en) begin
            s2_same_sign <= (sign_dom == sign_oth);
            s2_sign_dom  <= sign_dom;
            s2_exp_dom   <= exp_dom;
            s2_sig_dom   <= sig_dom;
            s2_sig_oth   <= sig_oth;
            s2_shift_amt <= shift_amt;
            s2_nar_any   <= s2a_nar_a | s2a_nar_b;
            s2_both_zero <= s2a_zero_a & s2a_zero_b;
            s2_only_b    <= s2a_zero_a & ~s2a_zero_b;
            s2_only_a    <= s2a_zero_b & ~s2a_zero_a;
            s2_sp_sign   <= s2a_zero_a ? s2a_eff_sb : s2a_sign_a;
            s2_sp_exp    <= s2a_zero_a ? s2a_exp_b  : s2a_exp_a;
            s2_sp_sig    <= s2a_zero_a ? s2a_sig_b  : s2a_sig_a;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3: Significand Alignment Shift
    // ------------------------------------------------------------------------
    wire [(2*WORK_W + 2)-1:0] sig_oth_wide    = {s2_sig_oth, {(WORK_W + 2){1'b0}}} >> s2_shift_amt;
    wire [WORK_W-1:0]         sig_oth_aligned = sig_oth_wide[(2*WORK_W + 2)-1 -: WORK_W];
    wire                      sticky_shifted  = |(sig_oth_wide[WORK_W + 1 : 0]);

    reg                  s3_same_sign, s3_sign_dom, s3_sticky_shifted;
    reg signed [EW-1:0]  s3_exp_dom, s3_sp_exp;
    reg [WORK_W-1:0]     s3_sig_dom, s3_sig_oth_aln, s3_sp_sig;
    reg                  s3_nar_any, s3_both_zero, s3_only_a, s3_only_b, s3_sp_sign;

    always @(posedge clk) begin
        if (!rst_n) begin
            s3_same_sign <= 1'b1; s3_sign_dom <= 1'b0; s3_sticky_shifted <= 1'b0;
            s3_exp_dom <= {EW{1'b0}}; s3_sig_dom <= {WORK_W{1'b0}}; s3_sig_oth_aln <= {WORK_W{1'b0}};
            s3_nar_any <= 1'b0; s3_both_zero <= 1'b1; s3_only_a <= 1'b0; s3_only_b <= 1'b0;
            s3_sp_sign <= 1'b0; s3_sp_exp <= {EW{1'b0}}; s3_sp_sig <= {WORK_W{1'b0}};
        end else if (en) begin
            s3_same_sign      <= s2_same_sign;
            s3_sign_dom       <= s2_sign_dom;
            s3_exp_dom        <= s2_exp_dom;
            s3_sig_dom        <= s2_sig_dom;
            s3_sig_oth_aln    <= sig_oth_aligned;
            s3_sticky_shifted <= sticky_shifted;
            s3_nar_any        <= s2_nar_any;
            s3_both_zero      <= s2_both_zero;
            s3_only_a         <= s2_only_a;
            s3_only_b         <= s2_only_b;
            s3_sp_sign        <= s2_sp_sign;
            s3_sp_exp         <= s2_sp_exp;
            s3_sp_sig         <= s2_sp_sig;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 4: Exact Add / Subtract
    // ------------------------------------------------------------------------
    wire [WORK_W:0]      sum_ext    = {1'b0, s3_sig_dom} + {1'b0, s3_sig_oth_aln};
    wire                 carry      = sum_ext[WORK_W];
    wire [WORK_W-1:0]    sig_add    = carry ? sum_ext[WORK_W:1] : sum_ext[WORK_W-1:0];
    wire signed [EW-1:0] exp_add    = carry ? (s3_exp_dom + 1'b1) : s3_exp_dom;
    wire                 sticky_add = carry ? (s3_sticky_shifted | sum_ext[0]) : s3_sticky_shifted;

    wire [WORK_W:0]      diff_ext    = {s3_sig_dom, 1'b0} - {s3_sig_oth_aln, s3_sticky_shifted};
    wire [WORK_W-1:0]    diff_mag    = diff_ext[WORK_W:1];
    wire                 diff_sticky = diff_ext[0];

    reg                  s4_same_sign, s4_sign_dom;
    reg signed [EW-1:0]  s4_exp_dom, s4_exp_add, s4_sp_exp;
    reg [WORK_W-1:0]     s4_sig_add, s4_diff_mag, s4_sp_sig;
    reg                  s4_sticky_add, s4_diff_sticky;
    reg                  s4_nar_any, s4_both_zero, s4_only_a, s4_only_b, s4_sp_sign;

    always @(posedge clk) begin
        if (!rst_n) begin
            s4_same_sign <= 1'b1; s4_sign_dom <= 1'b0; s4_exp_dom <= {EW{1'b0}};
            s4_sig_add <= {WORK_W{1'b0}}; s4_diff_mag <= {WORK_W{1'b0}};
            s4_exp_add <= {EW{1'b0}}; s4_sticky_add <= 1'b0; s4_diff_sticky <= 1'b0;
            s4_nar_any <= 1'b0; s4_both_zero <= 1'b1; s4_only_a <= 1'b0; s4_only_b <= 1'b0;
            s4_sp_sign <= 1'b0; s4_sp_exp <= {EW{1'b0}}; s4_sp_sig <= {WORK_W{1'b0}};
        end else if (en) begin
            s4_same_sign   <= s3_same_sign;
            s4_sign_dom    <= s3_sign_dom;
            s4_exp_dom     <= s3_exp_dom;
            s4_sig_add     <= sig_add;
            s4_exp_add     <= exp_add;
            s4_sticky_add  <= sticky_add;
            s4_diff_mag    <= diff_mag;
            s4_diff_sticky <= diff_sticky;
            s4_nar_any     <= s3_nar_any;
            s4_both_zero   <= s3_both_zero;
            s4_only_a      <= s3_only_a;
            s4_only_b      <= s3_only_b;
            s4_sp_sign     <= s3_sp_sign;
            s4_sp_exp      <= s3_sp_exp;
            s4_sp_sig      <= s3_sp_sig;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 5: Tree LZC & Normalize Shift
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;

    posar_lzc #(.WIDTH(WORK_W), .CW(LZ_W)) u_lzc_sub (
        .data_in(s4_diff_mag), .count(lz_sub), .valid(lz_valid)
    );

    wire [WORK_W-1:0]    sig_sub     = s4_diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext  = {{(EW-LZ_W){1'b0}}, lz_sub};
    wire signed [EW-1:0] exp_sub     = s4_exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    reg                  s5_same_sign, s5_sign_dom, s5_sub_zero;
    reg signed [EW-1:0]  s5_exp_add, s5_exp_sub, s5_sp_exp;
    reg [WORK_W-1:0]     s5_sig_add, s5_sig_sub, s5_sp_sig;
    reg                  s5_sticky_add, s5_diff_sticky;
    reg                  s5_nar_any, s5_both_zero, s5_only_a, s5_only_b, s5_sp_sign;

    always @(posedge clk) begin
        if (!rst_n) begin
            s5_same_sign <= 1'b1; s5_sign_dom <= 1'b0; s5_sub_zero <= 1'b1;
            s5_exp_add <= {EW{1'b0}}; s5_exp_sub <= {EW{1'b0}}; s5_sp_exp <= {EW{1'b0}};
            s5_sig_add <= {WORK_W{1'b0}}; s5_sig_sub <= {WORK_W{1'b0}}; s5_sp_sig <= {WORK_W{1'b0}};
            s5_sticky_add <= 1'b0; s5_diff_sticky <= 1'b0;
            s5_nar_any <= 1'b0; s5_both_zero <= 1'b1; s5_only_a <= 1'b0; s5_only_b <= 1'b0; s5_sp_sign <= 1'b0;
        end else if (en) begin
            s5_same_sign   <= s4_same_sign;
            s5_sign_dom    <= s4_sign_dom;
            s5_sub_zero    <= sub_is_zero;
            s5_exp_add     <= s4_exp_add;
            s5_exp_sub     <= exp_sub;
            s5_sig_add     <= s4_sig_add;
            s5_sig_sub     <= sig_sub;
            s5_sticky_add  <= s4_sticky_add;
            s5_diff_sticky <= s4_diff_sticky;
            s5_nar_any     <= s4_nar_any;
            s5_both_zero   <= s4_both_zero;
            s5_only_a      <= s4_only_a;
            s5_only_b      <= s4_only_b;
            s5_sp_sign     <= s4_sp_sign;
            s5_sp_exp      <= s4_sp_exp;
            s5_sp_sig      <= s4_sp_sig;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 6: Special-Case Mux
    // ------------------------------------------------------------------------
    wire [WORK_W-1:0]    sig_core    = s5_same_sign ? s5_sig_add    : s5_sig_sub;
    wire signed [EW-1:0] exp_core    = s5_same_sign ? s5_exp_add    : s5_exp_sub;
    wire                 sticky_core = s5_same_sign ? s5_sticky_add : s5_diff_sticky;
    wire                 zero_core   = s5_same_sign ? 1'b0          : s5_sub_zero;
    wire                 sign_core   = s5_same_sign ? s5_sign_dom   : (s5_sub_zero ? 1'b0 : s5_sign_dom);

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
        end else if (s5_only_a || s5_only_b) begin
            fin_nar = 1'b0; fin_zero = 1'b0; fin_sign = s5_sp_sign;
            fin_exp = s5_sp_exp; fin_sig = s5_sp_sig; fin_sticky = 1'b0;
        end else begin
            fin_nar = 1'b0; fin_zero = zero_core; fin_sign = sign_core;
            fin_exp = exp_core; fin_sig = sig_core; fin_sticky = sticky_core;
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
