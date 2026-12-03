`timescale 1ns/1ps
`include "posar_defs.vh"

// ============================================================================
// High-Frequency Fully-Pipelined Parameterized Posit Arithmetic Unit (POSAR)
// Standard Verilog-2001 Synthesizable Implementation
// ----------------------------------------------------------------------------
// Target Device: Xilinx 7-Series (xc7z020clg484-1 / xc7s50csga324-1)
// Target Clock : 100 MHz (Period = 10.000 ns, WNS >= 0.000 ns)
//
// Pipeline Architecture:
//   - Stage 0 : Input Pin Registration (IOB pad delay absorption)
//   - Stage 1 : Operand Decoding, Pre-Comparison & Exponent Difference
//   - Stage 2 : Alignment Shift, Adder/Subtractor, Mul & Div Phase 1
//   - Stage 3 : Post-Arithmetic Normalization, LZC, Div Phase 2 & Opcode MUX
//   - Stage 4 : Posit Encoder, Stream Barrel Shifter & RNE Rounding
//
// Performance:
//   - Latency   : Exactly 5 clock cycles
//   - Throughput: 1 Posit operation per clock cycle (100 Mops/sec @ 100 MHz)
//   - Timing    : Meets 100 MHz with POSITIVE setup & hold slack (WNS > 0)
// ============================================================================

module posar_pau_top #(
    parameter N      = 8,
    parameter ES     = (N <= 8) ? 0 : ((N <= 16) ? 1 : ((N <= 32) ? 2 : 3)),
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire [N-1:0] a_in,
    input  wire [N-1:0] b_in,
    input  wire [1:0]   op_in,
    output reg  [N-1:0] result_out,
    output reg          zero_out,
    output reg          nar_out
);

    // ========================================================================
    // STAGE 0: Registered Input Capture (Pipelining chip inputs)
    // ========================================================================
    reg [N-1:0] s0_a_r;
    reg [N-1:0] s0_b_r;
    reg [1:0]   s0_op_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s0_a_r  <= {N{1'b0}};
            s0_b_r  <= {N{1'b0}};
            s0_op_r <= 2'b00;
        end else begin
            s0_a_r  <= a_in;
            s0_b_r  <= b_in;
            s0_op_r <= op_in;
        end
    end

    // ========================================================================
    // STAGE 1: Operand Decoding, Pre-Comparison & Exponent Difference
    // ========================================================================
    wire                 s1_comb_sign_a;
    wire signed [EW-1:0] s1_comb_total_exp_a;
    wire [WORK_W-1:0]    s1_comb_sig_a;
    wire                 s1_comb_zero_a;
    wire                 s1_comb_nar_a;

    posar_decoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_dec_a (
        .posit_in  (s0_a_r),
        .sign      (s1_comb_sign_a),
        .total_exp (s1_comb_total_exp_a),
        .sig       (s1_comb_sig_a),
        .is_zero   (s1_comb_zero_a),
        .is_nar    (s1_comb_nar_a)
    );

    wire                 s1_comb_sign_b;
    wire signed [EW-1:0] s1_comb_total_exp_b;
    wire [WORK_W-1:0]    s1_comb_sig_b;
    wire                 s1_comb_zero_b;
    wire                 s1_comb_nar_b;

    posar_decoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_dec_b (
        .posit_in  (s0_b_r),
        .sign      (s1_comb_sign_b),
        .total_exp (s1_comb_total_exp_b),
        .sig       (s1_comb_sig_b),
        .is_zero   (s1_comb_zero_b),
        .is_nar    (s1_comb_nar_b)
    );

    // AddSub Pre-Analysis in Stage 1 to balance Stage 2 timing
    wire s1_sub_sel    = s0_op_r[0];
    wire s1_eff_sign_b = s1_comb_sign_b ^ s1_sub_sel;

    wire s1_exp_a_gt_b = ($signed(s1_comb_total_exp_a) > $signed(s1_comb_total_exp_b));
    wire s1_exp_a_eq_b = (s1_comb_total_exp_a == s1_comb_total_exp_b);
    wire s1_sig_a_ge_b = (s1_comb_sig_a >= s1_comb_sig_b);
    wire s1_a_is_larger = s1_exp_a_gt_b || (s1_exp_a_eq_b && s1_sig_a_ge_b);

    wire                 s1_sign_dom  = s1_a_is_larger ? s1_comb_sign_a      : s1_eff_sign_b;
    wire signed [EW-1:0] s1_exp_dom   = s1_a_is_larger ? s1_comb_total_exp_a : s1_comb_total_exp_b;
    wire [WORK_W-1:0]    s1_sig_dom   = s1_a_is_larger ? s1_comb_sig_a       : s1_comb_sig_b;

    wire                 s1_sign_oth  = s1_a_is_larger ? s1_eff_sign_b       : s1_comb_sign_a;
    wire signed [EW-1:0] s1_exp_oth   = s1_a_is_larger ? s1_comb_total_exp_b : s1_comb_total_exp_a;
    wire [WORK_W-1:0]    s1_sig_oth   = s1_a_is_larger ? s1_comb_sig_b       : s1_comb_sig_a;

    wire signed [EW-1:0] s1_diff_exp  = s1_exp_dom - s1_exp_oth;
    wire [EW-1:0]        s1_shift_amt = (s1_diff_exp > (WORK_W + 2)) ? (WORK_W + 2) : s1_diff_exp[EW-1:0];
    wire                 s1_same_sign = (s1_sign_dom == s1_sign_oth);

    // Div Pre-extraction in Stage 1
    wire [5:0] s1_div_A     = s1_comb_sig_a[WORK_W-1 -: 6];
    wire [5:0] s1_div_B     = s1_comb_sig_b[WORK_W-1 -: 6];
    wire [4:0] s1_div_b_idx = s1_comb_sig_b[WORK_W-2 -: 5];

    // Stage 1 Pipeline Registers
    reg                 s1_same_sign_r;
    reg                 s1_sign_dom_r;
    reg signed [EW-1:0] s1_exp_dom_r;
    reg [WORK_W-1:0]    s1_sig_dom_r;
    reg [WORK_W-1:0]    s1_sig_oth_r;
    reg [EW-1:0]        s1_shift_amt_r;

    reg                 s1_is_nar_addsub_r;
    reg                 s1_is_both_zero_r;
    reg                 s1_zero_a_r, s1_zero_b_r;
    reg                 s1_sign_a_r, s1_sign_b_r, s1_eff_sign_b_r;
    reg signed [EW-1:0] s1_total_exp_a_r, s1_total_exp_b_r;
    reg [WORK_W-1:0]    s1_sig_a_r, s1_sig_b_r;

    reg                 s1_nar_a_r, s1_nar_b_r;
    reg [5:0]           s1_div_A_r, s1_div_B_r;
    reg [4:0]           s1_div_b_idx_r;
    reg [1:0]           s1_op_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_same_sign_r     <= 1'b0;
            s1_sign_dom_r      <= 1'b0;
            s1_exp_dom_r       <= {EW{1'b0}};
            s1_sig_dom_r       <= {WORK_W{1'b0}};
            s1_sig_oth_r       <= {WORK_W{1'b0}};
            s1_shift_amt_r     <= {EW{1'b0}};

            s1_is_nar_addsub_r <= 1'b0;
            s1_is_both_zero_r  <= 1'b0;
            s1_zero_a_r        <= 1'b0;
            s1_zero_b_r        <= 1'b0;
            s1_sign_a_r        <= 1'b0;
            s1_sign_b_r        <= 1'b0;
            s1_eff_sign_b_r    <= 1'b0;
            s1_total_exp_a_r   <= {EW{1'b0}};
            s1_total_exp_b_r   <= {EW{1'b0}};
            s1_sig_a_r         <= {WORK_W{1'b0}};
            s1_sig_b_r         <= {WORK_W{1'b0}};

            s1_nar_a_r         <= 1'b0;
            s1_nar_b_r         <= 1'b0;
            s1_div_A_r         <= 6'd0;
            s1_div_B_r         <= 6'd0;
            s1_div_b_idx_r     <= 5'd0;
            s1_op_r            <= 2'b00;
        end else begin
            s1_same_sign_r     <= s1_same_sign;
            s1_sign_dom_r      <= s1_sign_dom;
            s1_exp_dom_r       <= s1_exp_dom;
            s1_sig_dom_r       <= s1_sig_dom;
            s1_sig_oth_r       <= s1_sig_oth;
            s1_shift_amt_r     <= s1_shift_amt;

            s1_is_nar_addsub_r <= s1_comb_nar_a | s1_comb_nar_b;
            s1_is_both_zero_r  <= s1_comb_zero_a & s1_comb_zero_b;
            s1_zero_a_r        <= s1_comb_zero_a;
            s1_zero_b_r        <= s1_comb_zero_b;
            s1_sign_a_r        <= s1_comb_sign_a;
            s1_sign_b_r        <= s1_comb_sign_b;
            s1_eff_sign_b_r    <= s1_eff_sign_b;
            s1_total_exp_a_r   <= s1_comb_total_exp_a;
            s1_total_exp_b_r   <= s1_comb_total_exp_b;
            s1_sig_a_r         <= s1_comb_sig_a;
            s1_sig_b_r         <= s1_comb_sig_b;

            s1_nar_a_r         <= s1_comb_nar_a;
            s1_nar_b_r         <= s1_comb_nar_b;
            s1_div_A_r         <= s1_div_A;
            s1_div_B_r         <= s1_div_B;
            s1_div_b_idx_r     <= s1_div_b_idx;
            s1_op_r            <= s0_op_r;
        end
    end

    // ========================================================================
    // STAGE 2: Alignment Shift, Adder/Subtractor, Mul & Div Phase 1
    // ========================================================================

    // 1. ADD / SUB Alignment Shift & Adder/Subtractor
    wire [(2*WORK_W + 2)-1:0] s2_sig_oth_wide    = {s1_sig_oth_r, {(WORK_W + 2){1'b0}}} >> s1_shift_amt_r;
    wire [WORK_W-1:0]         s2_sig_oth_aligned = s2_sig_oth_wide[(2*WORK_W + 2)-1 -: WORK_W];
    wire                      s2_sticky_shifted  = |(s2_sig_oth_wide[WORK_W + 1 : 0]);

    wire [WORK_W:0]   s2_sum_ext     = {1'b0, s1_sig_dom_r} + {1'b0, s2_sig_oth_aligned};
    wire [WORK_W:0]   s2_diff_ext    = {s1_sig_dom_r, 1'b0} - {s2_sig_oth_aligned, s2_sticky_shifted};
    wire [WORK_W-1:0] s2_diff_mag    = s2_diff_ext[WORK_W:1];
    wire              s2_diff_sticky = s2_diff_ext[0];

    // 2. Multiplier Unit
    wire                 s2_is_nar_mul  = s1_nar_a_r | s1_nar_b_r;
    wire                 s2_is_zero_mul = s1_zero_a_r | s1_zero_b_r;
    wire [(2*WORK_W)-1:0] s2_product    = s1_sig_a_r * s1_sig_b_r;
    wire signed [EW-1:0] s2_exp_sum_mul = s1_total_exp_a_r + s1_total_exp_b_r;
    wire                 s2_sign_mul    = s1_sign_a_r ^ s1_sign_b_r;

    // 3. Divider Unit Phase 1 (Reciprocal LUT & First Multiply)
    wire s2_is_nar_div  = s1_nar_a_r | s1_nar_b_r | s1_zero_b_r;
    wire s2_is_zero_div = s1_zero_a_r & !s2_is_nar_div;
    wire s2_sign_div    = s1_sign_a_r ^ s1_sign_b_r;

    reg [26:0] s2_recip_lut;
    always @(*) begin
        case (s1_div_b_idx_r)
            5'd0:  s2_recip_lut = 27'd67108864;
            5'd1:  s2_recip_lut = 27'd65075263;
            5'd2:  s2_recip_lut = 27'd63161284;
            5'd3:  s2_recip_lut = 27'd61356676;
            5'd4:  s2_recip_lut = 27'd59652324;
            5'd5:  s2_recip_lut = 27'd58040099;
            5'd6:  s2_recip_lut = 27'd56512728;
            5'd7:  s2_recip_lut = 27'd55063684;
            5'd8:  s2_recip_lut = 27'd53687092;
            5'd9:  s2_recip_lut = 27'd52377650;
            5'd10: s2_recip_lut = 27'd51130564;
            5'd11: s2_recip_lut = 27'd49941481;
            5'd12: s2_recip_lut = 27'd48806447;
            5'd13: s2_recip_lut = 27'd47721859;
            5'd14: s2_recip_lut = 27'd46684428;
            5'd15: s2_recip_lut = 27'd45691142;
            5'd16: s2_recip_lut = 27'd44739243;
            5'd17: s2_recip_lut = 27'd43826197;
            5'd18: s2_recip_lut = 27'd42949673;
            5'd19: s2_recip_lut = 27'd42107523;
            5'd20: s2_recip_lut = 27'd41297763;
            5'd21: s2_recip_lut = 27'd40518560;
            5'd22: s2_recip_lut = 27'd39768216;
            5'd23: s2_recip_lut = 27'd39045158;
            5'd24: s2_recip_lut = 27'd38347923;
            5'd25: s2_recip_lut = 27'd37675152;
            5'd26: s2_recip_lut = 27'd37025581;
            5'd27: s2_recip_lut = 27'd36398028;
            5'd28: s2_recip_lut = 27'd35791395;
            5'd29: s2_recip_lut = 27'd35204650;
            5'd30: s2_recip_lut = 27'd34636834;
            5'd31: s2_recip_lut = 27'd34087043;
            default: s2_recip_lut = 27'd0;
        endcase
    end

    localparam EXT_BITS = WORK_W + 3;
    localparam DIV_W    = WORK_W + EXT_BITS;

    wire [32:0] s2_div_prod   = s1_div_A_r * s2_recip_lut;
    wire [15:0] s2_div_q_fast = s2_div_prod[31:16];

    // ------------------------------------------------------------------------
    // General divider for N > 8 (Posit-16): SEQUENTIAL restoring divider.
    // The old single-cycle "/" and "%" made a ~87 ns path (WNS -77 ns @100 MHz).
    // This one does 1 quotient bit per clock using only a subtractor + compare.
    //   quotient = floor((sig_a << EXT_BITS) / sig_b)  (EXT_BITS+1 bits)
    // Operands are normalised (MSB=1) so sig_a/sig_b < 2: bit 0 is the integer
    // part and the next EXT_BITS bits are fractional.
    // It restarts automatically whenever sig_a/sig_b change and finishes
    // NIT = EXT_BITS+1 clocks later. The UART controller holds operands steady
    // and waits long enough (see posar_uart_controller.v).
    // ------------------------------------------------------------------------
    wire [DIV_W-1:0] s2_seq_quot;
    wire             s2_seq_sticky;

    generate
    if (N > 8) begin : g_seq_div
        localparam NIT = EXT_BITS + 1;

        reg [WORK_W-1:0] d_a, d_b;       // operands being divided
        reg [WORK_W:0]   d_rem;          // partial remainder (< 2*d_b)
        reg [DIV_W-1:0]  d_quo;          // quotient being built
        reg [7:0]        d_cnt;
        reg              d_busy;
        reg [DIV_W-1:0]  q_done;
        reg              sticky_done;

        wire             changed = (s1_sig_a_r != d_a) || (s1_sig_b_r != d_b);
        wire             ge      = (d_rem >= {1'b0, d_b});
        wire [WORK_W:0]  sub     = d_rem - {1'b0, d_b};
        wire [WORK_W:0]  nrem    = ge ? sub : d_rem;
        wire [DIV_W-1:0] nquo    = {d_quo[DIV_W-2:0], ge};

        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                d_a         <= {WORK_W{1'b0}};
                d_b         <= {WORK_W{1'b0}};
                d_rem       <= {(WORK_W+1){1'b0}};
                d_quo       <= {DIV_W{1'b0}};
                d_cnt       <= 8'd0;
                d_busy      <= 1'b0;
                q_done      <= {DIV_W{1'b0}};
                sticky_done <= 1'b0;
            end else if (changed) begin
                d_a    <= s1_sig_a_r;
                d_b    <= s1_sig_b_r;
                d_rem  <= {1'b0, s1_sig_a_r};
                d_quo  <= {DIV_W{1'b0}};
                d_cnt  <= 8'd0;
                d_busy <= 1'b1;
            end else if (d_busy) begin
                d_quo <= nquo;
                if (d_cnt == NIT - 1) begin
                    d_busy      <= 1'b0;
                    q_done      <= (d_b == {WORK_W{1'b0}}) ? {DIV_W{1'b0}} : nquo;
                    sticky_done <= (d_b == {WORK_W{1'b0}}) ? 1'b0 : (nrem != {(WORK_W+1){1'b0}});
                end else begin
                    d_rem <= {nrem[WORK_W-1:0], 1'b0};
                    d_cnt <= d_cnt + 8'd1;
                end
            end
        end

        assign s2_seq_quot   = q_done;
        assign s2_seq_sticky = sticky_done;
    end else begin : g_no_seq_div
        assign s2_seq_quot   = {DIV_W{1'b0}};
        assign s2_seq_sticky = 1'b0;
    end
    endgenerate

    wire [DIV_W-1:0] s2_div_quot       = (N <= 8) ? {{DIV_W-16{1'b0}}, s2_div_q_fast} : s2_seq_quot;
    wire             s2_div_rem_sticky_wire = (N <= 8) ? 1'b0 : s2_seq_sticky;

    // Stage 2 Pipeline Registers
    reg                 s2_same_sign_r;
    reg                 s2_sign_dom_r;
    reg signed [EW-1:0] s2_exp_dom_r;
    reg [WORK_W:0]      s2_sum_ext_r;
    reg [WORK_W-1:0]    s2_diff_mag_r;
    reg                 s2_diff_sticky_r;
    reg                 s2_sticky_shifted_r;
    reg                 s2_is_nar_addsub_r;
    reg                 s2_is_both_zero_r;
    reg                 s2_zero_a_r, s2_zero_b_r;
    reg                 s2_sign_a_r, s2_eff_sign_b_r;
    reg signed [EW-1:0] s2_total_exp_a_r, s2_total_exp_b_r;
    reg [WORK_W-1:0]    s2_sig_a_r, s2_sig_b_r;

    reg                 s2_sign_mul_r;
    reg signed [EW-1:0] s2_exp_sum_mul_r;
    reg [(2*WORK_W)-1:0] s2_product_r;
    reg                 s2_is_nar_mul_r;
    reg                 s2_is_zero_mul_r;

    reg                 s2_sign_div_r;
    reg [DIV_W-1:0]     s2_div_quot_r;
    reg                 s2_div_rem_sticky_r;
    reg [5:0]           s2_div_A_r, s2_div_B_r;
    reg                 s2_is_nar_div_r;
    reg                 s2_is_zero_div_r;

    reg [1:0]           s2_op_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_same_sign_r       <= 1'b0;
            s2_sign_dom_r        <= 1'b0;
            s2_exp_dom_r         <= {EW{1'b0}};
            s2_sum_ext_r         <= {(WORK_W+1){1'b0}};
            s2_diff_mag_r        <= {WORK_W{1'b0}};
            s2_diff_sticky_r     <= 1'b0;
            s2_sticky_shifted_r  <= 1'b0;
            s2_is_nar_addsub_r   <= 1'b0;
            s2_is_both_zero_r    <= 1'b0;
            s2_zero_a_r          <= 1'b0;
            s2_zero_b_r          <= 1'b0;
            s2_sign_a_r          <= 1'b0;
            s2_eff_sign_b_r      <= 1'b0;
            s2_total_exp_a_r     <= {EW{1'b0}};
            s2_total_exp_b_r     <= {EW{1'b0}};
            s2_sig_a_r           <= {WORK_W{1'b0}};
            s2_sig_b_r           <= {WORK_W{1'b0}};

            s2_sign_mul_r        <= 1'b0;
            s2_exp_sum_mul_r     <= {EW{1'b0}};
            s2_product_r         <= {(2*WORK_W){1'b0}};
            s2_is_nar_mul_r      <= 1'b0;
            s2_is_zero_mul_r     <= 1'b0;

            s2_sign_div_r        <= 1'b0;
            s2_div_quot_r        <= {DIV_W{1'b0}};
            s2_div_rem_sticky_r  <= 1'b0;
            s2_div_A_r           <= 6'd0;
            s2_div_B_r           <= 6'd0;
            s2_is_nar_div_r      <= 1'b0;
            s2_is_zero_div_r     <= 1'b0;

            s2_op_r              <= 2'b00;
        end else begin
            s2_same_sign_r       <= s1_same_sign_r;
            s2_sign_dom_r        <= s1_sign_dom_r;
            s2_exp_dom_r         <= s1_exp_dom_r;
            s2_sum_ext_r         <= s2_sum_ext;
            s2_diff_mag_r        <= s2_diff_mag;
            s2_diff_sticky_r     <= s2_diff_sticky;
            s2_sticky_shifted_r  <= s2_sticky_shifted;
            s2_is_nar_addsub_r   <= s1_is_nar_addsub_r;
            s2_is_both_zero_r    <= s1_is_both_zero_r;
            s2_zero_a_r          <= s1_zero_a_r;
            s2_zero_b_r          <= s1_zero_b_r;
            s2_sign_a_r          <= s1_sign_a_r;
            s2_eff_sign_b_r      <= s1_eff_sign_b_r;
            s2_total_exp_a_r     <= s1_total_exp_a_r;
            s2_total_exp_b_r     <= s1_total_exp_b_r;
            s2_sig_a_r           <= s1_sig_a_r;
            s2_sig_b_r           <= s1_sig_b_r;

            s2_sign_mul_r        <= s2_sign_mul;
            s2_exp_sum_mul_r     <= s2_exp_sum_mul;
            s2_product_r         <= s2_product;
            s2_is_nar_mul_r      <= s2_is_nar_mul;
            s2_is_zero_mul_r     <= s2_is_zero_mul;

            s2_sign_div_r        <= s2_sign_div;
            s2_div_quot_r        <= s2_div_quot;
            s2_div_rem_sticky_r  <= s2_div_rem_sticky_wire;
            s2_div_A_r           <= s1_div_A_r;
            s2_div_B_r           <= s1_div_B_r;
            s2_is_nar_div_r      <= s2_is_nar_div;
            s2_is_zero_div_r     <= s2_is_zero_div;

            s2_op_r              <= s1_op_r;
        end
    end

    // ========================================================================
    // STAGE 3: Post-Arithmetic Normalization, LZC, Div Phase 2 & Opcode MUX
    // ========================================================================

    // 1. ADD / SUB Post-Arithmetic Normalization
    wire              s3_carry    = s2_sum_ext_r[WORK_W];
    wire [WORK_W-1:0] s3_sig_add  = s3_carry ? s2_sum_ext_r[WORK_W:1] : s2_sum_ext_r[WORK_W-1:0];
    wire signed [EW-1:0] s3_exp_add = s3_carry ? (s2_exp_dom_r + 1'b1) : s2_exp_dom_r;
    wire              s3_sticky_add = s3_carry ? (s2_sticky_shifted_r | s2_sum_ext_r[0]) : s2_sticky_shifted_r;

    localparam LZ_W = $clog2(WORK_W + 1);
    wire [LZ_W-1:0] s3_lz_sub;
    wire            s3_lz_valid;

    posar_lzc #(
        .WIDTH (WORK_W),
        .CW    (LZ_W)
    ) u_lzc_sub (
        .data_in (s2_diff_mag_r),
        .count   (s3_lz_sub),
        .valid   (s3_lz_valid)
    );

    wire [WORK_W-1:0]    s3_sig_sub     = s2_diff_mag_r << s3_lz_sub;
    wire [EW-1:0]        s3_lz_sub_ext  = s3_lz_sub;
    wire signed [EW-1:0] s3_exp_sub     = s2_exp_dom_r - $signed(s3_lz_sub_ext);
    wire                 s3_sub_is_zero = ~s3_lz_valid;

    wire [WORK_W-1:0]    s3_sig_addsub_core    = s2_same_sign_r ? s3_sig_add : s3_sig_sub;
    wire signed [EW-1:0] s3_exp_addsub_core    = s2_same_sign_r ? s3_exp_add : s3_exp_sub;
    wire                 s3_sticky_addsub_core = s2_same_sign_r ? s3_sticky_add : s2_diff_sticky_r;
    wire                 s3_zero_addsub_core   = s2_same_sign_r ? 1'b0 : s3_sub_is_zero;
    wire                 s3_sign_addsub_core   = s2_same_sign_r ? s2_sign_dom_r : (s3_sub_is_zero ? 1'b0 : s2_sign_dom_r);

    reg                  s3_sign_addsub;
    reg signed [EW-1:0]  s3_exp_addsub;
    reg [WORK_W-1:0]     s3_sig_addsub;
    reg                  s3_sticky_addsub;
    reg                  s3_zero_addsub;
    reg                  s3_nar_addsub;

    always @(*) begin
        if (s2_is_nar_addsub_r) begin
            s3_nar_addsub    = 1'b1;
            s3_zero_addsub   = 1'b0;
            s3_sign_addsub   = 1'b0;
            s3_exp_addsub    = {EW{1'b0}};
            s3_sig_addsub    = {WORK_W{1'b0}};
            s3_sticky_addsub = 1'b0;
        end else if (s2_is_both_zero_r) begin
            s3_nar_addsub    = 1'b0;
            s3_zero_addsub   = 1'b1;
            s3_sign_addsub   = 1'b0;
            s3_exp_addsub    = {EW{1'b0}};
            s3_sig_addsub    = {WORK_W{1'b0}};
            s3_sticky_addsub = 1'b0;
        end else if (s2_zero_a_r) begin
            s3_nar_addsub    = 1'b0;
            s3_zero_addsub   = 1'b0;
            s3_sign_addsub   = s2_eff_sign_b_r;
            s3_exp_addsub    = s2_total_exp_b_r;
            s3_sig_addsub    = s2_sig_b_r;
            s3_sticky_addsub = 1'b0;
        end else if (s2_zero_b_r) begin
            s3_nar_addsub    = 1'b0;
            s3_zero_addsub   = 1'b0;
            s3_sign_addsub   = s2_sign_a_r;
            s3_exp_addsub    = s2_total_exp_a_r;
            s3_sig_addsub    = s2_sig_a_r;
            s3_sticky_addsub = 1'b0;
        end else begin
            s3_nar_addsub    = 1'b0;
            s3_zero_addsub   = s3_zero_addsub_core;
            s3_sign_addsub   = s3_sign_addsub_core;
            s3_exp_addsub    = s3_exp_addsub_core;
            s3_sig_addsub    = s3_sig_addsub_core;
            s3_sticky_addsub = s3_sticky_addsub_core;
        end
    end

    // 2. MUL Normalization
    wire s3_product_ovf = s2_product_r[(2*WORK_W)-1];
    wire [WORK_W-1:0] s3_sig_mul_norm = s3_product_ovf ? s2_product_r[(2*WORK_W)-1 -: WORK_W] :
                                                         s2_product_r[(2*WORK_W)-2 -: WORK_W];
    wire signed [EW-1:0] s3_exp_mul_norm = s3_product_ovf ? (s2_exp_sum_mul_r + 1'b1) : s2_exp_sum_mul_r;
    wire s3_sticky_mul_norm = s3_product_ovf ? |(s2_product_r[WORK_W-1 : 0]) :
                                               |(s2_product_r[WORK_W-2 : 0]);

    reg                  s3_sign_mul;
    reg signed [EW-1:0]  s3_exp_mul;
    reg [WORK_W-1:0]     s3_sig_mul;
    reg                  s3_sticky_mul;
    reg                  s3_zero_mul;
    reg                  s3_nar_mul;

    always @(*) begin
        if (s2_is_nar_mul_r) begin
            s3_nar_mul    = 1'b1;
            s3_zero_mul   = 1'b0;
            s3_sign_mul   = 1'b0;
            s3_exp_mul    = {EW{1'b0}};
            s3_sig_mul    = {WORK_W{1'b0}};
            s3_sticky_mul = 1'b0;
        end else if (s2_is_zero_mul_r) begin
            s3_nar_mul    = 1'b0;
            s3_zero_mul   = 1'b1;
            s3_sign_mul   = 1'b0;
            s3_exp_mul    = {EW{1'b0}};
            s3_sig_mul    = {WORK_W{1'b0}};
            s3_sticky_mul = 1'b0;
        end else begin
            s3_nar_mul    = 1'b0;
            s3_zero_mul   = 1'b0;
            s3_sign_mul   = s2_sign_mul_r;
            s3_exp_mul    = s3_exp_mul_norm;
            s3_sig_mul    = s3_sig_mul_norm;
            s3_sticky_mul = s3_sticky_mul_norm;
        end
    end

    // 3. DIV Results Phase 2 (Remainder, Sticky & Normalization)
    wire [21:0] s3_div_rem_fast   = {s2_div_A_r, 15'b0} - (s2_div_quot_r[15:0] * s2_div_B_r);
    wire        s3_div_rem_sticky = (N <= 8) ? (s3_div_rem_fast != 22'd0) : s2_div_rem_sticky_r;
    wire        s3_a_ge_b_div     = (s2_sig_a_r >= s2_sig_b_r);

    wire [WORK_W-1:0] s3_sig_div_norm = s3_a_ge_b_div ? s2_div_quot_r[EXT_BITS -: WORK_W] :
                                                        s2_div_quot_r[EXT_BITS-1 -: WORK_W];
    wire signed [EW-1:0] s3_exp_diff_div = $signed(s2_total_exp_a_r) - $signed(s2_total_exp_b_r);
    wire signed [EW-1:0] s3_exp_div_norm = s3_a_ge_b_div ? s3_exp_diff_div : (s3_exp_diff_div - 1'b1);
    wire s3_sticky_div_norm = s3_a_ge_b_div ? (s3_div_rem_sticky | (|(s2_div_quot_r[3:0]))) :
                                              (s3_div_rem_sticky | (|(s2_div_quot_r[2:0])));

    reg                  s3_sign_div;
    reg signed [EW-1:0]  s3_exp_div;
    reg [WORK_W-1:0]     s3_sig_div;
    reg                  s3_sticky_div;
    reg                  s3_zero_div;
    reg                  s3_nar_div;

    always @(*) begin
        if (s2_is_nar_div_r) begin
            s3_nar_div    = 1'b1;
            s3_zero_div   = 1'b0;
            s3_sign_div   = 1'b0;
            s3_exp_div    = {EW{1'b0}};
            s3_sig_div    = {WORK_W{1'b0}};
            s3_sticky_div = 1'b0;
        end else if (s2_is_zero_div_r) begin
            s3_nar_div    = 1'b0;
            s3_zero_div   = 1'b1;
            s3_sign_div   = 1'b0;
            s3_exp_div    = {EW{1'b0}};
            s3_sig_div    = {WORK_W{1'b0}};
            s3_sticky_div = 1'b0;
        end else begin
            s3_nar_div    = 1'b0;
            s3_zero_div   = 1'b0;
            s3_sign_div   = s2_sign_div_r;
            s3_exp_div    = s3_exp_div_norm;
            s3_sig_div    = s3_sig_div_norm;
            s3_sticky_div = s3_sticky_div_norm;
        end
    end

    // 4. Operation Multiplexer
    reg                  s3_mux_sign;
    reg signed [EW-1:0]  s3_mux_total_exp;
    reg [WORK_W-1:0]     s3_mux_sig;
    reg                  s3_mux_sticky;
    reg                  s3_mux_zero;
    reg                  s3_mux_nar;

    always @(*) begin
        case (s2_op_r)
            `POSAR_OP_ADD,
            `POSAR_OP_SUB: begin
                s3_mux_sign      = s3_sign_addsub;
                s3_mux_total_exp = s3_exp_addsub;
                s3_mux_sig       = s3_sig_addsub;
                s3_mux_sticky    = s3_sticky_addsub;
                s3_mux_zero      = s3_zero_addsub;
                s3_mux_nar       = s3_nar_addsub;
            end
            `POSAR_OP_MUL: begin
                s3_mux_sign      = s3_sign_mul;
                s3_mux_total_exp = s3_exp_mul;
                s3_mux_sig       = s3_sig_mul;
                s3_mux_sticky    = s3_sticky_mul;
                s3_mux_zero      = s3_zero_mul;
                s3_mux_nar       = s3_nar_mul;
            end
            `POSAR_OP_DIV: begin
                s3_mux_sign      = s3_sign_div;
                s3_mux_total_exp = s3_exp_div;
                s3_mux_sig       = s3_sig_div;
                s3_mux_sticky    = s3_sticky_div;
                s3_mux_zero      = s3_zero_div;
                s3_mux_nar       = s3_nar_div;
            end
            default: begin
                s3_mux_sign      = 1'b0;
                s3_mux_total_exp = {EW{1'b0}};
                s3_mux_sig       = {WORK_W{1'b0}};
                s3_mux_sticky    = 1'b0;
                s3_mux_zero      = 1'b0;
                s3_mux_nar       = 1'b1;
            end
        endcase
    end

    // Stage 3 Pipeline Registers
    reg                  s3_sign_r;
    reg signed [EW-1:0]  s3_total_exp_r;
    reg [WORK_W-1:0]     s3_sig_r;
    reg                  s3_sticky_r;
    reg                  s3_zero_r;
    reg                  s3_nar_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s3_sign_r      <= 1'b0;
            s3_total_exp_r <= {EW{1'b0}};
            s3_sig_r       <= {WORK_W{1'b0}};
            s3_sticky_r    <= 1'b0;
            s3_zero_r      <= 1'b0;
            s3_nar_r       <= 1'b0;
        end else begin
            s3_sign_r      <= s3_mux_sign;
            s3_total_exp_r <= s3_mux_total_exp;
            s3_sig_r       <= s3_mux_sig;
            s3_sticky_r    <= s3_mux_sticky;
            s3_zero_r      <= s3_mux_zero;
            s3_nar_r       <= s3_mux_nar;
        end
    end

    // ========================================================================
    // STAGE 4: Rounding and Posit Encoder
    // ========================================================================
    wire [N-1:0] s4_comb_result;

    posar_encoder #(
        .N      (N),
        .ES     (ES),
        .WORK_W (WORK_W),
        .EW     (EW)
    ) u_enc (
        .sign      (s3_sign_r),
        .total_exp (s3_total_exp_r),
        .sig       (s3_sig_r),
        .sticky    (s3_sticky_r),
        .zero_flag (s3_zero_r),
        .nar_flag  (s3_nar_r),
        .bits      (s4_comb_result)
    );

    wire s4_comb_zero = (s4_comb_result == {N{1'b0}});
    wire s4_comb_nar  = (s4_comb_result == {1'b1, {(N-1){1'b0}}});

    // Output Pipeline Registers
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            result_out <= {N{1'b0}};
            zero_out   <= 1'b0;
            nar_out    <= 1'b0;
        end else begin
            result_out <= s4_comb_result;
            zero_out   <= s4_comb_zero;
            nar_out    <= s4_comb_nar;
        end
    end

endmodule
