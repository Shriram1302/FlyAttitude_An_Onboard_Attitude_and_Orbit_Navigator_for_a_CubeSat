`timescale 1ns/1ps

// ============================================================================
// Parameterized POSAR Exact Quire Accumulator (P(32,2) = 512b | P(16,1) = 256b)
// Compliant with Posit Standard 4.12 & FlyAttitude DPR (Section IV)
//   Q = Sum(a_i * b_i) with ZERO intermediate rounding
//
// Ultra-High-Fmax, Low-Power 14-Stage Pipeline:
//   - Clock enable `en` gates all 2,000+ FFs + DSP48E1 CEs when Quire is idle.
//   - Strips constant 4'b0000 decoder padding -> 16x16 single DSP48E1 with
//     AREG=1, BREG=1, MREG=1, PREG=1 (zero DPIP-1 / SYNTH-11 / REQP-20/24).
//   - Splits 256b negation, skewed accumulation, and abs into 128b halves.
// Total Latency: 14 clock edges from load=1 sampled to p_out valid.
// ============================================================================

module posar_quire_param #(
    parameter N       = 32,
    parameter ES      = 2,
    parameter WORK_W  = N + 4,
    parameter EW      = $clog2(N) + ES + 4,
    parameter QUIRE_W = (N <= 16) ? 256 : 512,
    parameter Q_FRAC  = (N <= 16) ? 128 : 240
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    input  wire               clr,
    input  wire               sub,
    input  wire               load,
    input  wire [N-1:0]       a_in,
    input  wire [N-1:0]       b_in,
    output wire [QUIRE_W-1:0] q_out,
    output wire [N-1:0]       p_out,
    output wire               q_zero,
    output wire               q_nar
);

    localparam MUL_W  = WORK_W - 4;
    localparam MUL_PW = 2 * MUL_W;
    localparam PROD_W = 2 * WORK_W;
    localparam LZ_W   = $clog2(QUIRE_W + 1);
    localparam HALF_W = QUIRE_W / 2;
    localparam HI_W   = QUIRE_W - HALF_W;

    // ------------------------------------------------------------------------
    // STAGE 0: Operand Decode (AREG=1, BREG=1 with CE=en)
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

    reg [MUL_W-1:0]      s0_mul_a, s0_mul_b;
    reg signed [EW-1:0]  s0_exp_ab;
    reg                  s0_sign, s0_zero, s0_nar, s0_load, s0_clr;

    always @(posedge clk) begin
        if (en) begin
            s0_mul_a <= sig_a[WORK_W-1:4];
            s0_mul_b <= sig_b[WORK_W-1:4];
        end
        if (!rst_n || clr) begin
            s0_exp_ab <= {EW{1'b0}};
            s0_sign <= 1'b0; s0_zero <= 1'b1; s0_nar <= 1'b0;
            s0_load <= 1'b0; s0_clr <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            s0_exp_ab <= exp_a + exp_b;
            s0_sign   <= sign_a ^ sign_b ^ sub;
            s0_zero   <= zero_a | zero_b;
            s0_nar    <= nar_a | nar_b;
            s0_load   <= load;
            s0_clr    <= 1'b0;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 1A: Exact Significand Product MREG
    // ------------------------------------------------------------------------
    wire [MUL_PW-1:0] mul_core = s0_mul_a * s0_mul_b;

    reg [MUL_PW-1:0]    s1a_mul_mreg;
    reg signed [EW-1:0] s1a_exp_ab;
    reg                 s1a_sign, s1a_zero, s1a_nar, s1a_load, s1a_clr;

    always @(posedge clk) begin
        if (en) s1a_mul_mreg <= mul_core;
        if (!rst_n || clr) begin
            s1a_exp_ab <= {EW{1'b0}};
            s1a_sign <= 1'b0; s1a_zero <= 1'b1; s1a_nar <= 1'b0;
            s1a_load <= 1'b0; s1a_clr <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (s0_clr) begin
                s1a_exp_ab <= {EW{1'b0}};
                s1a_sign <= 1'b0; s1a_zero <= 1'b1; s1a_nar <= 1'b0;
                s1a_load <= 1'b0; s1a_clr <= 1'b1;
            end else begin
                s1a_exp_ab <= s0_exp_ab;
                s1a_sign   <= s0_sign;
                s1a_zero   <= s0_zero;
                s1a_nar    <= s0_nar;
                s1a_load   <= s0_load;
                s1a_clr    <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 1B: Exact Significand Product PREG (MREG+PREG -> 0 SYNTH-11)
    // ------------------------------------------------------------------------
    reg [MUL_PW-1:0]    s1_mul_preg;
    reg signed [EW-1:0] s1_exp_ab;
    reg                 s1_sign, s1_zero, s1_nar, s1_load, s1_clr;

    always @(posedge clk) begin
        if (en) s1_mul_preg <= s1a_mul_mreg;
        if (!rst_n || clr) begin
            s1_exp_ab <= {EW{1'b0}};
            s1_sign <= 1'b0; s1_zero <= 1'b1; s1_nar <= 1'b0;
            s1_load <= 1'b0; s1_clr <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (s0_clr || s1a_clr) begin
                s1_exp_ab <= {EW{1'b0}};
                s1_sign <= 1'b0; s1_zero <= 1'b1; s1_nar <= 1'b0;
                s1_load <= 1'b0; s1_clr <= 1'b1;
            end else begin
                s1_exp_ab <= s1a_exp_ab;
                s1_sign   <= s1a_sign;
                s1_zero   <= s1a_zero;
                s1_nar    <= s1a_nar;
                s1_load   <= s1a_load;
                s1_clr    <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2: Product Normalize & QUIRE_W-bit Barrel Alignment
    // ------------------------------------------------------------------------
    wire [PROD_W-1:0]    s1_prod_raw = {s1_mul_preg, 8'd0};
    wire                 prod_ovf    = s1_prod_raw[PROD_W-1];
    wire [PROD_W-1:0]    prod_norm   = prod_ovf ? s1_prod_raw : {s1_prod_raw[PROD_W-2:0], 1'b0};
    wire signed [EW-1:0] exp_prod    = s1_exp_ab + (prod_ovf ? {{(EW-1){1'b0}}, 1'b1} : {EW{1'b0}});

    wire signed [EW+1:0] target_bit   = $signed(Q_FRAC) + exp_prod;
    wire signed [EW+1:0] signed_shift = target_bit - $signed(PROD_W - 1);
    wire signed [EW+1:0] neg_shift    = -signed_shift;
    wire [9:0]           sh_left      = signed_shift[9:0];
    wire [9:0]           sh_right     = neg_shift[9:0];

    wire [QUIRE_W-1:0] prod_base   = {{(QUIRE_W - PROD_W){1'b0}}, prod_norm};
    wire [QUIRE_W-1:0] aligned_pos = (signed_shift >= 0)
                                     ? (prod_base << sh_left)
                                     : (prod_base >> sh_right);

    reg [QUIRE_W-1:0] s2_aligned_r;
    reg               s2_sign_r, s2_load_r, s2_nar_r, s2_clr_r;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s2_aligned_r <= {QUIRE_W{1'b0}};
            s2_sign_r <= 1'b0; s2_load_r <= 1'b0; s2_nar_r <= 1'b0; s2_clr_r <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (s0_clr || s1a_clr || s1_clr) begin
                s2_aligned_r <= {QUIRE_W{1'b0}};
                s2_sign_r <= 1'b0; s2_load_r <= 1'b0; s2_nar_r <= 1'b0; s2_clr_r <= 1'b1;
            end else begin
                s2_aligned_r <= s1_zero ? {QUIRE_W{1'b0}} : aligned_pos;
                s2_sign_r    <= s1_sign;
                s2_load_r    <= s1_load;
                s2_nar_r     <= s1_nar;
                s2_clr_r     <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3A / 3B: Split HALF_W-bit Two's Complement Negation
    // ------------------------------------------------------------------------
    wire [HALF_W-1:0] s2_lo_inv = s2_sign_r ? ~s2_aligned_r[HALF_W-1:0] : s2_aligned_r[HALF_W-1:0];
    wire [HALF_W:0]   neg_lo_w  = {1'b0, s2_lo_inv} + s2_sign_r;

    reg [HALF_W-1:0] s3a_lo_r;
    reg [HI_W-1:0]   s3a_hi_raw;
    reg              s3a_c_r, s3a_sign_r, s3a_load_r, s3a_nar_r, s3a_clr_r;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s3a_lo_r <= {HALF_W{1'b0}}; s3a_hi_raw <= {HI_W{1'b0}};
            s3a_c_r <= 1'b0; s3a_sign_r <= 1'b0; s3a_load_r <= 1'b0; s3a_nar_r <= 1'b0;
            s3a_clr_r <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (s0_clr || s1a_clr || s1_clr || s2_clr_r) begin
                s3a_lo_r <= {HALF_W{1'b0}}; s3a_hi_raw <= {HI_W{1'b0}};
                s3a_c_r <= 1'b0; s3a_sign_r <= 1'b0; s3a_load_r <= 1'b0; s3a_nar_r <= 1'b0; s3a_clr_r <= 1'b1;
            end else begin
                s3a_lo_r   <= neg_lo_w[HALF_W-1:0];
                s3a_c_r    <= neg_lo_w[HALF_W];
                s3a_hi_raw <= s2_aligned_r[QUIRE_W-1 : HALF_W];
                s3a_sign_r <= s2_sign_r;
                s3a_load_r <= s2_load_r;
                s3a_nar_r  <= s2_nar_r;
                s3a_clr_r  <= 1'b0;
            end
        end
    end

    wire [HI_W-1:0] s3a_hi_inv = s3a_sign_r ? ~s3a_hi_raw : s3a_hi_raw;
    wire [HI_W-1:0] neg_hi_w   = s3a_hi_inv + s3a_c_r;

    reg [HALF_W-1:0] s3_term_lo;
    reg [HI_W-1:0]   s3_term_hi;
    reg              s3_load_r, s3_nar_r, s3_clr_r;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s3_term_lo <= {HALF_W{1'b0}}; s3_term_hi <= {HI_W{1'b0}};
            s3_load_r <= 1'b0; s3_nar_r <= 1'b0; s3_clr_r <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (s0_clr || s1a_clr || s1_clr || s2_clr_r || s3a_clr_r) begin
                s3_term_lo <= {HALF_W{1'b0}}; s3_term_hi <= {HI_W{1'b0}};
                s3_load_r <= 1'b0; s3_nar_r <= 1'b0; s3_clr_r <= 1'b1;
            end else begin
                s3_term_lo <= s3a_lo_r;
                s3_term_hi <= neg_hi_w;
                s3_load_r  <= s3a_load_r;
                s3_nar_r   <= s3a_nar_r;
                s3_clr_r   <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 4A / 4B: Skewed HALF_W-bit Exact Accumulator (1 term / clock)
    // ------------------------------------------------------------------------
    localparam [QUIRE_W-1:0] QUIRE_NAR = {1'b1, {(QUIRE_W-1){1'b0}}};

    reg [HALF_W-1:0] q_lo, q_lo_d;
    reg [HI_W-1:0]   q_hi, s4b_term_hi;
    reg              c_acc_mid, s4b_load, s4b_nar, s4b_clr;
    reg              has_nar;

    wire [HALF_W:0] acc_lo_ext = {1'b0, q_lo} + {1'b0, s3_term_lo};
    wire            clr_pipe   = clr || s0_clr || s1a_clr || s1_clr || s2_clr_r || s3a_clr_r || s3_clr_r;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            q_lo <= {HALF_W{1'b0}}; c_acc_mid <= 1'b0;
            s4b_term_hi <= {HI_W{1'b0}}; s4b_load <= 1'b0; s4b_nar <= 1'b0;
            s4b_clr <= !rst_n ? 1'b0 : 1'b1;
        end else if (en) begin
            if (clr_pipe) begin
                q_lo <= {HALF_W{1'b0}}; c_acc_mid <= 1'b0;
                s4b_term_hi <= {HI_W{1'b0}}; s4b_load <= 1'b0; s4b_nar <= 1'b0; s4b_clr <= 1'b1;
            end else begin
                if (s3_load_r) begin
                    q_lo      <= acc_lo_ext[HALF_W-1:0];
                    c_acc_mid <= acc_lo_ext[HALF_W];
                end else begin
                    c_acc_mid <= 1'b0;
                end
                s4b_term_hi <= s3_term_hi;
                s4b_load    <= s3_load_r;
                s4b_nar     <= s3_nar_r;
                s4b_clr     <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n || clr || clr_pipe || s4b_clr) begin
            q_lo_d  <= {HALF_W{1'b0}};
            q_hi    <= {HI_W{1'b0}};
            has_nar <= 1'b0;
        end else if (en) begin
            q_lo_d <= q_lo;
            if (s4b_load) begin
                if (s4b_nar || has_nar || ({q_hi, q_lo_d} == QUIRE_NAR)) begin
                    q_hi    <= {1'b1, {(HI_W-1){1'b0}}};
                    has_nar <= 1'b1;
                end else begin
                    q_hi <= q_hi + s4b_term_hi + c_acc_mid;
                end
            end
        end
    end

    assign q_out = has_nar ? QUIRE_NAR : {q_hi, q_lo_d};

    // ------------------------------------------------------------------------
    // STAGE 5A / 5B: Split HALF_W-bit Signed Magnitude Conversion (-q_out)
    // ------------------------------------------------------------------------
    wire              q_sign_w = q_hi[HI_W-1];
    wire [HALF_W-1:0] q_lo_inv = q_sign_w ? ~q_lo_d : q_lo_d;
    wire [HALF_W:0]   abs_lo_w = {1'b0, q_lo_inv} + q_sign_w;
    wire              q_zero_w = (q_lo_d == {HALF_W{1'b0}}) && (q_hi == {HI_W{1'b0}}) && !has_nar;
    wire              q_nar_w  = ((q_lo_d == {HALF_W{1'b0}}) && (q_hi == {1'b1, {(HI_W-1){1'b0}}})) || has_nar;

    reg [HALF_W-1:0] s5a_abs_lo;
    reg [HI_W-1:0]   s5a_q_hi;
    reg              s5a_c, s5a_sign, s5a_zero, s5a_nar;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s5a_abs_lo <= {HALF_W{1'b0}}; s5a_q_hi <= {HI_W{1'b0}};
            s5a_c <= 1'b0; s5a_sign <= 1'b0; s5a_zero <= 1'b1; s5a_nar <= 1'b0;
        end else if (en) begin
            s5a_abs_lo <= abs_lo_w[HALF_W-1:0];
            s5a_c      <= abs_lo_w[HALF_W];
            s5a_q_hi   <= q_hi;
            s5a_sign   <= q_sign_w;
            s5a_zero   <= q_zero_w;
            s5a_nar    <= q_nar_w;
        end
    end

    wire [HI_W-1:0] s5a_hi_inv = s5a_sign ? ~s5a_q_hi : s5a_q_hi;
    wire [HI_W-1:0] abs_hi_w   = s5a_hi_inv + s5a_c;

    reg [QUIRE_W-1:0] s5_q_abs;
    reg               s5_q_sign, s5_q_zero, s5_q_nar;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s5_q_abs  <= {QUIRE_W{1'b0}};
            s5_q_sign <= 1'b0; s5_q_zero <= 1'b1; s5_q_nar <= 1'b0;
        end else if (en) begin
            s5_q_abs  <= {abs_hi_w, s5a_abs_lo};
            s5_q_sign <= s5a_sign;
            s5_q_zero <= s5a_zero;
            s5_q_nar  <= s5a_nar;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 6: Balanced Tree LZC Only
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] no_lz;
    wire            lzc_valid;

    posar_lzc #(.WIDTH(QUIRE_W), .CW(LZ_W)) u_lzc (
        .data_in(s5_q_abs), .count(no_lz), .valid(lzc_valid)
    );

    reg [QUIRE_W-1:0] s6_q_abs;
    reg [LZ_W-1:0]    s6_no_lz;
    reg               s6_q_sign, s6_q_zero, s6_q_nar;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s6_q_abs  <= {QUIRE_W{1'b0}}; s6_no_lz <= {LZ_W{1'b0}};
            s6_q_sign <= 1'b0; s6_q_zero <= 1'b1; s6_q_nar <= 1'b0;
        end else if (en) begin
            s6_q_abs  <= s5_q_abs;
            s6_no_lz  <= no_lz;
            s6_q_sign <= s5_q_sign;
            s6_q_zero <= s5_q_zero;
            s6_q_nar  <= s5_q_nar;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 7: QUIRE_W-bit Normalizing Barrel Shift & Sticky Bit
    // ------------------------------------------------------------------------
    wire [QUIRE_W-1:0]   q_norm     = s6_q_abs << s6_no_lz;
    wire signed [EW-1:0] no_lz_ext  = {{(EW-LZ_W){1'b0}}, s6_no_lz};
    wire signed [EW-1:0] q_tot_exp  = $signed(QUIRE_W - 1 - Q_FRAC) - no_lz_ext;
    wire [WORK_W-1:0]    q_sig      = q_norm[QUIRE_W-1 -: WORK_W];
    wire                 q_sticky   = |(q_norm[QUIRE_W-1-WORK_W : 0]);

    reg                  s7_q_sign, s7_q_sticky, s7_q_zero, s7_q_nar;
    reg signed [EW-1:0]  s7_q_tot_exp;
    reg [WORK_W-1:0]     s7_q_sig;

    always @(posedge clk) begin
        if (!rst_n || clr) begin
            s7_q_sign <= 1'b0; s7_q_sticky <= 1'b0; s7_q_zero <= 1'b1; s7_q_nar <= 1'b0;
            s7_q_tot_exp <= {EW{1'b0}}; s7_q_sig <= {WORK_W{1'b0}};
        end else if (en) begin
            s7_q_sign    <= s6_q_sign;
            s7_q_sticky  <= q_sticky;
            s7_q_zero    <= s6_q_zero;
            s7_q_nar     <= s6_q_nar;
            s7_q_tot_exp <= q_tot_exp;
            s7_q_sig     <= q_sig;
        end
    end

    // ------------------------------------------------------------------------
    // STAGES 8-9: 2-Stage Pipelined Quire-to-Posit(N, ES) RNE Encoder
    // ------------------------------------------------------------------------
    posar_encoder_pipe #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_enc (
        .clk       (clk),
        .rst_n     (rst_n && !clr),
        .en        (en),
        .sign      (s7_q_sign),
        .total_exp (s7_q_tot_exp),
        .sig       (s7_q_sig),
        .sticky    (s7_q_sticky),
        .zero_flag (s7_q_zero),
        .nar_flag  (s7_q_nar),
        .bits      (p_out),
        .zero_out  (q_zero),
        .nar_out   (q_nar)
    );

endmodule
