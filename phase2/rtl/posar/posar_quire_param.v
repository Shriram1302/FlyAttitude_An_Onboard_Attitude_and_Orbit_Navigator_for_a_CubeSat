`timescale 1ns/1ps

// ============================================================================
// Parameterized POSAR Exact Quire Accumulator (P(32,2) = 512b | P(16,1) = 256b)
// Compliant with Posit Standard 4.12 & FlyAttitude DPR (Section IV)
//   Q = Sum(a_i * b_i) with ZERO intermediate rounding
//
// Pipeline (3 stages):
//   - Stage 1: Operand decode, exact significand product & QUIRE_W alignment
//   - Stage 2: QUIRE_W-bit exact signed fixed-point accumulator
//   - Stage 3: Registered Quire-to-Posit(N,ES) RNE conversion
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
    input  wire               clr,
    input  wire               sub,
    input  wire               load,
    input  wire [N-1:0]       a_in,
    input  wire [N-1:0]       b_in,
    output reg  [QUIRE_W-1:0] q_out,
    output reg  [N-1:0]       p_out,
    output reg                q_zero,
    output reg                q_nar
);

    localparam PROD_W = 2 * WORK_W;
    localparam LZ_W   = $clog2(QUIRE_W + 1);

    // ------------------------------------------------------------------------
    // STAGE 1A: Operand Decode & Exact Significand Product (DSP48E1)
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

    wire term_is_nar  = nar_a | nar_b;
    wire term_is_zero = zero_a | zero_b;
    wire prod_sign    = sign_a ^ sign_b ^ sub;

    wire [PROD_W-1:0]    prod_raw  = sig_a * sig_b;
    wire                 prod_ovf  = prod_raw[PROD_W-1];
    wire [PROD_W-1:0]    prod_norm = prod_ovf ? prod_raw : {prod_raw[PROD_W-2:0], 1'b0};
    wire signed [EW-1:0] exp_prod  = exp_a + exp_b + (prod_ovf ? {{(EW-1){1'b0}}, 1'b1} : {EW{1'b0}});

    reg [PROD_W-1:0]     s0_prod_norm;
    reg signed [EW-1:0]  s0_exp_prod;
    reg                  s0_prod_sign, s0_zero, s0_nar, s0_load, s0_clr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s0_prod_norm <= {PROD_W{1'b0}}; s0_exp_prod <= {EW{1'b0}};
            s0_prod_sign <= 1'b0; s0_zero <= 1'b1; s0_nar <= 1'b0;
            s0_load <= 1'b0; s0_clr <= 1'b0;
        end else if (clr) begin
            s0_prod_norm <= {PROD_W{1'b0}}; s0_exp_prod <= {EW{1'b0}};
            s0_prod_sign <= 1'b0; s0_zero <= 1'b1; s0_nar <= 1'b0;
            s0_load <= 1'b0; s0_clr <= 1'b1;
        end else begin
            s0_prod_norm <= prod_norm;
            s0_exp_prod  <= exp_prod;
            s0_prod_sign <= prod_sign;
            s0_zero      <= term_is_zero;
            s0_nar       <= term_is_nar;
            s0_load      <= load;
            s0_clr       <= 1'b0;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 1B: QUIRE_W-bit Alignment & Signed Conversion
    // ------------------------------------------------------------------------
    wire signed [EW+1:0] target_bit   = $signed(Q_FRAC) + s0_exp_prod;
    wire signed [EW+1:0] signed_shift = target_bit - $signed(PROD_W - 1);
    wire signed [EW+1:0] neg_shift    = -signed_shift;
    wire [9:0]           sh_left      = signed_shift[9:0];
    wire [9:0]           sh_right     = neg_shift[9:0];

    wire [QUIRE_W-1:0] prod_base = {{(QUIRE_W - PROD_W){1'b0}}, s0_prod_norm};
    wire [QUIRE_W-1:0] aligned_pos = (signed_shift >= 0)
                                     ? (prod_base << sh_left)
                                     : (prod_base >> sh_right);
    wire [QUIRE_W-1:0] final_term  = s0_prod_sign ? (-aligned_pos) : aligned_pos;

    reg [QUIRE_W-1:0] s1_term_r;
    reg               s1_load_r;
    reg               s1_clr_r;
    reg               s1_nar_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_term_r <= {QUIRE_W{1'b0}};
            s1_load_r <= 1'b0;
            s1_clr_r  <= 1'b0;
            s1_nar_r  <= 1'b0;
        end else if (clr || s0_clr) begin
            s1_term_r <= {QUIRE_W{1'b0}};
            s1_load_r <= 1'b0;
            s1_clr_r  <= 1'b1;
            s1_nar_r  <= 1'b0;
        end else begin
            s1_term_r <= s0_zero ? {QUIRE_W{1'b0}} : final_term;
            s1_load_r <= s0_load;
            s1_clr_r  <= 1'b0;
            s1_nar_r  <= s0_nar;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 2: QUIRE_W-bit Exact Fixed-Point Accumulator
    // ------------------------------------------------------------------------
    localparam [QUIRE_W-1:0] QUIRE_NAR = {1'b1, {(QUIRE_W-1){1'b0}}};
    reg has_nar;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_out   <= {QUIRE_W{1'b0}};
            has_nar <= 1'b0;
        end else if (clr || s0_clr || s1_clr_r) begin
            q_out   <= {QUIRE_W{1'b0}};
            has_nar <= 1'b0;
        end else if (s1_load_r) begin
            if (s1_nar_r || has_nar || (q_out == QUIRE_NAR)) begin
                q_out   <= QUIRE_NAR;
                has_nar <= 1'b1;
            end else begin
                q_out   <= q_out + s1_term_r;
            end
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3A: Signed Magnitude Conversion (Splits 512b Carry Chain)
    // ------------------------------------------------------------------------
    wire               q_sign_w = q_out[QUIRE_W-1];
    wire [QUIRE_W-1:0] q_abs_w  = q_sign_w ? (-q_out) : q_out;
    wire q_is_zero_w = (q_out == {QUIRE_W{1'b0}}) && !has_nar;
    wire q_is_nar_w  = (q_out == QUIRE_NAR) || has_nar;

    reg [QUIRE_W-1:0] s3_q_abs;
    reg               s3_q_sign, s3_q_zero, s3_q_nar;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s3_q_abs  <= {QUIRE_W{1'b0}};
            s3_q_sign <= 1'b0;
            s3_q_zero <= 1'b1;
            s3_q_nar  <= 1'b0;
        end else begin
            s3_q_abs  <= q_abs_w;
            s3_q_sign <= q_sign_w;
            s3_q_zero <= q_is_zero_w;
            s3_q_nar  <= q_is_nar_w;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE 3B: LZC, Normalize & Quire-to-Posit(N, ES) RNE Conversion
    // ------------------------------------------------------------------------
    wire [LZ_W-1:0] no_lz;
    wire            lzc_valid;

    posar_lzc #(.WIDTH(QUIRE_W), .CW(LZ_W)) u_lzc (
        .data_in(s3_q_abs), .count(no_lz), .valid(lzc_valid)
    );

    wire [QUIRE_W-1:0]   q_norm     = s3_q_abs << no_lz;
    wire signed [EW-1:0] no_lz_ext  = {{(EW-LZ_W){1'b0}}, no_lz};
    wire signed [EW-1:0] q_tot_exp  = $signed(QUIRE_W - 1 - Q_FRAC) - no_lz_ext;
    wire [WORK_W-1:0]    q_sig      = q_norm[QUIRE_W-1 -: WORK_W];
    wire                 q_sticky   = |(q_norm[QUIRE_W-1-WORK_W : 0]);

    wire [N-1:0] p_out_comb;
    posar_encoder #(.N(N), .ES(ES), .WORK_W(WORK_W), .EW(EW)) u_enc (
        .sign      (s3_q_sign),
        .total_exp (q_tot_exp),
        .sig       (q_sig),
        .sticky    (q_sticky),
        .zero_flag (s3_q_zero),
        .nar_flag  (s3_q_nar),
        .bits      (p_out_comb)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p_out  <= {N{1'b0}};
            q_zero <= 1'b1;
            q_nar  <= 1'b0;
        end else begin
            p_out  <= p_out_comb;
            q_zero <= s3_q_zero;
            q_nar  <= s3_q_nar;
        end
    end

endmodule
