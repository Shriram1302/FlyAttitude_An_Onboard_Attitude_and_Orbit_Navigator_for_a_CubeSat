`timescale 1ns/1ps

// ============================================================================
// POSAR High-Speed Pipelined Quire / Fused Multiply-Accumulate (FMA) Unit
// Standard: Posit(8,0) exact dot product accumulator (Quire8)
// Formula:  Q = Sum(a_i * b_i) with ZERO intermediate rounding
// Compliant with John Gustafson Posit Standard & SoftPosit Reference
//
// Pipelined Architecture for 100 MHz Timing Closure (xc7s50csga324-1):
//   - Stage 1: Operand Decoding, Significand Multiplier, Exponent & Alignment Shifter
//   - Stage 2: 32-bit Exact Fixed-Point Accumulator (Q <= Q +/- Term)
//   - Stage 3: Synchronously Registered Quire-to-Posit(8,0) RNE Rounding Unit
// ============================================================================

module posar_quire (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr,       // Synchronous clear: Q <= 0
    input  wire        sub,       // 0: Add (Q + A*B), 1: Sub (Q - A*B)
    input  wire        load,      // 1: Perform accumulation step
    input  wire [7:0]  a_in,      // Posit(8,0) Operand A
    input  wire [7:0]  b_in,      // Posit(8,0) Operand B
    output reg  [31:0] q_out,     // 32-bit exact Quire accumulator register
    output wire [7:0]  p_out,     // Rounded Posit(8,0) output
    output wire        q_zero,    // Flag: Quire is exactly Zero
    output wire        q_nar      // Flag: Quire is NaR
);

    // ========================================================================
    // STAGE 1: Fast Unrolled Posit(8,0) Decode & Exact Product Computation
    // ========================================================================

    wire a_is_zero = (a_in == 8'h00);
    wire a_is_nar  = (a_in == 8'h80);
    wire b_is_zero = (b_in == 8'h00);
    wire b_is_nar  = (b_in == 8'h80);

    wire sign_a = a_in[7];
    wire sign_b = b_in[7];

    wire [7:0] mag_a = sign_a ? (-a_in) : a_in;
    wire [7:0] mag_b = sign_b ? (-b_in) : b_in;

    // Fast 7-bit unrolled priority decode function for Posit(8,0)
    // Synthesizes to only 2 LUT levels (<< 2 ns)
    function [15:0] decode_posit8;
        input [6:0] mag;
        reg r;
        reg [6:0] xor_mag;
        integer lz;
        reg found;
        reg signed [7:0] k;
        reg [7:0] frac;
        begin
            r = mag[6];
            xor_mag = mag ^ {7{r}};
            lz = 0;
            found = 1'b0;

            if (!found && xor_mag[6] == 1'b0) lz = 1; else found = 1'b1;
            if (!found && xor_mag[5] == 1'b0) lz = 2; else found = 1'b1;
            if (!found && xor_mag[4] == 1'b0) lz = 3; else found = 1'b1;
            if (!found && xor_mag[3] == 1'b0) lz = 4; else found = 1'b1;
            if (!found && xor_mag[2] == 1'b0) lz = 5; else found = 1'b1;
            if (!found && xor_mag[1] == 1'b0) lz = 6; else found = 1'b1;
            if (!found && xor_mag[0] == 1'b0) lz = 7; else found = 1'b1;

            if (r) begin
                if (lz >= 7) begin
                    k = 8'sd6;
                    frac = 8'h80;
                end else begin
                    k = lz - 1;
                    frac = 8'h80 | ((mag << (lz + 1)) & 8'h7F);
                end
            end else begin
                if (lz >= 7) begin
                    k = -8'sd6;
                    frac = 8'h80;
                end else begin
                    k = -lz;
                    frac = 8'h80 | ((mag << (lz + 1)) & 8'h7F);
                end
            end
            decode_posit8 = {k, frac};
        end
    endfunction

    wire [15:0] dec_a = decode_posit8(mag_a[6:0]);
    wire [15:0] dec_b = decode_posit8(mag_b[6:0]);

    wire signed [7:0] k_a    = dec_a[15:8];
    wire [7:0]        frac_a = dec_a[7:0];
    wire signed [7:0] k_b    = dec_b[15:8];
    wire [7:0]        frac_b = dec_b[7:0];

    wire term_is_nar  = a_is_nar | b_is_nar;
    wire term_is_zero = a_is_zero | b_is_zero;
    wire prod_sign    = sign_a ^ sign_b ^ sub;

    // 8-bit x 8-bit multiplier (hidden bit at bit 7)
    wire [15:0] raw_prod = frac_a * frac_b;
    wire carry_norm = raw_prod[15];

    wire signed [7:0] k_prod = k_a + k_b + (carry_norm ? 8'sd1 : 8'sd0);
    wire [31:0] frac32 = carry_norm ? ({raw_prod, 16'd0} >> 1) : {raw_prod, 16'd0};

    // SoftPosit Quire8: 1.0 corresponds to bit 12 (0x00001000).
    // In frac32, 1.0 is at bit 30.
    // Unidirectional right shift: shift_right = 18 - k_prod (always 5 <= shift <= 30)
    wire [4:0]  shift_right  = 5'd18 - k_prod[4:0];
    wire [31:0] aligned_term = frac32 >> shift_right;
    wire [31:0] final_term   = prod_sign ? (-aligned_term) : aligned_term;

    // Stage 1 Pipeline Registers (Cuts the 16.6 ns path into two ~5 ns halves)
    reg [31:0] s1_term_r;
    reg        s1_load_r;
    reg        s1_clr_r;
    reg        s1_nar_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_term_r <= 32'd0;
            s1_load_r <= 1'b0;
            s1_clr_r  <= 1'b0;
            s1_nar_r  <= 1'b0;
        end else if (clr) begin
            s1_term_r <= 32'd0;
            s1_load_r <= 1'b0;
            s1_clr_r  <= 1'b1;
            s1_nar_r  <= 1'b0;
        end else begin
            s1_term_r <= term_is_zero ? 32'd0 : final_term;
            s1_load_r <= load;
            s1_clr_r  <= 1'b0;
            s1_nar_r  <= term_is_nar;
        end
    end

    // ========================================================================
    // STAGE 2: 32-bit Exact Fixed-Point Accumulator
    // Fast single carry chain (~2.5 ns)
    // ========================================================================

    reg has_nar;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_out   <= 32'd0;
            has_nar <= 1'b0;
        end else if (clr || s1_clr_r) begin
            q_out   <= 32'd0;
            has_nar <= 1'b0;
        end else if (s1_load_r) begin
            if (s1_nar_r || has_nar || (q_out == 32'h80000000)) begin
                q_out   <= 32'h80000000;
                has_nar <= 1'b1;
            end else begin
                q_out   <= q_out + s1_term_r;
            end
        end
    end

    // ========================================================================
    // STAGE 3: Registered Quire-to-Posit(8,0) Converter with RNE Rounding
    // Compliant with SoftPosit q8_to_p8 reference implementation
    // Registering converter outputs isolates internal feedback from top-level MUX
    // ========================================================================

    wire q_sign = q_out[31];
    wire [31:0] q_abs = q_sign ? (-q_out) : q_out;

    // 32-bit Leading Zero Counter
    wire [4:0] no_lz;
    wire       lzc_valid;

    posar_lzc #(.WIDTH(32), .CW(5)) u_lzc (
        .data_in (q_abs),
        .count   (no_lz),
        .valid   (lzc_valid)
    );

    // SoftPosit scale k: k = 19 - no_lz
    wire signed [6:0] k_val = 7'sd19 - {2'b00, no_lz};
    wire [31:0] frac_norm = q_abs << no_lz;

    // Regime construction
    wire signed [6:0] reg_len = (k_val < 0) ? (-k_val) : (k_val + 7'sd1);
    wire [6:0] regime = (k_val < 0) ? (7'b1000000 >> reg_len) :
                                      (7'b1111111 - (7'b1111111 >> reg_len));

    // Fraction extraction & RNE rounding
    wire [31:0] frac_clean = frac_norm & 32'h7FFFFFFF; // remove hidden bit
    wire [5:0]  shift_rne  = reg_len[5:0] + 6'd25;

    wire [7:0] frac_bits    = frac_clean >> shift_rne;
    wire       bit_n_plus_1 = (frac_clean >> (shift_rne - 1'b1)) & 1'b1;
    wire       bits_more    = |(frac_clean & ((32'd1 << (shift_rne - 1'b1)) - 32'd1));

    wire [7:0] raw_mag      = {1'b0, regime} | frac_bits;
    wire       round_up     = bit_n_plus_1 & (raw_mag[0] | bits_more);
    wire [7:0] rounded_mag  = round_up ? (raw_mag + 8'd1) : raw_mag;

    // Saturation handling (reg_len > 6 saturates to MaxPos / MinPos)
    wire [7:0] sat_mag = (reg_len > 7'sd6) ? ((k_val >= 0) ? 8'h7F : 8'h01) : rounded_mag;
    wire [7:0] signed_mag = q_sign ? (-sat_mag) : sat_mag;

    wire q_is_zero_comb = (q_out == 32'd0) && !has_nar;
    wire q_is_nar_comb  = (q_out == 32'h80000000) || has_nar;
    wire [7:0] p_out_comb = q_is_zero_comb ? 8'h00 :
                            q_is_nar_comb  ? 8'h80 :
                            signed_mag;

    // Output Registers: completely timing-isolated from external logic
    reg [7:0] p_out_reg;
    reg       q_zero_reg;
    reg       q_nar_reg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p_out_reg  <= 8'h00;
            q_zero_reg <= 1'b1;
            q_nar_reg  <= 1'b0;
        end else begin
            p_out_reg  <= p_out_comb;
            q_zero_reg <= q_is_zero_comb;
            q_nar_reg  <= q_is_nar_comb;
        end
    end

    assign p_out  = p_out_reg;
    assign q_zero = q_zero_reg;
    assign q_nar  = q_nar_reg;

endmodule
