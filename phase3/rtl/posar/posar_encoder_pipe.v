`timescale 1ns/1ps

// ============================================================================
// 2-Stage High-Fmax Pipelined RNE Posit Encoder (Pure Verilog-2001)
// Splits regime shift/sticky extraction from rounding carry-chain + sign negate
// Latency: 2 clock edges from inputs to registered (bits, zero_out, nar_out)
// ============================================================================

module posar_encoder_pipe #(
    parameter N      = 16,
    parameter ES     = 1,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   en,
    input  wire                   sign,
    input  wire signed [EW-1:0]   total_exp,
    input  wire [WORK_W-1:0]      sig,
    input  wire                   sticky,
    input  wire                   zero_flag,
    input  wire                   nar_flag,
    output reg  [N-1:0]           bits,
    output reg                    zero_out,
    output reg                    nar_out
);

    localparam MAG_W     = N - 1;
    localparam EXP_W     = (ES > 0) ? ES : 1;
    localparam FRAC_W    = WORK_W - 1;
    localparam PAYLOAD_W = ((ES > 0) ? ES : 0) + FRAC_W + 1;
    localparam STREAM_W  = 2 * N + PAYLOAD_W + 8;
    localparam MW        = $clog2(2 * N) + 1;

    // ------------------------------------------------------------------------
    // STAGE E1: Regime Decomp, Payload Barrel Shift & Round-Up Predicate
    // ------------------------------------------------------------------------
    wire signed [EW-1:0] k;
    wire [EXP_W-1:0]     exp_bits;

    generate
        if (ES > 0) begin : gen_exp_decomp
            assign k        = total_exp >>> ES;
            assign exp_bits = total_exp[ES-1:0];
        end else begin : gen_no_exp_decomp
            assign k        = total_exp;
            assign exp_bits = 1'b0;
        end
    endgenerate

    wire r = !k[EW-1];

    reg [MW-1:0] m;
    always @(*) begin
        if (r) begin
            if (k >= $signed(MAG_W - 1)) m = MAG_W;
            else                         m = k + 1'b1;
        end else begin
            if ((-k) >= $signed(N))      m = N;
            else                         m = -k;
        end
    end

    wire [FRAC_W-1:0]    frac_bits = sig[WORK_W-2:0];
    wire [PAYLOAD_W-1:0] payload;
    generate
        if (ES > 0) begin : gen_payload_exp
            assign payload = {exp_bits[ES-1:0], frac_bits, sticky};
        end else begin : gen_payload_no_exp
            assign payload = {frac_bits, sticky};
        end
    endgenerate

    reg [STREAM_W-1:0] stream;
    reg [STREAM_W-1:0] raw_payload_r1, shifted_payload_r1, ones_mask, raw_payload_r0;

    always @(*) begin
        if (r) begin
            raw_payload_r1     = {1'b0, payload, {(STREAM_W - 1 - PAYLOAD_W){1'b0}}};
            shifted_payload_r1 = raw_payload_r1 >> m;
            ones_mask          = (m >= STREAM_W) ? {STREAM_W{1'b1}} : ({STREAM_W{1'b1}} << (STREAM_W - m));
            stream             = ones_mask | shifted_payload_r1;
        end else begin
            raw_payload_r0     = {1'b1, payload, {(STREAM_W - 1 - PAYLOAD_W){1'b0}}};
            stream             = raw_payload_r0 >> m;
        end
    end

    wire [MAG_W-1:0] unrounded_mag = stream[STREAM_W-1 -: MAG_W];
    wire             guard         = stream[STREAM_W - 1 - MAG_W];
    wire             round_bit     = stream[STREAM_W - 1 - MAG_W - 1];
    wire             sticky_tail   = |(stream[STREAM_W - 1 - MAG_W - 2 : 0]);
    wire             sticky_total  = sticky_tail | sticky;
    wire             lsb           = unrounded_mag[0];
    wire             round_up      = guard & (round_bit | sticky_total | lsb);

    wire             ovf_k_max     = (r && (k > $signed(N - 2)));
    wire             udf_k_min     = (!r && ((-k) > $signed(N - 2)));

    reg [MAG_W-1:0] s1_unrounded_mag;
    reg             s1_round_up, s1_ovf_k_max, s1_udf_k_min;
    reg             s1_sign, s1_zero, s1_nar;

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_unrounded_mag <= {MAG_W{1'b0}};
            s1_round_up      <= 1'b0;
            s1_ovf_k_max     <= 1'b0;
            s1_udf_k_min     <= 1'b0;
            s1_sign          <= 1'b0;
            s1_zero          <= 1'b1;
            s1_nar           <= 1'b0;
        end else if (en) begin
            s1_unrounded_mag <= unrounded_mag;
            s1_round_up      <= round_up;
            s1_ovf_k_max     <= ovf_k_max;
            s1_udf_k_min     <= udf_k_min;
            s1_sign          <= sign;
            s1_zero          <= zero_flag;
            s1_nar           <= nar_flag;
        end
    end

    // ------------------------------------------------------------------------
    // STAGE E2: RNE Increment, Saturation, Sign Negate & Registered Output
    // ------------------------------------------------------------------------
    localparam [MAG_W-1:0] MAX_POS = {MAG_W{1'b1}};
    localparam [MAG_W-1:0] MIN_POS = {{(MAG_W-1){1'b0}}, 1'b1};

    wire [MAG_W:0] mag_rounded_ext = {1'b0, s1_unrounded_mag} + s1_round_up;

    reg [MAG_W-1:0] mag_final;
    always @(*) begin
        if (mag_rounded_ext[MAG_W] || (mag_rounded_ext[MAG_W-1:0] > MAX_POS) || s1_ovf_k_max) begin
            mag_final = MAX_POS;
        end else if (s1_udf_k_min) begin
            mag_final = MIN_POS;
        end else if (!s1_zero && (mag_rounded_ext[MAG_W-1:0] == {MAG_W{1'b0}})) begin
            mag_final = MIN_POS;
        end else begin
            mag_final = mag_rounded_ext[MAG_W-1:0];
        end
    end

    wire [N-1:0] signed_bits = s1_sign ? (-{1'b0, mag_final}) : {1'b0, mag_final};

    reg [N-1:0] bits_next;
    always @(*) begin
        if (s1_nar)       bits_next = {1'b1, {(MAG_W){1'b0}}};
        else if (s1_zero) bits_next = {N{1'b0}};
        else              bits_next = signed_bits;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            bits     <= {N{1'b0}};
            zero_out <= 1'b1;
            nar_out  <= 1'b0;
        end else if (en) begin
            bits     <= bits_next;
            zero_out <= s1_zero && !s1_nar;
            nar_out  <= s1_nar;
        end
    end

endmodule
