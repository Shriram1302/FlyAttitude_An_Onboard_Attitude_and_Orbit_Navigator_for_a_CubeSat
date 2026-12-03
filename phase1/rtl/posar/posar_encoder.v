`timescale 1ns/1ps

module posar_encoder #(
    parameter N      = 8,
    parameter ES     = 0,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire                   sign,
    input  wire signed [EW-1:0]   total_exp,
    input  wire [WORK_W-1:0]      sig,
    input  wire                   sticky,
    input  wire                   zero_flag,
    input  wire                   nar_flag,
    output reg  [N-1:0]           bits
);

    localparam MAG_W     = N - 1;
    localparam EXP_W     = (ES > 0) ? ES : 1;
    localparam FRAC_W    = WORK_W - 1; // Implicit 1 dropped
    localparam PAYLOAD_W = ((ES > 0) ? ES : 0) + FRAC_W + 1; // exp + frac + sticky
    localparam STREAM_W  = 2 * N + PAYLOAD_W + 8;
    localparam MW        = $clog2(2 * N) + 1;

    // Exponent decomposition: E = (k * 2^ES) + exp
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

    // Regime run direction and count
    wire r = !k[EW-1];

    reg [MW-1:0] m;
    always @(*) begin
        if (r) begin
            // For k >= 0, m = k + 1. Saturated when m >= MAG_W
            if (k >= $signed(MAG_W - 1))
                m = MAG_W;
            else
                m = k + 1'b1;
        end else begin
            // For k < 0, m = -k
            if ((-k) >= $signed(N))
                m = N;
            else
                m = -k;
        end
    end

    // Drop implicit 1 to get fraction bits
    wire [FRAC_W-1:0] frac_bits = sig[WORK_W-2:0];

    // Payload: {exponent, fraction, sticky}
    wire [PAYLOAD_W-1:0] payload;
    generate
        if (ES > 0) begin : gen_payload_exp
            assign payload = {exp_bits[ES-1:0], frac_bits, sticky};
        end else begin : gen_payload_no_exp
            assign payload = {frac_bits, sticky};
        end
    endgenerate

    // Bitstream generation using unified shifting
    reg [STREAM_W-1:0] stream;
    reg [STREAM_W-1:0] raw_payload_r1;
    reg [STREAM_W-1:0] shifted_payload_r1;
    reg [STREAM_W-1:0] ones_mask;
    reg [STREAM_W-1:0] raw_payload_r0;

    always @(*) begin
        if (r) begin
            // Regime r=1: run of m 1s, followed by terminating 0, then payload
            raw_payload_r1     = {1'b0, payload, {(STREAM_W - 1 - PAYLOAD_W){1'b0}}};
            shifted_payload_r1 = raw_payload_r1 >> m;
            ones_mask          = (m >= STREAM_W) ? {STREAM_W{1'b1}} : ({STREAM_W{1'b1}} << (STREAM_W - m));
            stream             = ones_mask | shifted_payload_r1;
        end else begin
            // Regime r=0: run of m 0s, followed by terminating 1, then payload
            raw_payload_r0     = {1'b1, payload, {(STREAM_W - 1 - PAYLOAD_W){1'b0}}};
            stream             = raw_payload_r0 >> m;
        end
    end

    // --- Round to Nearest Even (RNE) ---
    // Top MAG_W bits are the unrounded magnitude
    wire [MAG_W-1:0] unrounded_mag = stream[STREAM_W-1 -: MAG_W];
    wire             guard         = stream[STREAM_W - 1 - MAG_W];
    wire             round_bit     = stream[STREAM_W - 1 - MAG_W - 1];
    wire             sticky_tail   = |(stream[STREAM_W - 1 - MAG_W - 2 : 0]);
    wire             sticky_total  = sticky_tail | sticky;
    wire             lsb           = unrounded_mag[0];

    // RNE condition
    wire round_up = guard & (round_bit | sticky_total | lsb);

    // Rounded magnitude
    wire [MAG_W:0] mag_rounded_ext = {1'b0, unrounded_mag} + round_up;

    // Saturation to maxpos (all 1s) and minpos (1)
    localparam [MAG_W-1:0] MAX_POS = {MAG_W{1'b1}};
    localparam [MAG_W-1:0] MIN_POS = {{(MAG_W-1){1'b0}}, 1'b1};
    reg [MAG_W-1:0] mag_final;

    always @(*) begin
        if (mag_rounded_ext[MAG_W] || (mag_rounded_ext[MAG_W-1:0] > MAX_POS) || (r && (k > $signed(N - 2)))) begin
            mag_final = MAX_POS;
        end else if (!r && ((-k) > $signed(N - 2))) begin
            mag_final = MIN_POS;
        end else if (!zero_flag && (mag_rounded_ext[MAG_W-1:0] == {MAG_W{1'b0}})) begin
            mag_final = MIN_POS;
        end else begin
            mag_final = mag_rounded_ext[MAG_W-1:0];
        end
    end

    // Sign application
    wire [N-1:0] signed_bits = sign ? (-{1'b0, mag_final}) : {1'b0, mag_final};

    // Final result selection
    always @(*) begin
        if (nar_flag) begin
            bits = {1'b1, {(MAG_W){1'b0}}};
        end else if (zero_flag) begin
            bits = {N{1'b0}};
        end else begin
            bits = signed_bits;
        end
    end

endmodule
