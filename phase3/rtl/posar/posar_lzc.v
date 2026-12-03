`timescale 1ns/1ps

// ============================================================================
// Pure Verilog-2001 Logarithmic Binary-Tree Leading Zero Counter (LZC)
// Balanced O(log2 WIDTH) logic depth for high-Fmax (75-100+ MHz) synthesis
// ============================================================================

module posar_lzc #(
    parameter WIDTH = 8,
    parameter CW    = $clog2(WIDTH + 1)
)(
    input  wire [WIDTH-1:0] data_in,
    output wire [CW-1:0]    count,
    output wire             valid
);

    localparam LOG2 = (WIDTH <= 2)   ? 1 :
                      (WIDTH <= 4)   ? 2 :
                      (WIDTH <= 8)   ? 3 :
                      (WIDTH <= 16)  ? 4 :
                      (WIDTH <= 32)  ? 5 :
                      (WIDTH <= 64)  ? 6 :
                      (WIDTH <= 128) ? 7 : 8;
    localparam P2   = (1 << LOG2);

    // Zero-pad LSBs up to next power of 2 (P2)
    wire [P2-1:0] pad;
    generate
        if (P2 == WIDTH) begin : gen_no_pad
            assign pad = data_in;
        end else begin : gen_lsb_pad
            assign pad = {data_in, {(P2 - WIDTH){1'b0}}};
        end
    endgenerate

    // Balanced tree storage: valid flags and LOG2-bit offsets per level
    wire [P2-1:0]      level_v [0:LOG2];
    wire [P2*LOG2-1:0] level_c [0:LOG2];

    genvar k, lvl;
    generate
        for (k = 0; k < P2; k = k + 1) begin : gen_lvl0
            assign level_v[0][k] = pad[k];
            assign level_c[0][k*LOG2 +: LOG2] = {LOG2{1'b0}};
        end

        for (lvl = 0; lvl < LOG2; lvl = lvl + 1) begin : gen_tree_lvl
            localparam N_OUT = P2 >> (lvl + 1);
            for (k = 0; k < N_OUT; k = k + 1) begin : gen_node
                wire            hi_v = level_v[lvl][2*k + 1];
                wire            lo_v = level_v[lvl][2*k];
                wire [LOG2-1:0] hi_c = level_c[lvl][(2*k + 1)*LOG2 +: LOG2];
                wire [LOG2-1:0] lo_c = level_c[lvl][(2*k)*LOG2     +: LOG2];
                wire [LOG2-1:0] bit_mask = ({{(LOG2-1){1'b0}}, 1'b1} << lvl);

                assign level_v[lvl+1][k] = hi_v | lo_v;
                assign level_c[lvl+1][k*LOG2 +: LOG2] =
                    (hi_v ? hi_c : (lo_c | bit_mask));
            end
            if (N_OUT < P2) begin : gen_unused_tie
                assign level_v[lvl+1][P2-1 : N_OUT] = {(P2 - N_OUT){1'b0}};
                assign level_c[lvl+1][P2*LOG2-1 : N_OUT*LOG2] = {((P2 - N_OUT)*LOG2){1'b0}};
            end
        end
    endgenerate

    assign valid = level_v[LOG2][0];

    generate
        if (CW > LOG2) begin : gen_cw_ext
            assign count = valid ? {{(CW-LOG2){1'b0}}, level_c[LOG2][0 +: LOG2]}
                                 : WIDTH[CW-1:0];
        end else begin : gen_cw_fit
            assign count = valid ? level_c[LOG2][0 +: CW]
                                 : WIDTH[CW-1:0];
        end
    endgenerate

endmodule
