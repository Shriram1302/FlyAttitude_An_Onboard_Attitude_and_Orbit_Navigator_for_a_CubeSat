`timescale 1ns/1ps

module posar_div #(
    parameter N      = 8,
    parameter ES     = 0,
    parameter WORK_W = N + 4,
    parameter EW     = $clog2(N) + ES + 4
)(
    input  wire                   sign_a,
    input  wire signed [EW-1:0]   total_exp_a,
    input  wire [WORK_W-1:0]      sig_a,
    input  wire                   zero_a,
    input  wire                   nar_a,

    input  wire                   sign_b,
    input  wire signed [EW-1:0]   total_exp_b,
    input  wire [WORK_W-1:0]      sig_b,
    input  wire                   zero_b,
    input  wire                   nar_b,

    output reg                    sign_r,
    output reg  signed [EW-1:0]   total_exp_r,
    output reg  [WORK_W-1:0]      sig_r,
    output reg                    sticky_r,
    output reg                    zero_r,
    output reg                    nar_r
);

    wire is_nar_any = nar_a | nar_b | zero_b; // Division by zero yields NaR

    // Dividend extended with guard bits for division
    localparam EXT_BITS = WORK_W + 3;
    localparam DIV_W    = WORK_W + EXT_BITS;

    wire [DIV_W-1:0] dividend = {sig_a, {EXT_BITS{1'b0}}};
    wire [DIV_W-1:0] divisor  = {{EXT_BITS{1'b0}}, sig_b};

    // Exact fast reciprocal division for N <= 8, general division for N > 8
    wire [4:0] div_b_idx = sig_b[WORK_W-2 -: 5];
    reg [26:0] recip_lut;
    always @(*) begin
        case (div_b_idx)
            5'd0:  recip_lut = 27'd67108864;
            5'd1:  recip_lut = 27'd65075263;
            5'd2:  recip_lut = 27'd63161284;
            5'd3:  recip_lut = 27'd61356676;
            5'd4:  recip_lut = 27'd59652324;
            5'd5:  recip_lut = 27'd58040099;
            5'd6:  recip_lut = 27'd56512728;
            5'd7:  recip_lut = 27'd55063684;
            5'd8:  recip_lut = 27'd53687092;
            5'd9:  recip_lut = 27'd52377650;
            5'd10: recip_lut = 27'd51130564;
            5'd11: recip_lut = 27'd49941481;
            5'd12: recip_lut = 27'd48806447;
            5'd13: recip_lut = 27'd47721859;
            5'd14: recip_lut = 27'd46684428;
            5'd15: recip_lut = 27'd45691142;
            5'd16: recip_lut = 27'd44739243;
            5'd17: recip_lut = 27'd43826197;
            5'd18: recip_lut = 27'd42949673;
            5'd19: recip_lut = 27'd42107523;
            5'd20: recip_lut = 27'd41297763;
            5'd21: recip_lut = 27'd40518560;
            5'd22: recip_lut = 27'd39768216;
            5'd23: recip_lut = 27'd39045158;
            5'd24: recip_lut = 27'd38347923;
            5'd25: recip_lut = 27'd37675152;
            5'd26: recip_lut = 27'd37025581;
            5'd27: recip_lut = 27'd36398028;
            5'd28: recip_lut = 27'd35791395;
            5'd29: recip_lut = 27'd35204650;
            5'd30: recip_lut = 27'd34636834;
            5'd31: recip_lut = 27'd34087043;
            default: recip_lut = 27'd0;
        endcase
    end

    wire [5:0] div_A = sig_a[WORK_W-1 -: 6];
    wire [5:0] div_B = sig_b[WORK_W-1 -: 6];
    wire [32:0] div_prod = div_A * recip_lut;
    wire [15:0] div_q_fast = div_prod[31:16];
    wire [21:0] div_rem_fast = {div_A, 15'b0} - (div_q_fast * div_B);
    wire        div_rem_sticky_fast = (div_rem_fast != 22'd0);

    wire [DIV_W-1:0] quot_gen = (sig_b != {WORK_W{1'b0}}) ? (dividend / divisor) : {DIV_W{1'b0}};
    wire [DIV_W-1:0] rem_gen  = (sig_b != {WORK_W{1'b0}}) ? (dividend % divisor) : {DIV_W{1'b0}};
    wire             rem_sticky_gen = (rem_gen != {DIV_W{1'b0}});

    wire [DIV_W-1:0] quot       = (N <= 8) ? {{DIV_W-16{1'b0}}, div_q_fast} : quot_gen;
    wire             rem_sticky = (N <= 8) ? div_rem_sticky_fast : rem_sticky_gen;

    // If sig_a >= sig_b, quotient has MSB at bit EXT_BITS
    wire a_ge_b = (sig_a >= sig_b);

    wire [WORK_W-1:0]    sig_norm = a_ge_b ? quot[EXT_BITS -: WORK_W] :
                                             quot[EXT_BITS-1 -: WORK_W];

    wire signed [EW-1:0] exp_diff = total_exp_a - total_exp_b;
    wire signed [EW-1:0] exp_norm = a_ge_b ? exp_diff : (exp_diff - 1'b1);

    wire sticky_norm = a_ge_b ? (rem_sticky | (|(quot[EXT_BITS-WORK_W : 0]))) :
                                (rem_sticky | (|(quot[EXT_BITS-1-WORK_W : 0])));

    always @(*) begin
        if (is_nar_any) begin
            nar_r       = 1'b1;
            zero_r      = 1'b0;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else if (zero_a) begin
            nar_r       = 1'b0;
            zero_r      = 1'b1;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else begin
            nar_r       = 1'b0;
            zero_r      = 1'b0;
            sign_r      = sign_a ^ sign_b;
            total_exp_r = exp_norm;
            sig_r       = sig_norm;
            sticky_r    = sticky_norm;
        end
    end

endmodule
