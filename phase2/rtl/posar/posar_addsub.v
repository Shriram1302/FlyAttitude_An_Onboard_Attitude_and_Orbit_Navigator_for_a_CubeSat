`timescale 1ns/1ps

module posar_addsub #(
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

    input  wire                   sub_sel,

    output reg                    sign_r,
    output reg  signed [EW-1:0]   total_exp_r,
    output reg  [WORK_W-1:0]      sig_r,
    output reg                    sticky_r,
    output reg                    zero_r,
    output reg                    nar_r
);

    wire eff_sign_b = sign_b ^ sub_sel;

    // Special cases
    wire is_nar_any   = nar_a | nar_b;
    wire is_both_zero = zero_a & zero_b;

    // Dominant operand detection
    wire a_is_larger = (total_exp_a > total_exp_b) ||
                       ((total_exp_a == total_exp_b) && (sig_a >= sig_b));

    wire                 sign_dom = a_is_larger ? sign_a      : eff_sign_b;
    wire signed [EW-1:0] exp_dom  = a_is_larger ? total_exp_a : total_exp_b;
    wire [WORK_W-1:0]    sig_dom  = a_is_larger ? sig_a       : sig_b;

    wire                 sign_oth = a_is_larger ? eff_sign_b  : sign_a;
    wire signed [EW-1:0] exp_oth  = a_is_larger ? total_exp_b : total_exp_a;
    wire [WORK_W-1:0]    sig_oth  = a_is_larger ? sig_b       : sig_a;

    // Alignment shift calculation
    wire signed [EW-1:0] diff_exp = exp_dom - exp_oth;
    wire [EW-1:0] shift_amt = (diff_exp > (WORK_W + 2)) ? (WORK_W + 2) : diff_exp[EW-1:0];

    // Align smaller significand with sticky collection
    wire [(2*WORK_W + 2)-1:0] sig_oth_wide = {sig_oth, {(WORK_W + 2){1'b0}}} >> shift_amt;
    wire [WORK_W-1:0] sig_oth_aligned      = sig_oth_wide[(2*WORK_W + 2)-1 -: WORK_W];
    wire              sticky_shifted       = |(sig_oth_wide[WORK_W + 1 : 0]);

    // Effective operation
    wire same_sign = (sign_dom == sign_oth);

    // --- Addition Path ---
    wire [WORK_W:0]   sum_ext  = {1'b0, sig_dom} + {1'b0, sig_oth_aligned};
    wire              carry    = sum_ext[WORK_W];
    wire [WORK_W-1:0] sig_add  = carry ? sum_ext[WORK_W:1] : sum_ext[WORK_W-1:0];
    wire signed [EW-1:0] exp_add = carry ? (exp_dom + 1'b1) : exp_dom;
    wire              sticky_add = carry ? (sticky_shifted | sum_ext[0]) : sticky_shifted;

    // --- Subtraction Path ---
    wire [WORK_W:0]   diff_ext = {sig_dom, 1'b0} - {sig_oth_aligned, sticky_shifted};
    wire [WORK_W-1:0] diff_mag = diff_ext[WORK_W:1];
    wire              diff_sticky = diff_ext[0];

    localparam LZ_W = $clog2(WORK_W + 1);
    wire [LZ_W-1:0] lz_sub;
    wire            lz_valid;

    posar_lzc #(
        .WIDTH (WORK_W),
        .CW    (LZ_W)
    ) u_lzc_sub (
        .data_in (diff_mag),
        .count   (lz_sub),
        .valid   (lz_valid)
    );

    wire [WORK_W-1:0]    sig_sub    = diff_mag << lz_sub;
    wire [EW-1:0]        lz_sub_ext = lz_sub;
    wire signed [EW-1:0] exp_sub    = exp_dom - $signed(lz_sub_ext);
    wire                 sub_is_zero = ~lz_valid;

    // Core outputs
    wire [WORK_W-1:0]    sig_core    = same_sign ? sig_add : sig_sub;
    wire signed [EW-1:0] exp_core    = same_sign ? exp_add : exp_sub;
    wire                 sticky_core = same_sign ? sticky_add : diff_sticky;
    wire                 zero_core   = same_sign ? 1'b0 : sub_is_zero;
    wire                 sign_core   = same_sign ? sign_dom : (sub_is_zero ? 1'b0 : sign_dom);

    // Final multiplexing with zero/nar cases
    always @(*) begin
        if (is_nar_any) begin
            nar_r       = 1'b1;
            zero_r      = 1'b0;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else if (is_both_zero) begin
            nar_r       = 1'b0;
            zero_r      = 1'b1;
            sign_r      = 1'b0;
            total_exp_r = {EW{1'b0}};
            sig_r       = {WORK_W{1'b0}};
            sticky_r    = 1'b0;
        end else if (zero_a) begin
            nar_r       = 1'b0;
            zero_r      = 1'b0;
            sign_r      = eff_sign_b;
            total_exp_r = total_exp_b;
            sig_r       = sig_b;
            sticky_r    = 1'b0;
        end else if (zero_b) begin
            nar_r       = 1'b0;
            zero_r      = 1'b0;
            sign_r      = sign_a;
            total_exp_r = total_exp_a;
            sig_r       = sig_a;
            sticky_r    = 1'b0;
        end else begin
            nar_r       = 1'b0;
            zero_r      = zero_core;
            sign_r      = sign_core;
            total_exp_r = exp_core;
            sig_r       = sig_core;
            sticky_r    = sticky_core;
        end
    end

endmodule
