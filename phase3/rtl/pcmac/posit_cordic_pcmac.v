`timescale 1ns/1ps

// ============================================================================
// FlyAttitude Unified Posit FMA-CORDIC Coprocessor (P-CMAC)
// Aligned with FlyAttitude DPR (Fig. 2 & Fig. 4, Team Flylogic M2026-095)
//
// Features:
//   - Build-time parameterized Posit format: default P(32,2), also P(16,1)
//   - Dual-FMA shared posit datapath + Posit angle adder (no fixed-point CORDIC!)
//   - Exact Posit constants ROM: c_i = 2^-i, alpha_i = atan(2^-i), PI, PI/2, 1/K
//   - Operating Modes (PCMAC_CONFIG[2:0]):
//       3'd0 : FMA        -> result = A * B + C
//       3'd1 : ADD        -> result = A + B
//       3'd2 : SUB        -> result = A - B
//       3'd3 : MUL        -> result = A * B
//       3'd4 : QUIRE_MAC  -> Q <= Q (+/-) A * B; result = round_RNE(Q)
//       3'd5 : CORDIC_ROT -> (X_out, Y_out) = rot(X_in, Y_in, Z_in [rad])
//       3'd6 : CORDIC_VEC -> X_out = hypot(X_in, Y_in), Z_out = atan2(Y_in, X_in)
//   - Optional 512-bit (P32) / 256-bit (P16) Quire accumulator (bypassed in CORDIC)
//   - Full PicoRV32 MMIO register interface + error/NaR/timeout/interrupt support
//
// MMIO Register Map (word-aligned offset from 0x5000_0000):
//   0x00 PCMAC_CTRL       (R/W) W:[0]=start, [1]=clr_quire, [2]=irq_en, [3]=clr_err
//                               R:{25'd0, err_timeout, err_nar, err_illegal, busy, done}
//   0x04 PCMAC_CONFIG     (R/W) [2:0]=mode, [3]=quire_sub, [9:4]=iter_count (default 24/16)
//   0x08 PCMAC_STATUS     (RO)  {perf_cycles[15:0], 10'd0, q_nar, q_zero, err_nar, err_illegal, done, busy}
//   0x0C PCMAC_A_IN       (R/W) 32-bit Posit Operand A
//   0x10 PCMAC_B_IN       (R/W) 32-bit Posit Operand B
//   0x14 PCMAC_C_IN       (R/W) 32-bit Posit Operand C
//   0x18 PCMAC_X_IN       (R/W) 32-bit Posit X Input
//   0x1C PCMAC_Y_IN       (R/W) 32-bit Posit Y Input
//   0x20 PCMAC_Z_IN       (R/W) 32-bit Posit Z Angle Input (radians)
//   0x24 PCMAC_RESULT     (RO)  Primary result (auto-stalls while busy)
//   0x28 PCMAC_X_OUT      (RO)  CORDIC X_out / Magnitude (auto-stalls while busy)
//   0x2C PCMAC_Y_OUT      (RO)  CORDIC Y_out (auto-stalls while busy)
//   0x30 PCMAC_Z_OUT      (RO)  CORDIC Z_out / Angle rad (auto-stalls while busy)
//   0x34 PCMAC_QUIRE_CTRL (R/W) [3:0]=word_idx (0..15 for 512b), [4]=clr_quire
//   0x38 PCMAC_QUIRE_DATA (RO)  32-bit slice of Quire[word_idx*32 +: 32]
//   0x3C PCMAC_PERF       (RO)  Cycle count of last completed operation
// ============================================================================

module posit_cordic_pcmac #(
    parameter N         = 16,
    parameter ES        = 1,
    parameter MAX_ITER  = (N <= 16) ? 16 : 24
)(
    input  wire        clk,
    input  wire        rst_n,

    // PicoRV32 MMIO Slave Interface
    input  wire        mem_valid,
    input  wire        mem_instr,
    output reg         mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [ 3:0] mem_wstrb,
    output reg  [31:0] mem_rdata,

    // Interrupt pulse on completion / error (if irq_en)
    output reg         irq
);

    localparam QUIRE_W = (N <= 16) ? 256 : 512;
    localparam [N-1:0] POSIT_ZERO = {N{1'b0}};
    localparam [N-1:0] POSIT_NAR  = {1'b1, {(N-1){1'b0}}};
    localparam [N-1:0] POSIT_ONE  = {2'b01, {(N-2){1'b0}}};

    // Exact Posit constants for PI, PI/2, and 1/K_MAX_ITER
    localparam [N-1:0] POSIT_PI       = (N <= 16) ? 16'h5922 : 32'h4C90FDAA;
    localparam [N-1:0] POSIT_PI_HALF  = (N <= 16) ? 16'h4922 : 32'h4490FDAA;
    localparam [N-1:0] POSIT_NEG_PIH  = (N <= 16) ? 16'hB6DE : 32'hBB6F0256;
    localparam [N-1:0] POSIT_NEG_PI   = (N <= 16) ? 16'hA6DE : 32'hB36F0256;
    localparam [N-1:0] POSIT_K_INV    = (N <= 16) ? 16'h336F : 32'h39B74EDB;

    // Operating modes
    localparam [2:0] MODE_FMA        = 3'd0;
    localparam [2:0] MODE_ADD        = 3'd1;
    localparam [2:0] MODE_SUB        = 3'd2;
    localparam [2:0] MODE_MUL        = 3'd3;
    localparam [2:0] MODE_QUIRE_MAC  = 3'd4;
    localparam [2:0] MODE_CORDIC_ROT = 3'd5;
    localparam [2:0] MODE_CORDIC_VEC = 3'd6;

    // ------------------------------------------------------------------------
    // Posit Constants ROM: c_i = 2^-i, alpha_i = atan(2^-i)
    // ------------------------------------------------------------------------
    function [N-1:0] get_c_const;
        input [4:0] idx;
        begin
            if (N <= 16) begin
                case (idx)
                    5'd0:  get_c_const = 16'h4000;
                    5'd1:  get_c_const = 16'h3000;
                    5'd2:  get_c_const = 16'h2000;
                    5'd3:  get_c_const = 16'h1800;
                    5'd4:  get_c_const = 16'h1000;
                    5'd5:  get_c_const = 16'h0C00;
                    5'd6:  get_c_const = 16'h0800;
                    5'd7:  get_c_const = 16'h0600;
                    5'd8:  get_c_const = 16'h0400;
                    5'd9:  get_c_const = 16'h0300;
                    5'd10: get_c_const = 16'h0200;
                    5'd11: get_c_const = 16'h0180;
                    5'd12: get_c_const = 16'h0100;
                    5'd13: get_c_const = 16'h00C0;
                    5'd14: get_c_const = 16'h0080;
                    5'd15: get_c_const = 16'h0060;
                    default: get_c_const = 16'h0000;
                endcase
            end else begin
                case (idx)
                    5'd0:  get_c_const = 32'h40000000;
                    5'd1:  get_c_const = 32'h38000000;
                    5'd2:  get_c_const = 32'h30000000;
                    5'd3:  get_c_const = 32'h28000000;
                    5'd4:  get_c_const = 32'h20000000;
                    5'd5:  get_c_const = 32'h1C000000;
                    5'd6:  get_c_const = 32'h18000000;
                    5'd7:  get_c_const = 32'h14000000;
                    5'd8:  get_c_const = 32'h10000000;
                    5'd9:  get_c_const = 32'h0E000000;
                    5'd10: get_c_const = 32'h0C000000;
                    5'd11: get_c_const = 32'h0A000000;
                    5'd12: get_c_const = 32'h08000000;
                    5'd13: get_c_const = 32'h07000000;
                    5'd14: get_c_const = 32'h06000000;
                    5'd15: get_c_const = 32'h05000000;
                    5'd16: get_c_const = 32'h04000000;
                    5'd17: get_c_const = 32'h03800000;
                    5'd18: get_c_const = 32'h03000000;
                    5'd19: get_c_const = 32'h02800000;
                    5'd20: get_c_const = 32'h02000000;
                    5'd21: get_c_const = 32'h01C00000;
                    5'd22: get_c_const = 32'h01800000;
                    5'd23: get_c_const = 32'h01400000;
                    default: get_c_const = 32'h00000000;
                endcase
            end
        end
    endfunction

    function [N-1:0] get_alpha_const;
        input [4:0] idx;
        begin
            if (N <= 16) begin
                case (idx)
                    5'd0:  get_alpha_const = 16'h3922;
                    5'd1:  get_alpha_const = 16'h2DAC;
                    5'd2:  get_alpha_const = 16'h1FAE;
                    5'd3:  get_alpha_const = 16'h17EB;
                    5'd4:  get_alpha_const = 16'h0FFD;
                    5'd5:  get_alpha_const = 16'h0BFF;
                    5'd6:  get_alpha_const = 16'h0800;
                    5'd7:  get_alpha_const = 16'h0600;
                    5'd8:  get_alpha_const = 16'h0400;
                    5'd9:  get_alpha_const = 16'h0300;
                    5'd10: get_alpha_const = 16'h0200;
                    5'd11: get_alpha_const = 16'h0180;
                    5'd12: get_alpha_const = 16'h0100;
                    5'd13: get_alpha_const = 16'h00C0;
                    5'd14: get_alpha_const = 16'h0080;
                    5'd15: get_alpha_const = 16'h0060;
                    default: get_alpha_const = 16'h0000;
                endcase
            end else begin
                case (idx)
                    5'd0:  get_alpha_const = 32'h3C90FDAA;
                    5'd1:  get_alpha_const = 32'h36D63383;
                    5'd2:  get_alpha_const = 32'h2FADBAFD;
                    5'd3:  get_alpha_const = 32'h27EADD4D;
                    5'd4:  get_alpha_const = 32'h1FFD56EE;
                    5'd5:  get_alpha_const = 32'h1BFF556F;
                    5'd6:  get_alpha_const = 32'h17FFD557;
                    5'd7:  get_alpha_const = 32'h13FFF555;
                    5'd8:  get_alpha_const = 32'h0FFFFEAB;
                    5'd9:  get_alpha_const = 32'h0DFFFFAB;
                    5'd10: get_alpha_const = 32'h0BFFFFEB;
                    5'd11: get_alpha_const = 32'h09FFFFFB;
                    5'd12: get_alpha_const = 32'h07FFFFFF;
                    5'd13: get_alpha_const = 32'h07000000;
                    5'd14: get_alpha_const = 32'h06000000;
                    5'd15: get_alpha_const = 32'h05000000;
                    5'd16: get_alpha_const = 32'h04000000;
                    5'd17: get_alpha_const = 32'h03800000;
                    5'd18: get_alpha_const = 32'h03000000;
                    5'd19: get_alpha_const = 32'h02800000;
                    5'd20: get_alpha_const = 32'h02000000;
                    5'd21: get_alpha_const = 32'h01C00000;
                    5'd22: get_alpha_const = 32'h01800000;
                    5'd23: get_alpha_const = 32'h01400000;
                    default: get_alpha_const = 32'h00000000;
                endcase
            end
        end
    endfunction

    // ------------------------------------------------------------------------
    // MMIO Configuration & Operand Registers
    // ------------------------------------------------------------------------
    reg [2:0]  reg_mode;
    reg        reg_quire_sub;
    reg [5:0]  reg_iter_cfg;
    reg        reg_irq_en;
    reg [3:0]  reg_quire_idx;

    reg [N-1:0] reg_op_a, reg_op_b, reg_op_c;
    reg [N-1:0] reg_x_in, reg_y_in, reg_z_in;

    reg [N-1:0] reg_result;
    reg [N-1:0] reg_x_out, reg_y_out, reg_z_out;
    reg [15:0]  reg_perf_cycles;

    reg         cmd_start, cmd_clr_quire, cmd_clr_err;
    reg         busy, done;
    reg         err_illegal, err_nar, err_timeout;

    // ------------------------------------------------------------------------
    // Shared Posit Datapath: Dual-FMA Lanes + Posit Angle Adder + Quire
    // ------------------------------------------------------------------------
    wire fma1_en, fma2_en, ang_en, quire_en;

    reg [N-1:0] fma1_a, fma1_b, fma1_c;
    wire [N-1:0] fma1_res;
    wire         fma1_zero, fma1_nar;

    posar_fma_pipe #(.N(N), .ES(ES)) u_fma_lane1 (
        .clk(clk), .rst_n(rst_n), .en(fma1_en),
        .a_in(fma1_a), .b_in(fma1_b), .c_in(fma1_c),
        .result(fma1_res), .zero(fma1_zero), .nar(fma1_nar)
    );

    reg [N-1:0] fma2_a, fma2_b, fma2_c;
    wire [N-1:0] fma2_res;
    wire         fma2_zero, fma2_nar;

    posar_fma_pipe #(.N(N), .ES(ES)) u_fma_lane2 (
        .clk(clk), .rst_n(rst_n), .en(fma2_en),
        .a_in(fma2_a), .b_in(fma2_b), .c_in(fma2_c),
        .result(fma2_res), .zero(fma2_zero), .nar(fma2_nar)
    );

    reg [N-1:0] ang_a, ang_b;
    reg [1:0]   ang_op;
    wire [N-1:0] ang_res;
    wire         ang_zero, ang_nar;

    posar_add_pipe #(.N(N), .ES(ES)) u_angle_adder (
        .clk(clk), .rst_n(rst_n), .en(ang_en),
        .a_in(ang_a), .b_in(ang_b), .sub_sel(ang_op[0]),
        .result(ang_res), .zero(ang_zero), .nar(ang_nar)
    );

    reg                q_load;
    wire [QUIRE_W-1:0] q_word_full;
    wire [N-1:0]       q_posit_out;
    wire               q_zero, q_nar;

    posar_quire_param #(.N(N), .ES(ES)) u_quire (
        .clk    (clk),
        .rst_n  (rst_n),
        .en     (quire_en),
        .clr    (cmd_clr_quire),
        .sub    (reg_quire_sub),
        .load   (q_load),
        .a_in   (reg_op_a),
        .b_in   (reg_op_b),
        .q_out  (q_word_full),
        .p_out  (q_posit_out),
        .q_zero (q_zero),
        .q_nar  (q_nar)
    );

    // ------------------------------------------------------------------------
    // Sequencer / Controller State Machine
    // ------------------------------------------------------------------------
    localparam [3:0] PIPE_WAIT_MAX  = 4'd10; // 1 reg-mux + 9-stage posar_fma_pipe / posar_add_pipe
    localparam [3:0] QUIRE_WAIT_MAX = 4'd14; // Matches 14-stage MREG/PREG + 128b Quire

    localparam [3:0] S_IDLE        = 4'd0;
    localparam [3:0] S_FMA_WAIT    = 4'd1;
    localparam [3:0] S_QUIRE_WAIT  = 4'd2;
    localparam [3:0] S_CORDIC_PREP = 4'd8;
    localparam [3:0] S_CORDIC_ITER = 4'd9;
    localparam [3:0] S_CORDIC_GAIN = 4'd10;
    localparam [3:0] S_DONE        = 4'd11;

    reg [3:0]   state;
    reg [3:0]   pipe_cnt;

    assign fma1_en  = (state == S_FMA_WAIT) || (state == S_CORDIC_ITER) || (state == S_CORDIC_GAIN);
    assign fma2_en  = (state == S_CORDIC_ITER) || (state == S_CORDIC_GAIN);
    assign ang_en   = (state == S_CORDIC_PREP) || (state == S_CORDIC_ITER);
    assign quire_en = cmd_clr_quire || q_load || (state == S_QUIRE_WAIT);
    reg [4:0]   iter_idx;
    reg [5:0]   iter_limit;
    reg [N-1:0] x_reg, y_reg, z_reg;
    reg [15:0]  cyc_cnt;

    // CORDIC direction bit d_i:
    //   ROTATION  (mode=5): d_i = +1 if z_reg >= 0 (sign bit 0), else -1
    //   VECTORING (mode=6): d_i = -1 if y_reg >= 0 (sign bit 0), else +1
    wire dir_pos = (reg_mode == MODE_CORDIC_ROT) ? (~z_reg[N-1]) : (y_reg[N-1]);
    wire [N-1:0] c_cur     = get_c_const(iter_idx);
    wire [N-1:0] alpha_cur = get_alpha_const(iter_idx);

    // Negate posit helper (two's complement, safe for zero & NaR)
    wire [N-1:0] neg_y_in = -reg_y_in;
    wire [N-1:0] neg_x_in = -reg_x_in;
    wire [N-1:0] neg_c    = -c_cur;

    // Registered Datapath Inputs + Multiplexer (isolates ROM/FSM muxes from Posit Decoder)
    reg [N-1:0] next_fma1_a, next_fma1_b, next_fma1_c;
    reg [N-1:0] next_fma2_a, next_fma2_b, next_fma2_c;
    reg [N-1:0] next_ang_a,  next_ang_b;
    reg [1:0]   next_ang_op;

    always @(*) begin
        next_fma1_a = POSIT_ZERO; next_fma1_b = POSIT_ZERO; next_fma1_c = POSIT_ZERO;
        next_fma2_a = POSIT_ZERO; next_fma2_b = POSIT_ZERO; next_fma2_c = POSIT_ZERO;
        next_ang_a  = POSIT_ZERO; next_ang_b  = POSIT_ZERO; next_ang_op = 2'b00;

        case (state)
            S_FMA_WAIT: begin
                case (reg_mode)
                    MODE_FMA: begin next_fma1_a = reg_op_a; next_fma1_b = reg_op_b;  next_fma1_c = reg_op_c;  end
                    MODE_ADD: begin next_fma1_a = reg_op_a; next_fma1_b = POSIT_ONE; next_fma1_c = reg_op_b;  end
                    MODE_SUB: begin next_fma1_a = reg_op_a; next_fma1_b = POSIT_ONE; next_fma1_c = -reg_op_b; end
                    MODE_MUL: begin next_fma1_a = reg_op_a; next_fma1_b = reg_op_b;  next_fma1_c = POSIT_ZERO; end
                    default: ;
                endcase
            end
            S_CORDIC_PREP: begin
                // Quadrant pre-reduction for Rotation mode when |z_in| > pi/2
                if (reg_mode == MODE_CORDIC_ROT) begin
                    if ($signed(reg_z_in) > $signed(POSIT_PI_HALF)) begin
                        next_ang_a = reg_z_in; next_ang_b = POSIT_PI_HALF; next_ang_op = 2'b01; // z - pi/2
                    end else if ($signed(reg_z_in) < $signed(POSIT_NEG_PIH)) begin
                        next_ang_a = reg_z_in; next_ang_b = POSIT_PI_HALF; next_ang_op = 2'b00; // z + pi/2
                    end else begin
                        next_ang_a = reg_z_in; next_ang_b = POSIT_ZERO; next_ang_op = 2'b00;
                    end
                end
            end
            S_CORDIC_ITER: begin
                // x_{i+1} = x_i - d_i * (y_i * c_i)
                next_fma1_a = dir_pos ? neg_c : c_cur;
                next_fma1_b = y_reg;
                next_fma1_c = x_reg;
                // y_{i+1} = y_i + d_i * (x_i * c_i)
                next_fma2_a = dir_pos ? c_cur : neg_c;
                next_fma2_b = x_reg;
                next_fma2_c = y_reg;
                // z_{i+1} = z_i - d_i * alpha_i
                next_ang_a  = z_reg;
                next_ang_b  = alpha_cur;
                next_ang_op = dir_pos ? 2'b01 : 2'b00;
            end
            S_CORDIC_GAIN: begin
                next_fma1_a = x_reg; next_fma1_b = POSIT_K_INV; next_fma1_c = POSIT_ZERO;
                next_fma2_a = y_reg; next_fma2_b = POSIT_K_INV; next_fma2_c = POSIT_ZERO;
            end
            default: ;
        endcase
    end

    always @(posedge clk) begin
        if (fma1_en) begin fma1_a <= next_fma1_a; fma1_b <= next_fma1_b; fma1_c <= next_fma1_c; end
        if (fma2_en) begin fma2_a <= next_fma2_a; fma2_b <= next_fma2_b; fma2_c <= next_fma2_c; end
        if (ang_en)  begin ang_a  <= next_ang_a;  ang_b  <= next_ang_b;  ang_op <= next_ang_op;  end
    end

    // Input NaR check per mode
    wire arith_in_nar = (reg_op_a == POSIT_NAR) || (reg_op_b == POSIT_NAR) ||
                        ((reg_mode == MODE_FMA) && (reg_op_c == POSIT_NAR));
    wire cordic_in_nar = (reg_x_in == POSIT_NAR) || (reg_y_in == POSIT_NAR) ||
                         ((reg_mode == MODE_CORDIC_ROT) && (reg_z_in == POSIT_NAR));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= S_IDLE;
            busy            <= 1'b0;
            done            <= 1'b0;
            irq             <= 1'b0;
            err_illegal     <= 1'b0;
            err_nar         <= 1'b0;
            err_timeout     <= 1'b0;
            q_load          <= 1'b0;
            pipe_cnt        <= 4'd0;
            iter_idx        <= 5'd0;
            iter_limit      <= MAX_ITER[5:0];
            x_reg           <= POSIT_ZERO;
            y_reg           <= POSIT_ZERO;
            z_reg           <= POSIT_ZERO;
            reg_result      <= POSIT_ZERO;
            reg_x_out       <= POSIT_ZERO;
            reg_y_out       <= POSIT_ZERO;
            reg_z_out       <= POSIT_ZERO;
            reg_perf_cycles <= 16'd0;
            cyc_cnt         <= 16'd0;
        end else begin
            q_load <= 1'b0;
            irq    <= 1'b0;

            if (cmd_clr_err) begin
                err_illegal <= 1'b0;
                err_nar     <= 1'b0;
                err_timeout <= 1'b0;
            end

            case (state)
                S_IDLE: begin
                    if (cmd_start) begin
                        done        <= 1'b0;
                        err_illegal <= 1'b0;
                        err_nar     <= 1'b0;
                        err_timeout <= 1'b0;
                        cyc_cnt     <= 16'd1;

                        if (reg_mode > MODE_CORDIC_VEC) begin
                            // Illegal command: flag error, do not commit state
                            err_illegal     <= 1'b1;
                            done            <= 1'b1;
                            busy            <= 1'b0;
                            reg_perf_cycles <= 16'd1;
                            if (reg_irq_en) irq <= 1'b1;
                        end else if (reg_mode == MODE_QUIRE_MAC) begin
                            busy     <= 1'b1;
                            q_load   <= 1'b1;
                            pipe_cnt <= 4'd0;
                            state    <= S_QUIRE_WAIT;
                        end else if (reg_mode == MODE_CORDIC_ROT || reg_mode == MODE_CORDIC_VEC) begin
                            if (cordic_in_nar) begin
                                err_nar         <= 1'b1;
                                reg_result      <= POSIT_NAR;
                                reg_x_out       <= POSIT_NAR;
                                reg_y_out       <= POSIT_NAR;
                                reg_z_out       <= POSIT_NAR;
                                done            <= 1'b1;
                                busy            <= 1'b0;
                                reg_perf_cycles <= 16'd1;
                                if (reg_irq_en) irq <= 1'b1;
                            end else begin
                                busy       <= 1'b1;
                                pipe_cnt   <= 4'd0;
                                iter_limit <= (reg_iter_cfg == 6'd0 || reg_iter_cfg > MAX_ITER[5:0])
                                              ? MAX_ITER[5:0] : reg_iter_cfg;
                                state      <= S_CORDIC_PREP;
                            end
                        end else begin
                            // FMA / ADD / SUB / MUL
                            busy     <= 1'b1;
                            pipe_cnt <= 4'd0;
                            if (arith_in_nar) err_nar <= 1'b1;
                            state    <= S_FMA_WAIT;
                        end
                    end
                end

                S_FMA_WAIT: begin
                    cyc_cnt <= cyc_cnt + 16'd1;
                    if (pipe_cnt != PIPE_WAIT_MAX) begin
                        pipe_cnt <= pipe_cnt + 4'd1;
                    end else begin
                        pipe_cnt   <= 4'd0;
                        reg_result <= fma1_res;
                        if (fma1_nar) err_nar <= 1'b1;
                        state <= S_DONE;
                    end
                end

                S_QUIRE_WAIT: begin
                    cyc_cnt <= cyc_cnt + 16'd1;
                    if (pipe_cnt != QUIRE_WAIT_MAX) begin
                        pipe_cnt <= pipe_cnt + 4'd1;
                    end else begin
                        pipe_cnt   <= 4'd0;
                        reg_result <= q_posit_out;
                        if (q_nar) err_nar <= 1'b1;
                        state <= S_DONE;
                    end
                end

                S_CORDIC_PREP: begin
                    cyc_cnt  <= cyc_cnt + 16'd1;
                    iter_idx <= 5'd0;

                    if (reg_mode == MODE_CORDIC_ROT) begin
                        if (($signed(reg_z_in) > $signed(POSIT_PI_HALF)) || ($signed(reg_z_in) < $signed(POSIT_NEG_PIH))) begin
                            if (pipe_cnt != PIPE_WAIT_MAX) begin
                                pipe_cnt <= pipe_cnt + 4'd1;
                            end else begin
                                pipe_cnt <= 4'd0;
                                if ($signed(reg_z_in) > $signed(POSIT_PI_HALF)) begin
                                    x_reg <= neg_y_in;
                                    y_reg <= reg_x_in;
                                    z_reg <= ang_res;
                                end else begin
                                    x_reg <= reg_y_in;
                                    y_reg <= neg_x_in;
                                    z_reg <= ang_res;
                                end
                                state <= S_CORDIC_ITER;
                            end
                        end else begin
                            pipe_cnt <= 4'd0;
                            x_reg    <= reg_x_in;
                            y_reg    <= reg_y_in;
                            z_reg    <= reg_z_in;
                            state    <= S_CORDIC_ITER;
                        end
                    end else begin
                        // Vectoring mode quadrant mapping
                        if (reg_x_in == POSIT_ZERO && reg_y_in == POSIT_ZERO) begin
                            reg_x_out  <= POSIT_ZERO;
                            reg_y_out  <= POSIT_ZERO;
                            reg_z_out  <= POSIT_ZERO;
                            reg_result <= POSIT_ZERO;
                            state      <= S_DONE;
                        end else if (reg_x_in == POSIT_ZERO) begin
                            if (!reg_y_in[N-1]) begin
                                reg_x_out  <= reg_y_in;
                                reg_y_out  <= POSIT_ZERO;
                                reg_z_out  <= POSIT_PI_HALF;
                                reg_result <= reg_y_in;
                            end else begin
                                reg_x_out  <= neg_y_in;
                                reg_y_out  <= POSIT_ZERO;
                                reg_z_out  <= POSIT_NEG_PIH;
                                reg_result <= neg_y_in;
                            end
                            state <= S_DONE;
                        end else if (!reg_x_in[N-1]) begin
                            // Q1 or Q4 (x > 0)
                            x_reg    <= reg_x_in;
                            y_reg    <= reg_y_in;
                            z_reg    <= POSIT_ZERO;
                            pipe_cnt <= 4'd0;
                            state    <= S_CORDIC_ITER;
                        end else begin
                            // Q2 or Q3 (x < 0): rotate by +/- 180 deg
                            x_reg    <= neg_x_in;
                            y_reg    <= neg_y_in;
                            z_reg    <= (!reg_y_in[N-1]) ? POSIT_PI : POSIT_NEG_PI;
                            pipe_cnt <= 4'd0;
                            state    <= S_CORDIC_ITER;
                        end
                    end
                end

                S_CORDIC_ITER: begin
                    cyc_cnt <= cyc_cnt + 16'd1;
                    if (pipe_cnt != PIPE_WAIT_MAX) begin
                        pipe_cnt <= pipe_cnt + 4'd1;
                    end else begin
                        pipe_cnt <= 4'd0;
                        x_reg    <= fma1_res;
                        y_reg    <= fma2_res;
                        z_reg    <= ang_res;
                        if (iter_idx == iter_limit - 1) begin
                            state <= S_CORDIC_GAIN;
                        end else begin
                            iter_idx <= iter_idx + 5'd1;
                        end
                    end
                end

                S_CORDIC_GAIN: begin
                    cyc_cnt <= cyc_cnt + 16'd1;
                    if (pipe_cnt != PIPE_WAIT_MAX) begin
                        pipe_cnt <= pipe_cnt + 4'd1;
                    end else begin
                        pipe_cnt   <= 4'd0;
                        reg_x_out  <= fma1_res;
                        reg_y_out  <= (reg_mode == MODE_CORDIC_VEC) ? POSIT_ZERO : fma2_res;
                        reg_z_out  <= (reg_mode == MODE_CORDIC_VEC) ? z_reg : POSIT_ZERO;
                        reg_result <= fma1_res;
                        if (fma1_nar || fma2_nar) err_nar <= 1'b1;
                        state <= S_DONE;
                    end
                end

                S_DONE: begin
                    busy            <= 1'b0;
                    done            <= 1'b1;
                    reg_perf_cycles <= cyc_cnt;
                    if (reg_irq_en) irq <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    function [31:0] pad32;
        input [N-1:0] val;
        begin
            pad32 = 32'd0;
            pad32[N-1:0] = val;
        end
    endfunction

    // ------------------------------------------------------------------------
    // MMIO Read/Write Bus Decoder (Auto-Wait on Result Registers While Busy)
    // ------------------------------------------------------------------------
    localparam Q_WORDS = QUIRE_W / 32;
    wire [3:0] reg_addr = mem_addr[5:2];
    wire [31:0] quire_slice = (reg_quire_idx < Q_WORDS)
                              ? q_word_full[reg_quire_idx[$clog2(Q_WORDS)-1:0] * 32 +: 32]
                              : 32'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready     <= 1'b0;
            mem_rdata     <= 32'd0;
            reg_mode      <= MODE_FMA;
            reg_quire_sub <= 1'b0;
            reg_iter_cfg  <= MAX_ITER[5:0];
            reg_irq_en    <= 1'b0;
            reg_quire_idx <= 4'd0;
            reg_op_a      <= {N{1'b0}};
            reg_op_b      <= {N{1'b0}};
            reg_op_c      <= {N{1'b0}};
            reg_x_in      <= {N{1'b0}};
            reg_y_in      <= {N{1'b0}};
            reg_z_in      <= {N{1'b0}};
            cmd_start     <= 1'b0;
            cmd_clr_quire <= 1'b0;
            cmd_clr_err   <= 1'b0;
        end else begin
            mem_ready     <= 1'b0;
            cmd_start     <= 1'b0;
            cmd_clr_quire <= 1'b0;
            cmd_clr_err   <= 1'b0;

            if (mem_valid && !mem_ready) begin
                if (|mem_wstrb) begin
                    case (reg_addr)
                        4'h0: begin // 0x00 PCMAC_CTRL
                            if (mem_wdata[0] && !busy) cmd_start     <= 1'b1;
                            if (mem_wdata[1])          cmd_clr_quire <= 1'b1;
                            reg_irq_en <= mem_wdata[2];
                            if (mem_wdata[3])          cmd_clr_err   <= 1'b1;
                        end
                        4'h1: begin // 0x04 PCMAC_CONFIG
                            reg_mode      <= mem_wdata[2:0];
                            reg_quire_sub <= mem_wdata[3];
                            reg_iter_cfg  <= mem_wdata[9:4];
                        end
                        4'h3: reg_op_a <= mem_wdata[N-1:0]; // 0x0C A_IN
                        4'h4: reg_op_b <= mem_wdata[N-1:0]; // 0x10 B_IN
                        4'h5: reg_op_c <= mem_wdata[N-1:0]; // 0x14 C_IN
                        4'h6: reg_x_in <= mem_wdata[N-1:0]; // 0x18 X_IN
                        4'h7: reg_y_in <= mem_wdata[N-1:0]; // 0x1C Y_IN
                        4'h8: reg_z_in <= mem_wdata[N-1:0]; // 0x20 Z_IN
                        4'hD: begin // 0x34 PCMAC_QUIRE_CTRL
                            reg_quire_idx <= mem_wdata[3:0];
                            if (mem_wdata[4]) cmd_clr_quire <= 1'b1;
                        end
                        default: ;
                    endcase
                    mem_ready <= 1'b1;
                end else begin
                    case (reg_addr)
                        4'h0: begin
                            mem_rdata <= {27'd0, err_timeout, err_nar, err_illegal, done, busy};
                            mem_ready <= 1'b1;
                        end
                        4'h1: begin
                            mem_rdata <= {22'd0, reg_iter_cfg, reg_quire_sub, reg_mode};
                            mem_ready <= 1'b1;
                        end
                        4'h2: begin
                            mem_rdata <= {reg_perf_cycles, 10'd0, q_nar, q_zero, err_nar, err_illegal, done, busy};
                            mem_ready <= 1'b1;
                        end
                        4'h3: begin mem_rdata <= pad32(reg_op_a); mem_ready <= 1'b1; end
                        4'h4: begin mem_rdata <= pad32(reg_op_b); mem_ready <= 1'b1; end
                        4'h5: begin mem_rdata <= pad32(reg_op_c); mem_ready <= 1'b1; end
                        4'h6: begin mem_rdata <= pad32(reg_x_in); mem_ready <= 1'b1; end
                        4'h7: begin mem_rdata <= pad32(reg_y_in); mem_ready <= 1'b1; end
                        4'h8: begin mem_rdata <= pad32(reg_z_in); mem_ready <= 1'b1; end
                        4'h9: begin // 0x24 PCMAC_RESULT (auto-stalls while busy)
                            if (busy || cmd_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= pad32(reg_result); mem_ready <= 1'b1; end
                        end
                        4'hA: begin // 0x28 PCMAC_X_OUT
                            if (busy || cmd_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= pad32(reg_x_out); mem_ready <= 1'b1; end
                        end
                        4'hB: begin // 0x2C PCMAC_Y_OUT
                            if (busy || cmd_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= pad32(reg_y_out); mem_ready <= 1'b1; end
                        end
                        4'hC: begin // 0x30 PCMAC_Z_OUT
                            if (busy || cmd_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= pad32(reg_z_out); mem_ready <= 1'b1; end
                        end
                        4'hD: begin mem_rdata <= {28'd0, reg_quire_idx}; mem_ready <= 1'b1; end
                        4'hE: begin // 0x38 PCMAC_QUIRE_DATA
                            if (busy || cmd_start) mem_ready <= 1'b0;
                            else begin mem_rdata <= quire_slice; mem_ready <= 1'b1; end
                        end
                        4'hF: begin mem_rdata <= {16'd0, reg_perf_cycles}; mem_ready <= 1'b1; end
                        default: begin mem_rdata <= 32'd0; mem_ready <= 1'b1; end
                    endcase
                end
            end
        end
    end

endmodule
