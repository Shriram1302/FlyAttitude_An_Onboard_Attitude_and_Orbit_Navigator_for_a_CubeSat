`timescale 1ns / 1ps
`include "posar_defs.vh"

// =============================================================================
// FlyAttitude Pure Verilog-2001 Verification Testbench (Vivado xsim / GUI)
// Aligned with FlyAttitude DPR (Team Flylogic, ID M2026-095, Section VII/VIII)
//
// Runs 337 automated test cases across:
//   1. Posit(16,1) Combinational PAU (posar_pau)         : 70 cases
//   2. Posit(16,1) 5-Stage Pipelined PAU (posar_pau_top) : 71 cases (incl. reset)
//   3. Posit(32,2) Combinational PAU (posar_pau)         : 60 cases
//   4. Posit(8,0)  Quire8 / FMA Accumulator (posar_quire): 40 cases
//   5. Posit(32,2) MMIO MAC (posit_mac_mmio_accel)       : 30 cases
//   6. Fixed-Point Vectoring CORDIC (cordic)             : 60 cases
//   7. CubeSat Navigation HIL & Fault-Gating Checks      :  6 cases
//
// Outputs structured CSV log to: rtl_test_results.csv
// =============================================================================

module tb_flyattitude_verif;

    // -------------------------------------------------------------------------
    // 1. Clock & Reset Generator (100 MHz system clock, Period = 10 ns)
    // -------------------------------------------------------------------------
    reg clk;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n;
    reg cordic_rst;

    // -------------------------------------------------------------------------
    // 2. DUT Instantiations
    // -------------------------------------------------------------------------
    // 2A. Posit(16,1) Combinational PAU
    reg  [15:0] p16_a, p16_b;
    reg  [1:0]  p16_op;
    wire [15:0] p16_res;
    wire        p16_zero, p16_nar;
    posar_pau #(.N(16), .ES(1)) u_p16_comb (
        .a(p16_a), .b(p16_b), .op(p16_op),
        .result(p16_res), .zero(p16_zero), .nar(p16_nar)
    );

    // 2B. Posit(16,1) 5-Stage Pipelined PAU
    reg  [15:0] p16p_a, p16p_b;
    reg  [1:0]  p16p_op;
    wire [15:0] p16p_res;
    wire        p16p_zero, p16p_nar;
    posar_pau_top #(.N(16), .ES(1)) u_p16_pipe (
        .clk(clk), .rst_n(rst_n),
        .a_in(p16p_a), .b_in(p16p_b), .op_in(p16p_op),
        .result_out(p16p_res), .zero_out(p16p_zero), .nar_out(p16p_nar)
    );

    // 2C. Posit(32,2) Combinational PAU
    reg  [31:0] p32_a, p32_b;
    reg  [1:0]  p32_op;
    wire [31:0] p32_res;
    wire        p32_zero, p32_nar;
    posar_pau #(.N(32), .ES(2)) u_p32_comb (
        .a(p32_a), .b(p32_b), .op(p32_op),
        .result(p32_res), .zero(p32_zero), .nar(p32_nar)
    );

    // 2D. Posit(32,2) 5-Stage Pipelined PAU
    reg  [31:0] p32p_a, p32p_b;
    reg  [1:0]  p32p_op;
    wire [31:0] p32p_res;
    wire        p32p_zero, p32p_nar;
    posar_pau_top #(.N(32), .ES(2)) u_p32_pipe (
        .clk(clk), .rst_n(rst_n),
        .a_in(p32p_a), .b_in(p32p_b), .op_in(p32p_op),
        .result_out(p32p_res), .zero_out(p32p_zero), .nar_out(p32p_nar)
    );

    // 2E. Posit(8,0) Quire8 / FMA Unit
    reg         q8_clr, q8_sub, q8_load;
    reg  [7:0]  q8_a, q8_b;
    wire [31:0] q8_q_out;
    wire [7:0]  q8_p_out;
    wire        q8_zero, q8_nar;
    posar_quire u_quire8 (
        .clk(clk), .rst_n(rst_n),
        .clr(q8_clr), .sub(q8_sub), .load(q8_load),
        .a_in(q8_a), .b_in(q8_b),
        .q_out(q8_q_out), .p_out(q8_p_out),
        .q_zero(q8_zero), .q_nar(q8_nar)
    );

    // 2F. Posit MAC MMIO Accelerator (P(32,2))
    reg         mac_valid, mac_instr;
    wire        mac_ready;
    reg  [31:0] mac_addr, mac_wdata;
    reg  [3:0]  mac_wstrb;
    wire [31:0] mac_rdata;
    posit_mac_mmio_accel u_mac_mmio (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(mac_valid), .mem_instr(mac_instr), .mem_ready(mac_ready),
        .mem_addr(mac_addr), .mem_wdata(mac_wdata), .mem_wstrb(mac_wstrb),
        .mem_rdata(mac_rdata)
    );

    // 2G. CORDIC Vectoring Core (16-bit signed)
    reg                cordic_start;
    reg  signed [15:0] cordic_x, cordic_y;
    wire signed [31:0] cordic_theta;
    wire signed [15:0] cordic_mag;
    wire               cordic_done, cordic_busy;
    cordic #(
        .ITERATIONS(16),
        .INPUT_WIDTH(16),
        .INTERNAL_WIDTH(20),
        .MAG_GAIN_CORR(16'sh4D6A)
    ) u_cordic (
        .clk(clk), .reset(cordic_rst), .start(cordic_start),
        .x_in(cordic_x), .y_in(cordic_y),
        .theta(cordic_theta), .magnitude(cordic_mag),
        .done(cordic_done), .busy(cordic_busy)
    );

    // -------------------------------------------------------------------------
    // 3. Pure Verilog-2001 Protocol & Reset Assertion Monitors
    // -------------------------------------------------------------------------
    integer assert_errors;
    reg     prev_cordic_done;
    reg     prev_cordic_rst;

    initial begin
        assert_errors    = 0;
        prev_cordic_done = 1'b0;
        prev_cordic_rst  = 1'b1;
    end

    always @(posedge clk) begin
        // A1. Reset clears MAC mem_ready
        if (!rst_n && mac_ready) begin
            $display("[ASSERT-FAIL] MAC mem_ready high during reset at %0t", $time);
            assert_errors = assert_errors + 1;
        end

        // A2. MAC mem_ready never asserted without mem_valid
        if (rst_n && mac_ready && !mac_valid) begin
            $display("[ASSERT-FAIL] MAC mem_ready asserted without mem_valid at %0t", $time);
            assert_errors = assert_errors + 1;
        end

        // A3. CORDIC reset clears busy and done on next clock edge
        if (prev_cordic_rst && (cordic_busy || cordic_done)) begin
            $display("[ASSERT-FAIL] CORDIC busy/done not cleared after reset at %0t", $time);
            assert_errors = assert_errors + 1;
        end

        // A4. CORDIC done is single-cycle pulse (no duplicate completion)
        if (!cordic_rst && prev_cordic_done && cordic_done) begin
            $display("[ASSERT-FAIL] CORDIC duplicate done pulse at %0t", $time);
            assert_errors = assert_errors + 1;
        end

        // A5. CORDIC done implies busy is 0
        if (!cordic_rst && cordic_done && cordic_busy) begin
            $display("[ASSERT-FAIL] CORDIC busy still high when done asserted at %0t", $time);
            assert_errors = assert_errors + 1;
        end

        prev_cordic_done <= cordic_done;
        prev_cordic_rst  <= cordic_rst;
    end

    // -------------------------------------------------------------------------
    // 4. Vector Storage & Scoreboard Counters
    // -------------------------------------------------------------------------
    localparam N_P16   = 70;
    localparam N_P32   = 60;
    localparam N_Q8    = 40;
    localparam N_MAC32 = 30;
    localparam N_CORD  = 60;

    reg [63:0]  vec_p16   [0:N_P16-1];
    reg [127:0] vec_p32   [0:N_P32-1];
    reg [135:0] vec_q8    [0:N_Q8-1];
    reg [223:0] vec_mac32 [0:N_MAC32-1];
    reg [95:0]  vec_cord  [0:N_CORD-1];

    integer csv_fd;
    integer total_cases;
    integer pass_cases;
    integer fail_cases;

    integer fail_arith;
    integer fail_cordic;
    integer fail_proto;
    integer fail_nav;

    // Per-suite counters for DPR Table III summary
    integer p16c_pass, p16c_fail;
    integer p16p_pass, p16p_fail;
    integer p32c_pass, p32c_fail;
    integer q8_pass,   q8_fail;
    integer mac_pass,  mac_fail;
    integer crd_pass,  crd_fail;
    integer hil_pass,  hil_fail;

    // -------------------------------------------------------------------------
    // 5. MMIO Helper Tasks (Verilog-2001)
    // -------------------------------------------------------------------------
    task mac_mmio_write;
        input [31:0] addr;
        input [31:0] data;
        integer wd;
        begin
            @(posedge clk);
            mac_valid <= 1'b1;
            mac_instr <= 1'b0;
            mac_addr  <= addr;
            mac_wdata <= data;
            mac_wstrb <= 4'hF;
            wd = 0;
            @(posedge clk);
            while (!mac_ready && wd < 32) begin
                wd = wd + 1;
                @(posedge clk);
            end
            if (wd >= 32) begin
                $display("[TIMEOUT] MAC MMIO write timeout addr=0x%08h", addr);
                fail_proto = fail_proto + 1;
            end
            mac_valid <= 1'b0;
            mac_wstrb <= 4'h0;
        end
    endtask

    task mac_mmio_read;
        input  [31:0] addr;
        output [31:0] data;
        output integer wait_cyc;
        begin
            @(posedge clk);
            mac_valid <= 1'b1;
            mac_instr <= 1'b0;
            mac_addr  <= addr;
            mac_wdata <= 32'd0;
            mac_wstrb <= 4'h0;
            wait_cyc = 0;
            @(posedge clk);
            while (!mac_ready && wait_cyc < 32) begin
                wait_cyc = wait_cyc + 1;
                @(posedge clk);
            end
            data = mac_rdata;
            mac_valid <= 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // 6. Main Verification Sequence
    // -------------------------------------------------------------------------
    integer idx, cyc, wait_c, tap;
    reg [15:0] a16, b16, exp16;
    reg [1:0]  op16;
    reg [31:0] a32, b32, exp32, act32;
    reg [1:0]  op32;
    reg [7:0]  qa, qb, exp_qp;
    reg        qsub;
    reg [31:0] exp_qq;
    reg signed [15:0] cx, cy;
    reg signed [31:0] c_exp_bam;
    reg signed [15:0] c_exp_mag;

    real ang_exp_deg, ang_act_deg, ang_diff_deg, ang_tol_deg;
    real mag_diff, mag_tol, vec_norm;
    real max_cordic_ang_err, max_cordic_mag_err;
    reg  ok_flag;

    initial begin
        // Initialize all counters & signals
        rst_n       = 1'b0;
        cordic_rst  = 1'b1;
        total_cases = 0;
        pass_cases  = 0;
        fail_cases  = 0;
        fail_arith  = 0;
        fail_cordic = 0;
        fail_proto  = 0;
        fail_nav    = 0;

        p16c_pass = 0; p16c_fail = 0;
        p16p_pass = 0; p16p_fail = 0;
        p32c_pass = 0; p32c_fail = 0;
        q8_pass   = 0; q8_fail   = 0;
        mac_pass  = 0; mac_fail  = 0;
        crd_pass  = 0; crd_fail  = 0;
        hil_pass  = 0; hil_fail  = 0;

        max_cordic_ang_err = 0.0;
        max_cordic_mag_err = 0.0;

        p16_a = 16'd0; p16_b = 16'd0; p16_op = 2'd0;
        p16p_a = 16'd0; p16p_b = 16'd0; p16p_op = 2'd0;
        p32_a = 32'd0; p32_b = 32'd0; p32_op = 2'd0;
        p32p_a = 32'd0; p32p_b = 32'd0; p32p_op = 2'd0;
        q8_clr = 1'b0; q8_sub = 1'b0; q8_load = 1'b0; q8_a = 8'd0; q8_b = 8'd0;
        mac_valid = 1'b0; mac_instr = 1'b0; mac_addr = 32'd0; mac_wdata = 32'd0; mac_wstrb = 4'd0;
        cordic_start = 1'b0; cordic_x = 16'sd0; cordic_y = 16'sd0;

        // Load test vectors generated by ref/gen_vectors.py
        $readmemh("p16_1_vectors.hex", vec_p16);
        $readmemh("p32_2_vectors.hex", vec_p32);
        $readmemh("quire8_vectors.hex", vec_q8);
        $readmemh("mac_mmio_vectors.hex", vec_mac32);
        $readmemh("cordic_vectors.hex", vec_cord);

        csv_fd = $fopen("rtl_test_results.csv", "w");
        $fwrite(csv_fd, "test_id,module,category,expected,actual,error_metric,status,detail\n");

        // Release resets
        #35;
        rst_n      = 1'b1;
        cordic_rst = 1'b0;
        #20;

        $display("============================================================================");
        $display(" FLYATTITUDE VERILOG-2001 VERIFICATION SUITE (337 AUTOMATED TEST CASES)");
        $display("============================================================================");

        // =====================================================================
        // SUITE 1: Posit(16,1) Combinational PAU (70 cases)
        // =====================================================================
        $display("\n[SUITE 1] Posit(16,1) Combinational PAU (70 cases)...");
        for (idx = 0; idx < N_P16; idx = idx + 1) begin
            a16   = vec_p16[idx][63:48];
            b16   = vec_p16[idx][47:32];
            op16  = vec_p16[idx][17:16];
            exp16 = vec_p16[idx][15:0];

            p16_a  = a16;
            p16_b  = b16;
            p16_op = op16;
            #2;

            ok_flag = (p16_res === exp16) &&
                      (p16_zero === (exp16 == 16'h0000)) &&
                      (p16_nar  === (exp16 == 16'h8000));
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1;
                p16c_pass  = p16c_pass + 1;
                $fwrite(csv_fd, "P16_COMB_%03d,posar_pau_16_1,ARITH_P16,0x%04h,0x%04h,0,PASS,op=%0d a=0x%04h b=0x%04h\n",
                        idx+1, exp16, p16_res, op16, a16, b16);
            end else begin
                fail_cases = fail_cases + 1;
                p16c_fail  = p16c_fail + 1;
                fail_arith = fail_arith + 1;
                $display("  [FAIL] P16_COMB_%03d: exp=0x%04h act=0x%04h op=%0d a=0x%04h b=0x%04h",
                         idx+1, exp16, p16_res, op16, a16, b16);
                $fwrite(csv_fd, "P16_COMB_%03d,posar_pau_16_1,ARITH_P16,0x%04h,0x%04h,1,FAIL,op=%0d a=0x%04h b=0x%04h\n",
                        idx+1, exp16, p16_res, op16, a16, b16);
            end
        end

        // =====================================================================
        // SUITE 2: Posit(16,1) 5-Stage Pipelined PAU + Active Reset (71 cases)
        // =====================================================================
        $display("[SUITE 2] Posit(16,1) Pipelined posar_pau_top (70 + 1 reset cases)...");
        for (idx = 0; idx < N_P16; idx = idx + 1) begin
            a16   = vec_p16[idx][63:48];
            b16   = vec_p16[idx][47:32];
            op16  = vec_p16[idx][17:16];
            exp16 = vec_p16[idx][15:0];

            @(posedge clk);
            p16p_a  <= a16;
            p16p_b  <= b16;
            p16p_op <= op16;

            if (op16 == `POSAR_OP_DIV) begin
                repeat (30) @(posedge clk);
            end else begin
                repeat (6) @(posedge clk);
            end
            #1;

            ok_flag = (p16p_res === exp16);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1;
                p16p_pass  = p16p_pass + 1;
                $fwrite(csv_fd, "P16_PIPE_%03d,posar_pau_top_16_1,ARITH_P16_PIPE,0x%04h,0x%04h,0,PASS,op=%0d a=0x%04h b=0x%04h\n",
                        idx+1, exp16, p16p_res, op16, a16, b16);
            end else begin
                fail_cases = fail_cases + 1;
                p16p_fail  = p16p_fail + 1;
                fail_arith = fail_arith + 1;
                $display("  [FAIL] P16_PIPE_%03d: exp=0x%04h act=0x%04h op=%0d", idx+1, exp16, p16p_res, op16);
                $fwrite(csv_fd, "P16_PIPE_%03d,posar_pau_top_16_1,ARITH_P16_PIPE,0x%04h,0x%04h,1,FAIL,op=%0d a=0x%04h b=0x%04h\n",
                        idx+1, exp16, p16p_res, op16, a16, b16);
            end
        end

        // Reset during active pipeline test
        @(posedge clk);
        p16p_a <= 16'h5000; p16p_b <= 16'h5000; p16p_op <= `POSAR_OP_MUL;
        @(posedge clk);
        rst_n <= 1'b0;
        repeat (2) @(posedge clk);
        #1;
        total_cases = total_cases + 1;
        if (p16p_res === 16'h0000) begin
            pass_cases = pass_cases + 1;
            p16p_pass  = p16p_pass + 1;
            $fwrite(csv_fd, "P16_PIPE_RST_ACTIVE,posar_pau_top_16_1,PROTOCOL,0x0000,0x%04h,0,PASS,Reset during active pipeline clears output\n", p16p_res);
        end else begin
            fail_cases = fail_cases + 1;
            p16p_fail  = p16p_fail + 1;
            fail_proto = fail_proto + 1;
            $display("  [FAIL] P16_PIPE_RST_ACTIVE: exp=0x0000 act=0x%04h", p16p_res);
            $fwrite(csv_fd, "P16_PIPE_RST_ACTIVE,posar_pau_top_16_1,PROTOCOL,0x0000,0x%04h,1,FAIL,Reset during active pipeline failed\n", p16p_res);
        end
        rst_n <= 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // SUITE 3: Posit(32,2) Combinational PAU (60 cases)
        // =====================================================================
        $display("[SUITE 3] Posit(32,2) Combinational PAU (60 cases)...");
        for (idx = 0; idx < N_P32; idx = idx + 1) begin
            a32   = vec_p32[idx][127:96];
            b32   = vec_p32[idx][95:64];
            op32  = vec_p32[idx][33:32];
            exp32 = vec_p32[idx][31:0];

            p32_a  = a32;
            p32_b  = b32;
            p32_op = op32;
            #2;

            ok_flag = (p32_res === exp32) &&
                      (p32_zero === (exp32 == 32'h0000_0000)) &&
                      (p32_nar  === (exp32 == 32'h8000_0000));
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1;
                p32c_pass  = p32c_pass + 1;
                $fwrite(csv_fd, "P32_COMB_%03d,posar_pau_32_2,ARITH_P32,0x%08h,0x%08h,0,PASS,op=%0d a=0x%08h b=0x%08h\n",
                        idx+1, exp32, p32_res, op32, a32, b32);
            end else begin
                fail_cases = fail_cases + 1;
                p32c_fail  = p32c_fail + 1;
                fail_arith = fail_arith + 1;
                $display("  [FAIL] P32_COMB_%03d: exp=0x%08h act=0x%08h op=%0d", idx+1, exp32, p32_res, op32);
                $fwrite(csv_fd, "P32_COMB_%03d,posar_pau_32_2,ARITH_P32,0x%08h,0x%08h,1,FAIL,op=%0d a=0x%08h b=0x%08h\n",
                        idx+1, exp32, p32_res, op32, a32, b32);
            end
        end

        // =====================================================================
        // SUITE 4: Posit(8,0) Quire8 / FMA 4-Tap Dot Products (40 cases)
        // =====================================================================
        $display("[SUITE 4] Posit(8,0) Quire8 / FMA (40 cases)...");
        for (idx = 0; idx < N_Q8; idx = idx + 1) begin
            @(posedge clk);
            q8_clr <= 1'b1; q8_load <= 1'b0;
            @(posedge clk);
            q8_clr <= 1'b0;
            @(posedge clk);

            for (tap = 0; tap < 4; tap = tap + 1) begin
                case (tap)
                    0: begin qa = vec_q8[idx][135:128]; qb = vec_q8[idx][127:120]; qsub = vec_q8[idx][112]; end
                    1: begin qa = vec_q8[idx][111:104]; qb = vec_q8[idx][103:96];  qsub = vec_q8[idx][88];  end
                    2: begin qa = vec_q8[idx][87:80];   qb = vec_q8[idx][79:72];   qsub = vec_q8[idx][64];  end
                    3: begin qa = vec_q8[idx][63:56];   qb = vec_q8[idx][55:48];   qsub = vec_q8[idx][40];  end
                endcase
                @(posedge clk);
                q8_a    <= qa;
                q8_b    <= qb;
                q8_sub  <= qsub;
                q8_load <= 1'b1;
            end
            @(posedge clk);
            q8_load <= 1'b0;
            repeat (4) @(posedge clk);
            #1;

            exp_qq = vec_q8[idx][39:8];
            exp_qp = vec_q8[idx][7:0];
            ok_flag = (q8_q_out === exp_qq) && (q8_p_out === exp_qp);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1;
                q8_pass    = q8_pass + 1;
                $fwrite(csv_fd, "Q8_FMA_%03d,posar_quire,QUIRE8_FMA,Q=0x%08h_P=0x%02h,Q=0x%08h_P=0x%02h,0,PASS,4-tap exact dot product\n",
                        idx+1, exp_qq, exp_qp, q8_q_out, q8_p_out);
            end else begin
                fail_cases = fail_cases + 1;
                q8_fail    = q8_fail + 1;
                fail_arith = fail_arith + 1;
                $display("  [FAIL] Q8_FMA_%03d: exp Q=0x%08h P=0x%02h | act Q=0x%08h P=0x%02h",
                         idx+1, exp_qq, exp_qp, q8_q_out, q8_p_out);
                $fwrite(csv_fd, "Q8_FMA_%03d,posar_quire,QUIRE8_FMA,Q=0x%08h_P=0x%02h,Q=0x%08h_P=0x%02h,1,FAIL,4-tap exact dot product\n",
                        idx+1, exp_qq, exp_qp, q8_q_out, q8_p_out);
            end
        end

        // =====================================================================
        // SUITE 5: Posit MAC MMIO Accelerator (30 cases)
        // =====================================================================
        $display("[SUITE 5] Posit MAC MMIO Accelerator (30 cases)...");
        for (idx = 0; idx < N_MAC32; idx = idx + 1) begin
            mac_mmio_write(32'h5000_0008, 32'h0000_0002); // Clear accumulator

            for (tap = 0; tap < 3; tap = tap + 1) begin
                case (tap)
                    0: begin a32 = vec_mac32[idx][223:192]; b32 = vec_mac32[idx][191:160]; end
                    1: begin a32 = vec_mac32[idx][159:128]; b32 = vec_mac32[idx][127:96];  end
                    2: begin a32 = vec_mac32[idx][95:64];   b32 = vec_mac32[idx][63:32];   end
                endcase
                mac_mmio_write(32'h5000_0000, a32);
                mac_mmio_write(32'h5000_0004, b32);
                mac_mmio_write(32'h5000_0008, 32'h0000_0001);
                mac_mmio_read(32'h5000_000C, act32, wait_c);
            end

            exp32 = vec_mac32[idx][31:0];
            ok_flag = (act32 === exp32);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1;
                mac_pass   = mac_pass + 1;
                $fwrite(csv_fd, "MAC32_MMIO_%03d,posit_mac_mmio_accel,ARITH_MAC32,0x%08h,0x%08h,0,PASS,3-tap MMIO MAC last_wait=%0d cyc\n",
                        idx+1, exp32, act32, wait_c);
            end else begin
                fail_cases = fail_cases + 1;
                mac_fail   = mac_fail + 1;
                fail_arith = fail_arith + 1;
                $display("  [FAIL] MAC32_MMIO_%03d (posit_mac_mmio_accel): exp=0x%08h act=0x%08h err=1 | 3-tap MMIO MAC last_wait=%0d cyc",
                         idx+1, exp32, act32, wait_c);
                $fwrite(csv_fd, "MAC32_MMIO_%03d,posit_mac_mmio_accel,ARITH_MAC32,0x%08h,0x%08h,1,FAIL,3-tap MMIO MAC last_wait=%0d cyc\n",
                        idx+1, exp32, act32, wait_c);
            end
        end

        // =====================================================================
        // SUITE 6: CORDIC Vectoring Core (60 cases)
        // =====================================================================
        $display("[SUITE 6] CORDIC Vectoring Core (60 cases)...");
        for (idx = 0; idx < N_CORD; idx = idx + 1) begin
            cx        = vec_cord[idx][95:80];
            cy        = vec_cord[idx][79:64];
            c_exp_bam = vec_cord[idx][63:32];
            c_exp_mag = vec_cord[idx][31:16];

            @(posedge clk);
            cordic_x     <= cx;
            cordic_y     <= cy;
            cordic_start <= 1'b1;
            @(posedge clk);
            cordic_start <= 1'b0;

            cyc = 0;
            while (!cordic_done && cyc < 40) begin
                cyc = cyc + 1;
                @(posedge clk);
            end

            total_cases = total_cases + 1;
            if (cyc >= 40) begin
                fail_cases  = fail_cases + 1;
                crd_fail    = crd_fail + 1;
                fail_cordic = fail_cordic + 1;
                $display("  [FAIL] CORDIC_%03d: TIMEOUT x=%0d y=%0d", idx+1, cx, cy);
                $fwrite(csv_fd, "CORDIC_%03d,cordic,CORDIC,done,TIMEOUT,999,FAIL,x=%0d y=%0d timeout\n", idx+1, cx, cy);
            end else begin
                ang_exp_deg  = ($itor(c_exp_bam) / 2147483648.0) * 180.0;
                ang_act_deg  = ($itor(cordic_theta) / 2147483648.0) * 180.0;
                ang_diff_deg = ang_act_deg - ang_exp_deg;
                if (ang_diff_deg > 180.0)  ang_diff_deg = ang_diff_deg - 360.0;
                if (ang_diff_deg < -180.0) ang_diff_deg = ang_diff_deg + 360.0;
                if (ang_diff_deg < 0.0)    ang_diff_deg = -ang_diff_deg;

                vec_norm = $sqrt($itor(cx)*$itor(cx) + $itor(cy)*$itor(cy));
                if (cx == 0 && cy == 0)     ang_tol_deg = 0.001;
                else if (vec_norm < 20.0)   ang_tol_deg = 2.0;
                else                        ang_tol_deg = 0.15;

                mag_diff = $itor(cordic_mag) - $itor(c_exp_mag);
                if (mag_diff < 0.0) mag_diff = -mag_diff;
                mag_tol = (0.01 * $itor(c_exp_mag) > 2.0) ? (0.01 * $itor(c_exp_mag)) : 2.0;

                if (ang_diff_deg > max_cordic_ang_err) max_cordic_ang_err = ang_diff_deg;
                if (mag_diff > max_cordic_mag_err)     max_cordic_mag_err = mag_diff;

                ok_flag = (ang_diff_deg <= ang_tol_deg) && (mag_diff <= mag_tol);
                if (ok_flag) begin
                    pass_cases = pass_cases + 1;
                    crd_pass   = crd_pass + 1;
                    $fwrite(csv_fd, "CORDIC_%03d,cordic,CORDIC,deg=%.3f_mag=%0d,deg=%.3f_mag=%0d,ang=%.4fdeg_mag=%.1f,PASS,x=%0d y=%0d cyc=%0d\n",
                            idx+1, ang_exp_deg, c_exp_mag, ang_act_deg, cordic_mag, ang_diff_deg, mag_diff, cx, cy, cyc);
                end else begin
                    fail_cases  = fail_cases + 1;
                    crd_fail    = crd_fail + 1;
                    fail_cordic = fail_cordic + 1;
                    $display("  [FAIL] CORDIC_%03d (cordic): exp=deg=%.3f_mag=%0d act=deg=%.3f_mag=%0d err=ang=%.4fdeg_mag=%.1f | x=%0d y=%0d cyc=%0d",
                             idx+1, ang_exp_deg, c_exp_mag, ang_act_deg, cordic_mag, ang_diff_deg, mag_diff, cx, cy, cyc);
                    $fwrite(csv_fd, "CORDIC_%03d,cordic,CORDIC,deg=%.3f_mag=%0d,deg=%.3f_mag=%0d,ang=%.4fdeg_mag=%.1f,FAIL,x=%0d y=%0d cyc=%0d\n",
                            idx+1, ang_exp_deg, c_exp_mag, ang_act_deg, cordic_mag, ang_diff_deg, mag_diff, cx, cy, cyc);
                end
            end
        end

        // =====================================================================
        // SUITE 7: CubeSat Navigation HIL & Fault-Gating Checks (6 cases)
        // =====================================================================
        $display("[SUITE 7] CubeSat Navigation HIL & Fault-Gating Checks (6 cases)...");

        // HIL-1: Quaternion component square 0.5 * 0.5 = 0.25 in P(32,2)
        p32_a = 32'h3800_0000; p32_b = 32'h3800_0000; p32_op = `POSAR_OP_MUL; #2;
        total_cases = total_cases + 1;
        if (p32_res === 32'h3000_0000) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_001,posar_pau_32_2,NAV_HIL,0x30000000,0x%08h,0,%s,Quat term 0.5*0.5=0.25\n",
                p32_res, (p32_res === 32'h3000_0000) ? "PASS" : "FAIL");

        // HIL-2: Partial sum 0.25 + 0.25 = 0.5
        p32_a = 32'h3000_0000; p32_b = 32'h3000_0000; p32_op = `POSAR_OP_ADD; #2;
        total_cases = total_cases + 1;
        if (p32_res === 32'h3800_0000) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_002,posar_pau_32_2,NAV_HIL,0x38000000,0x%08h,0,%s,Quat partial sum 0.25+0.25=0.5\n",
                p32_res, (p32_res === 32'h3800_0000) ? "PASS" : "FAIL");

        // HIL-3: Quaternion norm^2 = 0.5 + 0.5 = 1.0
        p32_a = 32'h3800_0000; p32_b = 32'h3800_0000; p32_op = `POSAR_OP_ADD; #2;
        total_cases = total_cases + 1;
        if (p32_res === 32'h4000_0000) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_003,posar_pau_32_2,NAV_HIL,0x40000000,0x%08h,0,%s,Quat norm sq 0.5+0.5=1.0\n",
                p32_res, (p32_res === 32'h4000_0000) ? "PASS" : "FAIL");

        // HIL-4: NaR fault gating on div-by-zero
        p32_a = 32'h4000_0000; p32_b = 32'h0000_0000; p32_op = `POSAR_OP_DIV; #2;
        total_cases = total_cases + 1;
        if (p32_nar === 1'b1) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_004,posar_pau_32_2,NAV_HIL,nar=1,nar=%0b,0,%s,Div-by-zero triggers NaR fault gate\n",
                p32_nar, (p32_nar === 1'b1) ? "PASS" : "FAIL");

        // HIL-5: CubeSat magnetometer 45 deg heading via CORDIC
        @(posedge clk);
        cordic_x <= 16'sd12000; cordic_y <= 16'sd12000; cordic_start <= 1'b1;
        @(posedge clk);
        cordic_start <= 1'b0;
        cyc = 0;
        while (!cordic_done && cyc < 40) begin
            cyc = cyc + 1;
            @(posedge clk);
        end
        ang_act_deg  = ($itor(cordic_theta) / 2147483648.0) * 180.0;
        ang_diff_deg = (ang_act_deg > 45.0) ? (ang_act_deg - 45.0) : (45.0 - ang_act_deg);
        total_cases = total_cases + 1;
        if (ang_diff_deg <= 0.1) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_005,cordic,NAV_HIL,45.000deg,%.3fdeg,%.4f,%s,CubeSat Mag 45deg yaw\n",
                ang_act_deg, ang_diff_deg, (ang_diff_deg <= 0.1) ? "PASS" : "FAIL");

        // HIL-6: Pipelined P(32,2) 2.0 * 4.0 = 8.0 (0x5800_0000)
        @(posedge clk);
        p32p_a <= 32'h4800_0000; p32p_b <= 32'h5000_0000; p32p_op <= `POSAR_OP_MUL;
        repeat (6) @(posedge clk);
        #1;
        total_cases = total_cases + 1;
        if (p32p_res === 32'h5800_0000) begin pass_cases = pass_cases + 1; hil_pass = hil_pass + 1; end
        else begin fail_cases = fail_cases + 1; hil_fail = hil_fail + 1; fail_nav = fail_nav + 1; end
        $fwrite(csv_fd, "NAV_HIL_006,posar_pau_top_32_2,NAV_HIL,0x58000000,0x%08h,0,%s,P(32,2) pipelined 2*4=8\n",
                p32p_res, (p32p_res === 32'h5800_0000) ? "PASS" : "FAIL");

        $fclose(csv_fd);

        // =====================================================================
        // DPR Table III Style Verification Summary
        // =====================================================================
        $display("\n============================================================================");
        $display(" FLYATTITUDE VERILOG-2001 RTL VERIFICATION SUMMARY (DPR TABLE III MATRIX)");
        $display("----------------------------------------------------------------------------");
        $display("  Configuration / Module      | Total | Pass | Fail | Status");
        $display(" -----------------------------+-------+------+------+---------");
        $display("  P(16,1) posar_pau           |  %3d  | %3d  | %3d  | %s", p16c_pass+p16c_fail, p16c_pass, p16c_fail, (p16c_fail==0)?"PASS":"FAIL");
        $display("  P(16,1) posar_pau_top (Pipe)|  %3d  | %3d  | %3d  | %s", p16p_pass+p16p_fail, p16p_pass, p16p_fail, (p16p_fail==0)?"PASS":"FAIL");
        $display("  P(32,2) posar_pau           |  %3d  | %3d  | %3d  | %s", p32c_pass+p32c_fail, p32c_pass, p32c_fail, (p32c_fail==0)?"PASS":"FAIL");
        $display("  P(8,0)  posar_quire (FMA)   |  %3d  | %3d  | %3d  | %s", q8_pass+q8_fail,     q8_pass,   q8_fail,   (q8_fail==0)?"PASS":"FAIL");
        $display("  P(32,2) posit_mac_mmio      |  %3d  | %3d  | %3d  | %s", mac_pass+mac_fail,   mac_pass,  mac_fail,  (mac_fail==0)?"PASS":"FAIL");
        $display("  CORDIC  Vectoring (16-bit)  |  %3d  | %3d  | %3d  | %s", crd_pass+crd_fail,   crd_pass,  crd_fail,  (crd_fail==0)?"PASS":"FAIL");
        $display("  CubeSat Navigation HIL      |  %3d  | %3d  | %3d  | %s", hil_pass+hil_fail,   hil_pass,  hil_fail,  (hil_fail==0)?"PASS":"FAIL");
        $display(" -----------------------------+-------+------+------+---------");
        $display("  TOTAL                       |  %3d  | %3d  | %3d  |", total_cases, pass_cases, fail_cases);
        $display("  Assert Errors : %0d | Max CORDIC Err: ang=%.4f deg, mag=%.1f", assert_errors, max_cordic_ang_err, max_cordic_mag_err);
        $display("  Failure Breakdown: Arith=%0d | CORDIC=%0d | Proto=%0d | NavHIL=%0d",
                 fail_arith, fail_cordic, fail_proto, fail_nav);
        $display("  Results CSV      : rtl_test_results.csv");
        $display("============================================================================");

        $finish;
    end

endmodule
