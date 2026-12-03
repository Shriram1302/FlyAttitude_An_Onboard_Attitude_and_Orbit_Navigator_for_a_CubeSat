`timescale 1ns / 1ps
`include "posar_defs.vh"

// =============================================================================
// FlyAttitude Phase-2 Pure Verilog-2001 Verification Testbench
// Verifies P(32,2) FMA, 512-bit Quire, and Unified P-CMAC Coprocessor
//
// Test Suites (254 Automated Test Cases):
//   Suite 1: posar_fma P(32,2) combinational FMA         : 70 cases
//   Suite 2: posar_quire_param P(32,2) 512-bit Quire     : 40 cases
//   Suite 3: P-CMAC MMIO Arith + Quire + Fault + Reset   : 44 cases
//   Suite 4: P-CMAC Posit-Native CORDIC Rotation Mode    : 50 cases
//   Suite 5: P-CMAC Posit-Native CORDIC Vectoring Mode   : 50 cases
//
// Outputs structured CSV log to: pcmac_test_results.csv
// =============================================================================

module tb_pcmac_verif;

    reg clk;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n;

    // -------------------------------------------------------------------------
    // 1. Standalone FMA & 512-bit Quire DUTs
    // -------------------------------------------------------------------------
    reg  [31:0] fma_a, fma_b, fma_c;
    wire [31:0] fma_res;
    wire        fma_zero, fma_nar;

    posar_fma #(.N(32), .ES(2)) u_fma_dut (
        .a_in(fma_a), .b_in(fma_b), .c_in(fma_c),
        .result(fma_res), .zero(fma_zero), .nar(fma_nar)
    );

    reg          q_clr, q_sub, q_load;
    reg  [31:0]  q_a, q_b;
    wire [511:0] q_word;
    wire [31:0]  q_p_out;
    wire         q_zero, q_nar;

    posar_quire_param #(.N(32), .ES(2)) u_quire512_dut (
        .clk(clk), .rst_n(rst_n),
        .clr(q_clr), .sub(q_sub), .load(q_load),
        .a_in(q_a), .b_in(q_b),
        .q_out(q_word), .p_out(q_p_out),
        .q_zero(q_zero), .q_nar(q_nar)
    );

    // -------------------------------------------------------------------------
    // 2. Unified P-CMAC Coprocessor DUT (P(32,2), 24 CORDIC iterations)
    // -------------------------------------------------------------------------
    reg         pc_valid, pc_instr;
    wire        pc_ready;
    reg  [31:0] pc_addr, pc_wdata;
    reg  [3:0]  pc_wstrb;
    wire [31:0] pc_rdata;
    wire        pc_irq;

    posit_cordic_pcmac #(.N(32), .ES(2), .MAX_ITER(24)) u_pcmac (
        .clk(clk), .rst_n(rst_n),
        .mem_valid(pc_valid), .mem_instr(pc_instr), .mem_ready(pc_ready),
        .mem_addr(pc_addr), .mem_wdata(pc_wdata), .mem_wstrb(pc_wstrb),
        .mem_rdata(pc_rdata), .irq(pc_irq)
    );

    // -------------------------------------------------------------------------
    // 3. Procedural Protocol Assertions (Verilog-2001)
    // -------------------------------------------------------------------------
    integer assert_errors;
    initial assert_errors = 0;

    always @(posedge clk) begin
        if (!rst_n && pc_ready) begin
            $display("[ASSERT-FAIL] P-CMAC mem_ready high during reset at %0t", $time);
            assert_errors = assert_errors + 1;
        end
        if (rst_n && pc_ready && !pc_valid) begin
            $display("[ASSERT-FAIL] P-CMAC mem_ready without mem_valid at %0t", $time);
            assert_errors = assert_errors + 1;
        end
        if (!rst_n && pc_irq) begin
            $display("[ASSERT-FAIL] P-CMAC irq high during reset at %0t", $time);
            assert_errors = assert_errors + 1;
        end
    end

    // -------------------------------------------------------------------------
    // 4. Posit(32,2) -> IEEE Real Conversion Helper (for CORDIC error metrics)
    // -------------------------------------------------------------------------
    function real posit32_to_real;
        input [31:0] p;
        reg          sgn, rbit, done_r;
        reg [31:0]   mag;
        integer      bit_idx, run_len, idx_after_reg, exp_val, k_val, tot_exp;
        real         frac_val, pow2_val;
        integer      f_cnt, j;
        begin
            if (p == 32'h0000_0000) begin
                posit32_to_real = 0.0;
            end else if (p == 32'h8000_0000) begin
                posit32_to_real = 0.0;
            end else begin
                sgn = p[31];
                mag = sgn ? (-p) : p;
                rbit = mag[30];
                run_len = 0;
                done_r = 1'b0;
                for (bit_idx = 30; bit_idx >= 0; bit_idx = bit_idx - 1) begin
                    if (!done_r) begin
                        if (mag[bit_idx] == rbit) run_len = run_len + 1;
                        else done_r = 1'b1;
                    end
                end
                k_val = rbit ? (run_len - 1) : (-run_len);
                idx_after_reg = 30 - run_len - ((run_len < 31) ? 1 : 0);

                exp_val = 0;
                if (idx_after_reg >= 0) exp_val = mag[idx_after_reg] ? 2 : 0;
                if (idx_after_reg - 1 >= 0) exp_val = exp_val + (mag[idx_after_reg - 1] ? 1 : 0);

                tot_exp = k_val * 4 + exp_val;
                frac_val = 1.0;
                f_cnt = 1;
                for (j = idx_after_reg - 2; j >= 0; j = j - 1) begin
                    if (mag[j]) frac_val = frac_val + (1.0 / (2.0 ** f_cnt));
                    f_cnt = f_cnt + 1;
                end

                pow2_val = 1.0;
                if (tot_exp >= 0) begin
                    for (j = 0; j < tot_exp; j = j + 1) pow2_val = pow2_val * 2.0;
                end else begin
                    for (j = 0; j < -tot_exp; j = j + 1) pow2_val = pow2_val * 0.5;
                end
                posit32_to_real = sgn ? -(frac_val * pow2_val) : (frac_val * pow2_val);
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // 5. MMIO Helper Tasks
    // -------------------------------------------------------------------------
    task pcmac_write;
        input [31:0] addr;
        input [31:0] data;
        integer wd;
        begin
            @(posedge clk);
            pc_valid <= 1'b1;
            pc_instr <= 1'b0;
            pc_addr  <= addr;
            pc_wdata <= data;
            pc_wstrb <= 4'hF;
            wd = 0;
            @(posedge clk);
            while (!pc_ready && wd < 64) begin
                wd = wd + 1;
                @(posedge clk);
            end
            pc_valid <= 1'b0;
            pc_wstrb <= 4'h0;
        end
    endtask

    task pcmac_read;
        input  [31:0] addr;
        output [31:0] data;
        integer wd;
        begin
            @(posedge clk);
            pc_valid <= 1'b1;
            pc_instr <= 1'b0;
            pc_addr  <= addr;
            pc_wdata <= 32'd0;
            pc_wstrb <= 4'h0;
            wd = 0;
            @(posedge clk);
            while (!pc_ready && wd < 128) begin
                wd = wd + 1;
                @(posedge clk);
            end
            if (wd >= 128) begin
                $display("[TIMEOUT] P-CMAC read timeout addr=0x%08h", addr);
                assert_errors = assert_errors + 1;
            end
            data = pc_rdata;
            pc_valid <= 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // 6. Vector Memory & Counters
    // -------------------------------------------------------------------------
    localparam N_FMA   = 70;
    localparam N_Q512  = 40;
    localparam N_ARITH = 40;
    localparam N_ROT   = 50;
    localparam N_VEC   = 50;

    reg [127:0] vec_fma   [0:N_FMA-1];
    reg [319:0] vec_q512  [0:N_Q512-1];
    reg [159:0] vec_arith [0:N_ARITH-1];
    reg [159:0] vec_rot   [0:N_ROT-1];
    reg [127:0] vec_vec   [0:N_VEC-1];

    integer csv_fd;
    integer total_cases, pass_cases, fail_cases;
    integer s1_p, s1_f, s2_p, s2_f, s3_p, s3_f, s4_p, s4_f, s5_p, s5_f;

    integer idx, tap;
    reg [31:0] a32, b32, c32, exp32, act32, x32, y32, z32, exp_x32, exp_y32, exp_m32, exp_a32;
    reg [31:0] mode32, st32, perf32, qslice;
    reg        sub_b;
    real rx_exp, ry_exp, rx_act, ry_act, ex, ey, max_rot_err;
    real mag_exp, ang_exp, mag_act, ang_act, emag, eang, max_vec_ang_err, max_vec_mag_err;
    reg  ok_flag;

    initial begin
        rst_n       = 1'b0;
        total_cases = 0; pass_cases = 0; fail_cases = 0;
        s1_p = 0; s1_f = 0; s2_p = 0; s2_f = 0; s3_p = 0; s3_f = 0;
        s4_p = 0; s4_f = 0; s5_p = 0; s5_f = 0;
        max_rot_err = 0.0; max_vec_ang_err = 0.0; max_vec_mag_err = 0.0;

        fma_a = 0; fma_b = 0; fma_c = 0;
        q_clr = 0; q_sub = 0; q_load = 0; q_a = 0; q_b = 0;
        pc_valid = 0; pc_instr = 0; pc_addr = 0; pc_wdata = 0; pc_wstrb = 0;

        $readmemh("fma32_vectors.hex", vec_fma);
        $readmemh("quire512_vectors.hex", vec_q512);
        $readmemh("pcmac_arith_vectors.hex", vec_arith);
        $readmemh("pcmac_cordic_rot_vectors.hex", vec_rot);
        $readmemh("pcmac_cordic_vec_vectors.hex", vec_vec);

        csv_fd = $fopen("pcmac_test_results.csv", "w");
        $fwrite(csv_fd, "test_id,module,category,expected,actual,error_metric,status,detail\n");

        #35;
        rst_n = 1'b1;
        #20;

        $display("============================================================================");
        $display(" FLYATTITUDE PHASE-2 P(32,2) FMA, 512b QUIRE & P-CMAC VERIFICATION (254 CASES)");
        $display("============================================================================");

        // =====================================================================
        // SUITE 1: posar_fma P(32,2) (70 cases)
        // =====================================================================
        $display("\n[SUITE 1] posar_fma P(32,2) Fused Multiply-Add (70 cases)...");
        for (idx = 0; idx < N_FMA; idx = idx + 1) begin
            a32   = vec_fma[idx][127:96];
            b32   = vec_fma[idx][95:64];
            c32   = vec_fma[idx][63:32];
            exp32 = vec_fma[idx][31:0];

            fma_a = a32; fma_b = b32; fma_c = c32;
            #2;
            ok_flag = (fma_res === exp32) && (fma_zero === (exp32 == 32'h0)) && (fma_nar === (exp32 == 32'h8000_0000));
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1; s1_p = s1_p + 1;
                $fwrite(csv_fd, "FMA32_%03d,posar_fma,FMA_P32,0x%08h,0x%08h,0,PASS,a=0x%08h b=0x%08h c=0x%08h\n",
                        idx+1, exp32, fma_res, a32, b32, c32);
            end else begin
                fail_cases = fail_cases + 1; s1_f = s1_f + 1;
                $display("  [FAIL] FMA32_%03d: exp=0x%08h act=0x%08h (a=0x%08h b=0x%08h c=0x%08h)",
                         idx+1, exp32, fma_res, a32, b32, c32);
                $fwrite(csv_fd, "FMA32_%03d,posar_fma,FMA_P32,0x%08h,0x%08h,1,FAIL,a=0x%08h b=0x%08h c=0x%08h\n",
                        idx+1, exp32, fma_res, a32, b32, c32);
            end
        end

        // =====================================================================
        // SUITE 2: posar_quire_param P(32,2) 512-bit Quire (40 cases)
        // =====================================================================
        $display("[SUITE 2] posar_quire_param P(32,2) 512-bit Quire (40 cases)...");
        for (idx = 0; idx < N_Q512; idx = idx + 1) begin
            @(posedge clk); q_clr <= 1'b1; q_load <= 1'b0;
            @(posedge clk); q_clr <= 1'b0;
            @(posedge clk);

            for (tap = 0; tap < 4; tap = tap + 1) begin
                case (tap)
                    0: begin a32 = vec_q512[idx][319:288]; b32 = vec_q512[idx][287:256]; sub_b = vec_q512[idx][248]; end
                    1: begin a32 = vec_q512[idx][247:216]; b32 = vec_q512[idx][215:184]; sub_b = vec_q512[idx][176]; end
                    2: begin a32 = vec_q512[idx][175:144]; b32 = vec_q512[idx][143:112]; sub_b = vec_q512[idx][104]; end
                    3: begin a32 = vec_q512[idx][103:72];  b32 = vec_q512[idx][71:40];   sub_b = vec_q512[idx][32];  end
                endcase
                @(posedge clk);
                q_a <= a32; q_b <= b32; q_sub <= sub_b; q_load <= 1'b1;
            end
            @(posedge clk); q_load <= 1'b0;
            repeat (6) @(posedge clk); #1;

            exp32 = vec_q512[idx][31:0];
            ok_flag = (q_p_out === exp32);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1; s2_p = s2_p + 1;
                $fwrite(csv_fd, "Q512_%03d,posar_quire_param,QUIRE512,0x%08h,0x%08h,0,PASS,4-tap 512b exact quire\n",
                        idx+1, exp32, q_p_out);
            end else begin
                fail_cases = fail_cases + 1; s2_f = s2_f + 1;
                $display("  [FAIL] Q512_%03d: exp=0x%08h act=0x%08h", idx+1, exp32, q_p_out);
                $fwrite(csv_fd, "Q512_%03d,posar_quire_param,QUIRE512,0x%08h,0x%08h,1,FAIL,4-tap 512b exact quire\n",
                        idx+1, exp32, q_p_out);
            end
        end

        // =====================================================================
        // SUITE 3: P-CMAC MMIO Arith + Quire + Fault + Reset (44 cases)
        // =====================================================================
        $display("[SUITE 3] P-CMAC MMIO Arith, 512b Quire, Illegal/NaR Faults & Reset (44 cases)...");
        for (idx = 0; idx < N_ARITH; idx = idx + 1) begin
            mode32 = vec_arith[idx][159:128];
            a32    = vec_arith[idx][127:96];
            b32    = vec_arith[idx][95:64];
            c32    = vec_arith[idx][63:32];
            exp32  = vec_arith[idx][31:0];

            pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, mode32[2:0]});
            pcmac_write(32'h5000_000C, a32);
            pcmac_write(32'h5000_0010, b32);
            pcmac_write(32'h5000_0014, c32);
            pcmac_write(32'h5000_0000, 32'h0000_0001); // Start
            pcmac_read (32'h5000_0024, act32);         // Auto-wait RESULT

            ok_flag = (act32 === exp32);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1; s3_p = s3_p + 1;
                $fwrite(csv_fd, "PCMAC_ARITH_%03d,posit_cordic_pcmac,PCMAC_ARITH,0x%08h,0x%08h,0,PASS,mode=%0d\n",
                        idx+1, exp32, act32, mode32[2:0]);
            end else begin
                fail_cases = fail_cases + 1; s3_f = s3_f + 1;
                $display("  [FAIL] PCMAC_ARITH_%03d (mode=%0d): exp=0x%08h act=0x%08h", idx+1, mode32[2:0], exp32, act32);
                $fwrite(csv_fd, "PCMAC_ARITH_%03d,posit_cordic_pcmac,PCMAC_ARITH,0x%08h,0x%08h,1,FAIL,mode=%0d\n",
                        idx+1, exp32, act32, mode32[2:0]);
            end
        end

        // 3B. P-CMAC Quire mode (1.0*2.0 + 2.0*1.5 = 5.0 = 0x52000000) + slice read
        pcmac_write(32'h5000_0000, 32'h0000_0002); // clr_quire
        pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, 3'd4});
        pcmac_write(32'h5000_000C, 32'h4000_0000);
        pcmac_write(32'h5000_0010, 32'h4800_0000);
        pcmac_write(32'h5000_0000, 32'h0000_0001);
        pcmac_read (32'h5000_0024, act32);
        pcmac_write(32'h5000_000C, 32'h4800_0000);
        pcmac_write(32'h5000_0010, 32'h4400_0000);
        pcmac_write(32'h5000_0000, 32'h0000_0001);
        pcmac_read (32'h5000_0024, act32);
        pcmac_write(32'h5000_0034, 32'h0000_0007); // word 7 (bits [255:224] where 5.0 = 5 << 240 sits)
        pcmac_read (32'h5000_0038, qslice);
        total_cases = total_cases + 1;
        if (act32 === 32'h5200_0000 && qslice === 32'h0005_0000) begin
            pass_cases = pass_cases + 1; s3_p = s3_p + 1;
            $fwrite(csv_fd, "PCMAC_QUIRE_MMIO,posit_cordic_pcmac,PCMAC_QUIRE,0x52000000,0x%08h,0,PASS,quire_slice7=0x%08h\n", act32, qslice);
        end else begin
            fail_cases = fail_cases + 1; s3_f = s3_f + 1;
            $display("  [FAIL] PCMAC_QUIRE_MMIO: act=0x%08h qslice7=0x%08h", act32, qslice);
            $fwrite(csv_fd, "PCMAC_QUIRE_MMIO,posit_cordic_pcmac,PCMAC_QUIRE,0x52000000,0x%08h,1,FAIL,quire_slice7=0x%08h\n", act32, qslice);
        end

        // 3C. Illegal command check (mode=7 -> err_illegal=1 & irq=1 when irq_en=1)
        pcmac_write(32'h5000_0004, 32'h0000_0007);
        pcmac_write(32'h5000_0000, 32'h0000_0005); // start + irq_en
        pcmac_read (32'h5000_0008, st32);
        total_cases = total_cases + 1;
        if (st32[2] === 1'b1 && st32[1] === 1'b1) begin
            pass_cases = pass_cases + 1; s3_p = s3_p + 1;
            $fwrite(csv_fd, "PCMAC_ILLEGAL_CMD,posit_cordic_pcmac,PROTOCOL,err_illegal=1,st=0x%08h,0,PASS,Illegal mode rejected\n", st32);
        end else begin
            fail_cases = fail_cases + 1; s3_f = s3_f + 1;
            $display("  [FAIL] PCMAC_ILLEGAL_CMD: status=0x%08h", st32);
            $fwrite(csv_fd, "PCMAC_ILLEGAL_CMD,posit_cordic_pcmac,PROTOCOL,err_illegal=1,st=0x%08h,1,FAIL,Illegal mode not flagged\n", st32);
        end
        pcmac_write(32'h5000_0000, 32'h0000_0008); // clr_err

        // 3D. NaR input fault check in CORDIC mode
        pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, 3'd6});
        pcmac_write(32'h5000_0018, 32'h8000_0000);
        pcmac_write(32'h5000_001C, 32'h4000_0000);
        pcmac_write(32'h5000_0000, 32'h0000_0001);
        pcmac_read (32'h5000_0008, st32);
        total_cases = total_cases + 1;
        if (st32[3] === 1'b1) begin
            pass_cases = pass_cases + 1; s3_p = s3_p + 1;
            $fwrite(csv_fd, "PCMAC_NAR_FAULT,posit_cordic_pcmac,PROTOCOL,err_nar=1,st=0x%08h,0,PASS,NaR input flagged\n", st32);
        end else begin
            fail_cases = fail_cases + 1; s3_f = s3_f + 1;
            $display("  [FAIL] PCMAC_NAR_FAULT: status=0x%08h", st32);
            $fwrite(csv_fd, "PCMAC_NAR_FAULT,posit_cordic_pcmac,PROTOCOL,err_nar=1,st=0x%08h,1,FAIL,NaR not flagged\n", st32);
        end
        pcmac_write(32'h5000_0000, 32'h0000_0008);

        // 3E. Reset during active CORDIC operation
        pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, 3'd5});
        pcmac_write(32'h5000_0018, 32'h4000_0000);
        pcmac_write(32'h5000_001C, 32'h0000_0000);
        pcmac_write(32'h5000_0020, 32'h3C90_FDAA);
        pcmac_write(32'h5000_0000, 32'h0000_0001);
        repeat (4) @(posedge clk);
        rst_n <= 1'b0;
        repeat (2) @(posedge clk);
        rst_n <= 1'b1;
        repeat (2) @(posedge clk);
        pcmac_read(32'h5000_0008, st32);
        total_cases = total_cases + 1;
        if (st32[0] === 1'b0 && st32[1] === 1'b0) begin
            pass_cases = pass_cases + 1; s3_p = s3_p + 1;
            $fwrite(csv_fd, "PCMAC_RST_ACTIVE,posit_cordic_pcmac,PROTOCOL,busy=0_done=0,st=0x%08h,0,PASS,Reset clears active CORDIC\n", st32);
        end else begin
            fail_cases = fail_cases + 1; s3_f = s3_f + 1;
            $display("  [FAIL] PCMAC_RST_ACTIVE: status=0x%08h", st32);
            $fwrite(csv_fd, "PCMAC_RST_ACTIVE,posit_cordic_pcmac,PROTOCOL,busy=0_done=0,st=0x%08h,1,FAIL,Reset failed\n", st32);
        end

        // =====================================================================
        // SUITE 4: P-CMAC Posit-Native CORDIC Rotation Mode (50 cases)
        // =====================================================================
        $display("[SUITE 4] P-CMAC Posit-Native CORDIC Rotation Mode (50 cases)...");
        for (idx = 0; idx < N_ROT; idx = idx + 1) begin
            x32     = vec_rot[idx][159:128];
            y32     = vec_rot[idx][127:96];
            z32     = vec_rot[idx][95:64];
            exp_x32 = vec_rot[idx][63:32];
            exp_y32 = vec_rot[idx][31:0];

            pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, 3'd5}); // CORDIC_ROT
            pcmac_write(32'h5000_0018, x32);
            pcmac_write(32'h5000_001C, y32);
            pcmac_write(32'h5000_0020, z32);
            pcmac_write(32'h5000_0000, 32'h0000_0001);
            pcmac_read (32'h5000_0028, act32); // X_OUT
            pcmac_read (32'h5000_002C, c32);   // Y_OUT
            pcmac_read (32'h5000_003C, perf32);

            rx_exp = posit32_to_real(exp_x32);
            ry_exp = posit32_to_real(exp_y32);
            rx_act = posit32_to_real(act32);
            ry_act = posit32_to_real(c32);
            ex = (rx_act > rx_exp) ? (rx_act - rx_exp) : (rx_exp - rx_act);
            ey = (ry_act > ry_exp) ? (ry_act - ry_exp) : (ry_exp - ry_act);
            if (ex > max_rot_err) max_rot_err = ex;
            if (ey > max_rot_err) max_rot_err = ey;

            // 24-iter P(32,2) CORDIC theoretical residual <= 2^-23 * |v| (~2e-6) -> tol = 5e-5
            ok_flag = (ex <= 5.0e-5) && (ey <= 5.0e-5);
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1; s4_p = s4_p + 1;
                $fwrite(csv_fd, "PCMAC_ROT_%03d,posit_cordic_pcmac,CORDIC_ROT,0x%08h_0x%08h,0x%08h_0x%08h,ex=%.2e_ey=%.2e,PASS,cyc=%0d\n",
                        idx+1, exp_x32, exp_y32, act32, c32, ex, ey, perf32);
            end else begin
                fail_cases = fail_cases + 1; s4_f = s4_f + 1;
                $display("  [FAIL] PCMAC_ROT_%03d: exp=(%.6f,%.6f) act=(%.6f,%.6f) err=(%.2e,%.2e)",
                         idx+1, rx_exp, ry_exp, rx_act, ry_act, ex, ey);
                $fwrite(csv_fd, "PCMAC_ROT_%03d,posit_cordic_pcmac,CORDIC_ROT,0x%08h_0x%08h,0x%08h_0x%08h,ex=%.2e_ey=%.2e,FAIL,cyc=%0d\n",
                        idx+1, exp_x32, exp_y32, act32, c32, ex, ey, perf32);
            end
        end

        // =====================================================================
        // SUITE 5: P-CMAC Posit-Native CORDIC Vectoring Mode (50 cases)
        // =====================================================================
        $display("[SUITE 5] P-CMAC Posit-Native CORDIC Vectoring Mode (50 cases)...");
        for (idx = 0; idx < N_VEC; idx = idx + 1) begin
            x32     = vec_vec[idx][127:96];
            y32     = vec_vec[idx][95:64];
            exp_m32 = vec_vec[idx][63:32];
            exp_a32 = vec_vec[idx][31:0];

            pcmac_write(32'h5000_0004, {22'd0, 6'd24, 1'b0, 3'd6}); // CORDIC_VEC
            pcmac_write(32'h5000_0018, x32);
            pcmac_write(32'h5000_001C, y32);
            pcmac_write(32'h5000_0000, 32'h0000_0001);
            pcmac_read (32'h5000_0028, act32); // X_OUT = mag
            pcmac_read (32'h5000_0030, z32);   // Z_OUT = ang (rad)
            pcmac_read (32'h5000_003C, perf32);

            mag_exp = posit32_to_real(exp_m32);
            ang_exp = posit32_to_real(exp_a32);
            mag_act = posit32_to_real(act32);
            ang_act = posit32_to_real(z32);

            emag = (mag_act > mag_exp) ? (mag_act - mag_exp) : (mag_exp - mag_act);
            eang = ang_act - ang_exp;
            if (eang >  3.141592653589793) eang = eang - 6.283185307179586;
            if (eang < -3.141592653589793) eang = eang + 6.283185307179586;
            if (eang < 0.0) eang = -eang;

            if (eang > max_vec_ang_err) max_vec_ang_err = eang;
            if (emag > max_vec_mag_err) max_vec_mag_err = emag;

            // Tol: angular <= 5e-5 rad (~0.003 deg), mag <= max(1e-5, 5e-5 * mag_exp)
            ok_flag = (eang <= 5.0e-5) && (emag <= ((mag_exp * 5.0e-5 > 1.0e-5) ? (mag_exp * 5.0e-5) : 1.0e-5));
            total_cases = total_cases + 1;
            if (ok_flag) begin
                pass_cases = pass_cases + 1; s5_p = s5_p + 1;
                $fwrite(csv_fd, "PCMAC_VEC_%03d,posit_cordic_pcmac,CORDIC_VEC,0x%08h_0x%08h,0x%08h_0x%08h,ang=%.2e_mag=%.2e,PASS,cyc=%0d\n",
                        idx+1, exp_m32, exp_a32, act32, z32, eang, emag, perf32);
            end else begin
                fail_cases = fail_cases + 1; s5_f = s5_f + 1;
                $display("  [FAIL] PCMAC_VEC_%03d: exp=(mag=%.6f,ang=%.6f) act=(mag=%.6f,ang=%.6f) err=(%.2e,%.2e)",
                         idx+1, mag_exp, ang_exp, mag_act, ang_act, emag, eang);
                $fwrite(csv_fd, "PCMAC_VEC_%03d,posit_cordic_pcmac,CORDIC_VEC,0x%08h_0x%08h,0x%08h_0x%08h,ang=%.2e_mag=%.2e,FAIL,cyc=%0d\n",
                        idx+1, exp_m32, exp_a32, act32, z32, eang, emag, perf32);
            end
        end

        $fclose(csv_fd);

        $display("\n============================================================================");
        $display(" FLYATTITUDE PHASE-2 VERIFICATION SUMMARY (P(32,2) UNIFIED P-CMAC)");
        $display("----------------------------------------------------------------------------");
        $display("  Suite / Module               | Total | Pass | Fail | Status");
        $display(" ------------------------------+-------+------+------+-------");
        $display("  1. posar_fma P(32,2)         |  %3d  | %3d  | %3d  | %s", s1_p+s1_f, s1_p, s1_f, (s1_f==0)?"PASS":"FAIL");
        $display("  2. posar_quire_param (512b)  |  %3d  | %3d  | %3d  | %s", s2_p+s2_f, s2_p, s2_f, (s2_f==0)?"PASS":"FAIL");
        $display("  3. P-CMAC MMIO Arith/Faults  |  %3d  | %3d  | %3d  | %s", s3_p+s3_f, s3_p, s3_f, (s3_f==0)?"PASS":"FAIL");
        $display("  4. P-CMAC CORDIC Rotation    |  %3d  | %3d  | %3d  | %s", s4_p+s4_f, s4_p, s4_f, (s4_f==0)?"PASS":"FAIL");
        $display("  5. P-CMAC CORDIC Vectoring   |  %3d  | %3d  | %3d  | %s", s5_p+s5_f, s5_p, s5_f, (s5_f==0)?"PASS":"FAIL");
        $display(" ------------------------------+-------+------+------+-------");
        $display("  TOTAL                        |  %3d  | %3d  | %3d  |", total_cases, pass_cases, fail_cases);
        $display("  Assert Errors : %0d | Max ROT Err: %.3e | Max VEC Ang: %.3e rad, Mag: %.3e",
                 assert_errors, max_rot_err, max_vec_ang_err, max_vec_mag_err);
        $display("  Results CSV   : pcmac_test_results.csv");
        $display("============================================================================");

        $finish;
    end

endmodule
