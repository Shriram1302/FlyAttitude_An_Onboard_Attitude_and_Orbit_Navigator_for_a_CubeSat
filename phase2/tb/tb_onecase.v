`timescale 1ns / 1ps

// =============================================================================
// FlyAttitude Phase-2 Single-Testcase Testbench (tb_onecase)
// Runs ONE Posit(32,2) FMA testcase on posit_cordic_pcmac (2.0 * 3.0 + 1.5 = 7.5),
// displays the result in Vivado Tcl Console, then calls $stop so you can run
// `run 100ns` in Tcl Console while holding all inputs constant.
// =============================================================================

module tb_onecase;

    reg         clk;
    reg         rst_n;
    reg         mem_valid;
    reg         mem_instr;
    wire        mem_ready;
    reg  [31:0] mem_addr;
    reg  [31:0] mem_wdata;
    reg  [ 3:0] mem_wstrb;
    wire [31:0] mem_rdata;
    wire        irq;

    reg  [31:0] act_result;
    reg  [31:0] act_status;

    posit_cordic_pcmac #(
        .N        (32),
        .ES       (2),
        .MAX_ITER (24)
    ) dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .mem_valid (mem_valid),
        .mem_instr (mem_instr),
        .mem_ready (mem_ready),
        .mem_addr  (mem_addr),
        .mem_wdata (mem_wdata),
        .mem_wstrb (mem_wstrb),
        .mem_rdata (mem_rdata),
        .irq       (irq)
    );

    // 25 MHz system clock (40 ns period)
    initial clk = 1'b0;
    always #20 clk = ~clk;

    task mmio_write;
        input [31:0] addr;
        input [31:0] data;
        begin
            @(posedge clk);
            mem_valid <= 1'b1;
            mem_instr <= 1'b0;
            mem_addr  <= addr;
            mem_wdata <= data;
            mem_wstrb <= 4'b1111;
            @(posedge clk);
            while (!mem_ready) @(posedge clk);
            mem_valid <= 1'b0;
            mem_wstrb <= 4'b0000;
        end
    endtask

    task mmio_read;
        input  [31:0] addr;
        output [31:0] data;
        begin
            @(posedge clk);
            mem_valid <= 1'b1;
            mem_instr <= 1'b0;
            mem_addr  <= addr;
            mem_wstrb <= 4'b0000;
            @(posedge clk);
            while (!mem_ready) @(posedge clk);
            data      = mem_rdata;
            mem_valid <= 1'b0;
        end
    endtask

    initial begin
        $timeformat(-9, 1, " ns", 8);
        rst_n      = 1'b0;
        mem_valid  = 1'b0;
        mem_instr  = 1'b0;
        mem_addr   = 32'd0;
        mem_wdata  = 32'd0;
        mem_wstrb  = 4'b0000;
        act_result = 32'd0;
        act_status = 32'd0;

        repeat (3) @(posedge clk);
        rst_n <= 1'b1;
        repeat (2) @(posedge clk);

        // Single Testcase: P(32,2) FMA -> 2.0 * 3.0 + 1.5 = 7.5
        // A = 0x48000000 (2.0), B = 0x4C000000 (3.0), C = 0x44000000 (1.5)
        // Expected Result = 0x57000000 (7.5)
        mmio_write(32'h5000_0004, 32'h0000_0000); // CONFIG: MODE_FMA (0)
        mmio_write(32'h5000_000C, 32'h4800_0000); // A_IN = 2.0
        mmio_write(32'h5000_0010, 32'h4C00_0000); // B_IN = 3.0
        mmio_write(32'h5000_0014, 32'h4400_0000); // C_IN = 1.5
        mmio_write(32'h5000_0000, 32'h0000_0001); // CTRL: start = 1

        mmio_read (32'h5000_0024, act_result);    // RESULT (auto-stalls until done)
        mmio_read (32'h5000_0008, act_status);    // STATUS
        @(posedge clk); // Let nonblocking mem_valid<=0 settle cleanly before $stop

        $display("============================================================================");
        $display(" TB_ONECASE : P(32,2) FMA Single Testcase (2.0 * 3.0 + 1.5)");
        $display("   Inputs   : A=0x48000000 (2.0), B=0x4C000000 (3.0), C=0x44000000 (1.5)");
        $display("   Expected : 0x57000000 (7.5)");
        $display("   Actual   : 0x%08h | Status=0x%08h (cycles=%0d) | Time=%0t",
                 act_result, act_status, act_status[31:16], $time);
        if (act_result === 32'h5700_0000)
            $display("   Result   : PASS");
        else
            $display("   Result   : FAIL");
        $display("============================================================================");
        $display("[INFO] Simulation paused at %0t with inputs held constant.", $time);
        $display("[INFO] Next in Vivado Tcl Console: type `run 100ns` to continue 100ns.");

        $stop;
    end

endmodule
