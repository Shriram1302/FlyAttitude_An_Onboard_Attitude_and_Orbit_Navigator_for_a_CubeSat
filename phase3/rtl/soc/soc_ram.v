`timescale 1ns / 1ps

// ============================================================================
// Single-Cycle Byte-Addressable On-Chip SRAM (16 KB)
// Initialized cleanly from INIT_FILE ("firmware.hex") via $readmemh
// ============================================================================

module soc_ram #(
    parameter WORDS     = 4096,
    parameter INIT_FILE = "firmware.hex"
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        mem_valid,
    input  wire        mem_instr,
    output reg         mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [ 3:0] mem_wstrb,
    output reg  [31:0] mem_rdata
);

    reg [31:0] mem [0:WORDS-1];
    wire [$clog2(WORDS)-1:0] word_addr = mem_addr[$clog2(WORDS)+1:2];

    integer i;
    initial begin
        for (i = 0; i < WORDS; i = i + 1) begin
            mem[i] = 32'h00000000;
        end
        $readmemh(INIT_FILE, mem);
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            mem_rdata <= 32'd0;
        end else begin
            mem_ready <= 1'b0;
            if (mem_valid && !mem_ready) begin
                if (mem_wstrb[0]) mem[word_addr][ 7: 0] <= mem_wdata[ 7: 0];
                if (mem_wstrb[1]) mem[word_addr][15: 8] <= mem_wdata[15: 8];
                if (mem_wstrb[2]) mem[word_addr][23:16] <= mem_wdata[23:16];
                if (mem_wstrb[3]) mem[word_addr][31:24] <= mem_wdata[31:24];
                mem_rdata <= mem[word_addr];
                mem_ready <= 1'b1;
            end
        end
    end

endmodule
