`timescale 1ns/1ps

module posar_lzc #(
    parameter WIDTH = 8,
    parameter CW    = $clog2(WIDTH + 1)
)(
    input  wire [WIDTH-1:0] data_in,
    output reg  [CW-1:0]    count,
    output reg              valid
);

    integer i;

    always @(*) begin
        count = WIDTH;
        valid = 1'b0;
        for (i = 0; i < WIDTH; i = i + 1) begin
            if (data_in[i]) begin
                count = WIDTH - 1 - i;
                valid = 1'b1;
            end
        end
    end

endmodule
