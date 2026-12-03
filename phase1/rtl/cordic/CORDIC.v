`timescale 1ns / 1ps

module cordic #(
    parameter ITERATIONS     = 16,        
    parameter INPUT_WIDTH    = 16,        
    parameter INTERNAL_WIDTH = 20,       
    parameter signed [15:0] MAG_GAIN_CORR = 16'sh4D6A 
)(
    input  wire clk,
    input  wire reset,
    input  wire start,
    input  wire signed [INPUT_WIDTH-1:0] x_in,
    input  wire signed [INPUT_WIDTH-1:0] y_in,
    output reg  signed [31:0] theta,
    output reg  signed [INPUT_WIDTH-1:0] magnitude, 
    output reg  done,
    output reg  busy
);

    localparam CTR_WIDTH = $clog2(ITERATIONS + 1);
    localparam FRAC_BITS = 12;
    localparam WORK_W    = INTERNAL_WIDTH + FRAC_BITS;
    localparam EXT_BITS  = INTERNAL_WIDTH - INPUT_WIDTH;

    localparam signed [INPUT_WIDTH-1:0] POS_MAX_SAT = {1'b0, {(INPUT_WIDTH-1){1'b1}}}; 
    localparam signed [INPUT_WIDTH-1:0] NEG_MIN_SAT = {1'b1, {(INPUT_WIDTH-1){1'b0}}}; 

    reg signed [WORK_W-1:0] x_reg, y_reg;
    reg signed [31:0] z_reg;
    reg [CTR_WIDTH-1:0] i;
    
    reg start_dly;
    wire start_pulse = start && !start_dly;

    localparam IDLE    = 2'b00;
    localparam LOAD    = 2'b01;
    localparam ITERATE = 2'b10;
    localparam DONE_ST = 2'b11;
    reg [1:0] state;

    function signed [31:0] get_atan_table(input [4:0] index);
        case(index)
            5'd0  : get_atan_table = 32'h20000000;
            5'd1  : get_atan_table = 32'h12E4051D;
            5'd2  : get_atan_table = 32'h09FB385B;
            5'd3  : get_atan_table = 32'h051111D4;
            5'd4  : get_atan_table = 32'h028B0D43;
            5'd5  : get_atan_table = 32'h0145D7E1;
            5'd6  : get_atan_table = 32'h00A2F983;
            5'd7  : get_atan_table = 32'h00517CC1;
            5'd8  : get_atan_table = 32'h0028BE60;
            5'd9  : get_atan_table = 32'h00145F30;
            5'd10 : get_atan_table = 32'h000A2F98;
            5'd11 : get_atan_table = 32'h000517CC;
            5'd12 : get_atan_table = 32'h00028BE6;
            5'd13 : get_atan_table = 32'h000145F3;
            5'd14 : get_atan_table = 32'h0000A2F9;
            5'd15 : get_atan_table = 32'h0000517C;
            default: get_atan_table = 32'h00000000;
        endcase
    endfunction

    reg signed [WORK_W-1:0] x_next, y_next;
    reg signed [31:0] z_next;

    always @(*) begin
        x_next = x_reg;
        y_next = y_reg;
        z_next = z_reg;
        
        if (state == ITERATE) begin
            if (y_reg >= 0) begin
                x_next = x_reg + (y_reg >>> i);
                y_next = y_reg - (x_reg >>> i);
                z_next = z_reg + get_atan_table(i);
            end else begin
                x_next = x_reg - (y_reg >>> i);
                y_next = y_reg + (x_reg >>> i);
                z_next = z_reg - get_atan_table(i);
            end
        end
    end

    reg signed [WORK_W+16-1:0] mag_mult;
    reg signed [WORK_W+16-1:0] mag_scaled;
    reg signed [INPUT_WIDTH-1:0] mag_final;
    
    wire signed [WORK_W+16-1:0] upper_bound = $signed(POS_MAX_SAT);
    wire signed [WORK_W+16-1:0] lower_bound = $signed(NEG_MIN_SAT);

    always @(*) begin
        mag_mult   = x_reg * MAG_GAIN_CORR;
        mag_scaled = mag_mult >>> (15 + FRAC_BITS);

        if (mag_scaled > upper_bound)
            mag_final = POS_MAX_SAT;
        else if (mag_scaled < lower_bound)
            mag_final = NEG_MIN_SAT;
        else
            mag_final = mag_scaled[INPUT_WIDTH-1:0];
    end

    wire signed [WORK_W-1:0] x_in_scaled = { {EXT_BITS{x_in[INPUT_WIDTH-1]}}, x_in, {FRAC_BITS{1'b0}} };
    wire signed [WORK_W-1:0] y_in_scaled = { {EXT_BITS{y_in[INPUT_WIDTH-1]}}, y_in, {FRAC_BITS{1'b0}} };

    always @(posedge clk) begin
        if (reset) begin
            start_dly <= 1'b0;
            x_reg     <= {WORK_W{1'b0}};
            y_reg     <= {WORK_W{1'b0}};
            z_reg     <= 32'sh00000000;
            i         <= {CTR_WIDTH{1'b0}};
            done      <= 1'b0;
            busy      <= 1'b0;
            theta     <= 32'sh00000000;
            magnitude <= {INPUT_WIDTH{1'b0}};
            state     <= IDLE;
        end else begin
            start_dly <= start;

            case (state)
                IDLE: begin
                    done <= 1'b0;
                    if (start_pulse) begin
                        state <= LOAD;
                        busy  <= 1'b1;
                    end else begin
                        busy  <= 1'b0;
                    end
                end

                LOAD: begin
                    i <= {CTR_WIDTH{1'b0}};
                    state <= ITERATE;
                    
                    if (x_in > 0) begin
                        x_reg <= x_in_scaled;
                        y_reg <= y_in_scaled;
                        z_reg <= 32'sh00000000;
                    end else if (x_in == 0) begin
                        if (y_in > 0) begin
                            x_reg <= y_in_scaled;
                            y_reg <= {WORK_W{1'b0}};
                            z_reg <= 32'h40000000; // +90°
                        end else if (y_in < 0) begin
                            x_reg <= -y_in_scaled;
                            y_reg <= {WORK_W{1'b0}};
                            z_reg <= -32'h40000000; // -90°
                        end else begin
                            x_reg <= {WORK_W{1'b0}};
                            y_reg <= {WORK_W{1'b0}};
                            z_reg <= 32'sh00000000;
                            state <= DONE_ST;
                        end
                    end else begin
                        x_reg <= -x_in_scaled;
                        y_reg <= -y_in_scaled;
                        
                        // ±180° circular format correction for x_in < 0
                        z_reg <= 32'sh80000000;
                    end
                end

                ITERATE: begin
                    x_reg <= x_next;
                    y_reg <= y_next;
                    z_reg <= z_next;
                    i     <= i + 1'b1;
                    
                    if (i == (ITERATIONS - 1)) state <= DONE_ST;
                end

                DONE_ST: begin
                    theta     <= z_reg;
                    magnitude <= mag_final;
                    done      <= 1'b1;
                    busy      <= 1'b0;
                    state     <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end
endmodule