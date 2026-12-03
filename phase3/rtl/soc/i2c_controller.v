`timescale 1ns / 1ps

module i2c_controller (
    input  wire        clk,
    input  wire        rst_n,

    // I2C pins
    inout  wire        i2c_sda,
    inout  wire        i2c_scl,

    // MMIO Slave Interface
    input  wire        mem_valid,
    input  wire        mem_instr,
    output reg         mem_ready,
    input  wire [31:0] mem_addr,
    input  wire [31:0] mem_wdata,
    input  wire [ 3:0] mem_wstrb,
    output reg  [31:0] mem_rdata
);

    // I2C Open-Drain signals
    reg scl_out, scl_oe;
    reg sda_out, sda_oe;
    
    wire scl_in = i2c_scl;
    wire sda_in = i2c_sda;
    
    assign i2c_scl = (scl_oe && !scl_out) ? 1'b0 : 1'bz;
    assign i2c_sda = (sda_oe && !sda_out) ? 1'b0 : 1'bz;

    // I2C State Machine declarations (moved before first use for Vivado xvlog LRM compliance)
    localparam S_IDLE  = 4'd0;
    localparam S_START = 4'd1;
    localparam S_TX    = 4'd2;
    localparam S_RX    = 4'd3;
    localparam S_ACK_W = 4'd4;
    localparam S_ACK_R = 4'd5;
    localparam S_STOP  = 4'd6;

    reg [3:0] state;

    // Registers
    reg [15:0] reg_clk_div;
    reg [7:0]  reg_tx_data;
    reg [7:0]  reg_rx_data;
    reg        cmd_start;
    reg        cmd_stop;
    reg        cmd_read;
    reg        cmd_write;
    reg        cmd_ack;
    
    wire       stat_tip;
    assign stat_tip = (state != S_IDLE) | cmd_start | cmd_stop | cmd_read | cmd_write;
    reg        stat_rxack;

    // Base MMIO Interface
    wire [3:0] reg_addr = mem_addr[5:2];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_ready <= 1'b0;
            mem_rdata <= 32'd0;
            reg_clk_div <= 16'd250; // ~100 kHz @ 100 MHz clk_sys
            reg_tx_data <= 8'd0;
            cmd_start <= 1'b0;
            cmd_stop <= 1'b0;
            cmd_read <= 1'b0;
            cmd_write <= 1'b0;
            cmd_ack <= 1'b0;
        end else begin
            // Clear commands ONLY when the I2C state machine has consumed them
            if (state != S_IDLE) begin
                cmd_start <= 1'b0;
                cmd_stop <= 1'b0;
                cmd_read <= 1'b0;
                cmd_write <= 1'b0;
            end
            mem_ready <= 1'b0;

            if (mem_valid && !mem_ready) begin
                if (|mem_wstrb) begin
                    case (reg_addr)
                        4'h0: begin // 0x00 CLK_DIV
                            if (mem_wstrb[0]) reg_clk_div[7:0] <= mem_wdata[7:0];
                            if (mem_wstrb[1]) reg_clk_div[15:8] <= mem_wdata[15:8];
                        end
                        4'h1: begin // 0x04 TX_DATA
                            if (mem_wstrb[0]) reg_tx_data <= mem_wdata[7:0];
                        end
                        4'h3: begin // 0x0C CMD
                            if (mem_wdata[0]) begin cmd_start <= 1'b1;  end
                            if (mem_wdata[1]) begin cmd_stop <= 1'b1;  end
                            if (mem_wdata[2]) begin cmd_read <= 1'b1;  end
                            if (mem_wdata[3]) begin cmd_write <= 1'b1;  end
                            if (mem_wstrb[0]) cmd_ack <= mem_wdata[4];
                        end
                        default: ;
                    endcase
                    mem_ready <= 1'b1;
                end else begin
                    case (reg_addr)
                        4'h0: begin mem_rdata <= {16'd0, reg_clk_div}; mem_ready <= 1'b1; end
                        4'h1: begin mem_rdata <= {24'd0, reg_tx_data}; mem_ready <= 1'b1; end
                        4'h2: begin // 0x08 RX_DATA
                            if (stat_tip) mem_ready <= 1'b0;
                            else begin mem_rdata <= {24'd0, reg_rx_data}; mem_ready <= 1'b1; end
                        end
                        4'h3: begin // 0x0C STAT
                            mem_rdata <= {29'd0, scl_in, stat_rxack, stat_tip};
                            mem_ready <= 1'b1;
                        end
                        default: begin mem_rdata <= 32'd0; mem_ready <= 1'b1; end
                    endcase
                end
            end
        end
    end

    // I2C State Machine Timing & Counters
    reg [15:0] timer;
    reg [2:0] bit_cnt;
    
    // I2C Timing states (4 phases per bit)
    reg [1:0] phase;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            timer <= 16'd0;
            phase <= 2'd0;
            bit_cnt <= 3'd0;
            
            stat_rxack <= 1'b1;
            reg_rx_data <= 8'd0;
            scl_out <= 1'b1; scl_oe <= 1'b1;
            sda_out <= 1'b1; sda_oe <= 1'b1;
        end else begin
            if (timer > 0) begin
                timer <= timer - 1;
            end else begin
                timer <= reg_clk_div;
                
                case (state)
                    S_IDLE: begin
                        if (cmd_start) begin
                            
                            state <= S_START;
                            phase <= 2'd0;
                        end else if (cmd_write) begin
                            
                            state <= S_TX;
                            bit_cnt <= 3'd7;
                            phase <= 2'd0;
                        end else if (cmd_read) begin
                            
                            state <= S_RX;
                            bit_cnt <= 3'd7;
                            phase <= 2'd0;
                        end else if (cmd_stop) begin
                            
                            state <= S_STOP;
                            phase <= 2'd0;
                        end else begin
                            
                        end
                    end
                    
                    S_START: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b1; sda_out <= 1'b1; scl_oe <= 1'b1; scl_out <= 1'b1; phase <= 2'd1; end
                            2'd1: begin sda_out <= 1'b0; phase <= 2'd2; end
                            2'd2: begin scl_out <= 1'b0; phase <= 2'd3; end
                            2'd3: begin state <= S_IDLE;  end
                        endcase
                    end
                    
                    S_TX: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b1; sda_out <= reg_tx_data[bit_cnt]; scl_out <= 1'b0; phase <= 2'd1; end
                            2'd1: begin scl_out <= 1'b1; phase <= 2'd2; end
                            2'd2: begin scl_out <= 1'b1; phase <= 2'd3; end
                            2'd3: begin 
                                scl_out <= 1'b0;
                                if (bit_cnt == 0) begin
                                    state <= S_ACK_W;
                                    phase <= 2'd0;
                                end else begin
                                    bit_cnt <= bit_cnt - 1;
                                    phase <= 2'd0;
                                end
                            end
                        endcase
                    end
                    
                    S_ACK_W: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b0; scl_out <= 1'b0; phase <= 2'd1; end
                            2'd1: begin scl_out <= 1'b1; phase <= 2'd2; end
                            2'd2: begin stat_rxack <= sda_in; scl_out <= 1'b1; phase <= 2'd3; end
                            2'd3: begin scl_out <= 1'b0; state <= S_IDLE;  end
                        endcase
                    end
                    
                    S_RX: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b0; scl_out <= 1'b0; phase <= 2'd1; end
                            2'd1: begin scl_out <= 1'b1; phase <= 2'd2; end
                            2'd2: begin reg_rx_data[bit_cnt] <= sda_in; scl_out <= 1'b1; phase <= 2'd3; end
                            2'd3: begin 
                                scl_out <= 1'b0;
                                if (bit_cnt == 0) begin
                                    state <= S_ACK_R;
                                    phase <= 2'd0;
                                end else begin
                                    bit_cnt <= bit_cnt - 1;
                                    phase <= 2'd0;
                                end
                            end
                        endcase
                    end
                    
                    S_ACK_R: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b1; sda_out <= cmd_ack; scl_out <= 1'b0; phase <= 2'd1; end
                            2'd1: begin scl_out <= 1'b1; phase <= 2'd2; end
                            2'd2: begin scl_out <= 1'b1; phase <= 2'd3; end
                            2'd3: begin scl_out <= 1'b0; state <= S_IDLE;  end
                        endcase
                    end
                    
                    S_STOP: begin
                        case (phase)
                            2'd0: begin sda_oe <= 1'b1; sda_out <= 1'b0; scl_out <= 1'b0; phase <= 2'd1; end
                            2'd1: begin scl_out <= 1'b1; phase <= 2'd2; end
                            2'd2: begin sda_out <= 1'b1; phase <= 2'd3; end
                            2'd3: begin state <= S_IDLE;  end
                        endcase
                    end
                endcase
            end
        end
    end

endmodule
