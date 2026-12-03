`timescale 1ns / 1ps

module bam_to_angle(
  input signed [31:0] theta,
  output reg [8:0] degree
    );
    
    reg signed [63:0] mul_value;
    reg signed [31:0] angle;
    
    always @(*)begin
      mul_value = $signed(theta) * 64'sd180;

      angle = $signed(mul_value >>> 31);
      
      if(angle<0) degree = angle+360;
      else degree = angle;
      if (degree == 359) degree = 0;
      
    end
    
endmodule
