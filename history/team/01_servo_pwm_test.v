
`timescale 1ns / 1ps

// TOP MODULE
module Servo_Top(
    input clk100,
    input [15:0] sw, //originally [18:0]
    output PWM
);

    wir [18:0] position;

    // Map 16 switches to 100,000-200,000 clock counts
    assign position = 19'd100000 +
                      (({3'b000, sw} * 19'd100000) / 19'd65535);

    PWM Servo_Controller(
        .clk100(clk100),
        .sw(position),
        .PWM(PWM)
    );

endmodule


// PWM GENERATOR
module PWM(
    input clk100,
    input [18:0] sw,
    output wire PWM
);

    wire [18:0] Compare_Value;
    reg [18:0] Count = 0;

    PWM_Format IN0(
        .sw(sw),
        .Compare_Value(Compare_Value)
    );

    // 5 ms PWM period
    always @(posedge clk100) begin
        if (Count == 19'd499999)
            Count <= 0;
        else
            Count <= Count + 1;
    end

    assign PWM = (Count < Compare_Value);

endmodule


// LIMIT SERVO PULSE WIDTH
module PWM_Format(
    input [18:0] sw,
    output reg [18:0] Compare_Value
);

    always @(*) begin
        if (sw < 19'd100000)
            Compare_Value = 19'd100000;
        else if (sw > 19'd200000)
            Compare_Value = 19'd200000;
        else
            Compare_Value = sw;
    end

endmodule
