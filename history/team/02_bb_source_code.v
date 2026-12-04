
`timescale 1ns / 1ps

module BBa(
    input clk100,
    input [15:0] sw,
    output [7:0] seg,
    output [7:0] disp,
    output PWM,
    output Trig,
    input Echo,
    output red1,
    output TestA2
);

// =====================================================
// 1. MODE SELECTION
// =====================================================

wire AutoMode;
assign AutoMode = sw[15];

// SW15 = 0: Manual
// SW15 = 1: Automatic (PID will be added later)

// =====================================================
// 2. ULTRASONIC SENSOR
// =====================================================

reg [2:0] US_State = 0;

localparam IDLE      = 3'd0;
localparam TRIGGER   = 3'd1;
localparam WAIT_ECHO = 3'd2;
localparam MEASURE   = 3'd3;

reg [31:0] Timer = 0;
reg [31:0] EchoCount = 0;
reg [31:0] EchoTicks = 0;

reg TrigReg = 0;

assign Trig = TrigReg;

// Synchronize Echo input to FPGA clock

reg [1:0] EchoSync = 0;

always @(posedge clk100) begin
    EchoSync <= {EchoSync[0], Echo};
end

// Ultrasonic state machine

always @(posedge clk100) begin

    case (US_State)

        // Wait approximately 60ms

        IDLE: begin

            TrigReg <= 0;

            if (Timer < 32'd5_999_999) begin
                Timer <= Timer + 1;
            end

            else begin
                Timer <= 0;
                TrigReg <= 1;
                US_State <= TRIGGER;
            end

        end

        // 10us trigger pulse

        TRIGGER: begin

            if (Timer < 32'd999) begin
                Timer <= Timer + 1;
            end

            else begin
                Timer <= 0;
                TrigReg <= 0;
                US_State <= WAIT_ECHO;
            end

        end

        // Wait for Echo HIGH

        WAIT_ECHO: begin

            if (EchoSync[1]) begin

                EchoCount <= 0;
                Timer <= 0;
                US_State <= MEASURE;

            end

            else if (Timer < 32'd299_999) begin

                Timer <= Timer + 1;

            end

            else begin

                Timer <= 0;
                US_State <= IDLE;

            end

        end

        // Measure Echo HIGH duration

        MEASURE: begin

            if (EchoSync[1]) begin

                EchoCount <= EchoCount + 1;

                if (EchoCount >= 32'd299_999) begin

                    Timer <= 0;
                    US_State <= IDLE;

                end

            end

            else begin

                EchoTicks <= EchoCount;

                Timer <= 0;
                US_State <= IDLE;

            end

        end

        default: begin

            US_State <= IDLE;
            Timer <= 0;
            TrigReg <= 0;

        end

    endcase

end

// =====================================================
// 3. RAW DISTANCE CALCULATION
// =====================================================

// FPGA clock = 100MHz
//
// Distance in tenths of inches:
// EchoTicks * 27 / 40000
//
// Examples:
// 0.8 inches = 8 tenths
// 19.6 inches = 196 tenths

wire [63:0] DistanceProduct;

assign DistanceProduct =
    (EchoTicks * 64'd27) + 64'd20000;

wire [31:0] RawDistance;

assign RawDistance =
    DistanceProduct / 64'd40000;

// =====================================================
// 4. CALIBRATE DISTANCE
// =====================================================

// Measured starting position = 0.8 inches
// Measured ending position   = 19.6 inches
//
// Convert the usable 18.8 inch sensor range
// into a 22 inch beam coordinate.
//
// CalibratedDistance =
// (RawDistance - 0.8) * 22 / 18.8
//
// All values are in tenths of inches.

wire [63:0] CalibrationProduct;

assign CalibrationProduct =
    ((RawDistance - 32'd8) * 64'd220) + 64'd94;

wire [15:0] Distance;

assign Distance =
    (RawDistance <= 32'd8)   ? 16'd0 :
    (RawDistance >= 32'd196) ? 16'd220 :
    CalibrationProduct / 64'd188;

// Distance now ranges from:
// 0.0 inches to 22.0 inches.

// =====================================================
// 5. POSITION ERROR
// =====================================================

// Target center = 11.0 inches
// 11 inches = 110 tenths
//
// Negative = ball is before center
// Positive = ball is beyond center

wire signed [16:0] PositionError;

assign PositionError =
    $signed({1'b0, Distance}) - 17'sd110;

// Calculate absolute error for display

wire [16:0] ErrorMagnitude;

assign ErrorMagnitude =
    PositionError[16] ?
    (~PositionError + 17'd1) :
    PositionError;

// =====================================================
// 6. SERVO PWM
// =====================================================

// 100MHz clock
// 20ms period = 2,000,000 cycles
//
// 1ms = 100,000 cycles
// 1.5ms = 150,000 cycles
// 2ms = 200,000 cycles
//
// SW15 OFF = Manual
// SW15 ON  = Automatic (center hold for now)

reg [20:0] ServoCount = 0;

reg [31:0] ServoPulse;

wire [31:0] ManualProduct;

assign ManualProduct =
    sw[14:0] * 32'd100000;

always @(*) begin

    if (AutoMode) begin

        // Hold center until PID is implemented

        ServoPulse = 32'd150000;

    end

    else begin

        // Manual servo control

        ServoPulse =
            32'd100000 +
            (ManualProduct / 32'd32767);

    end

end

always @(posedge clk100) begin

    if (ServoCount >= 21'd1_999_999)
        ServoCount <= 0;

    else
        ServoCount <= ServoCount + 1;

end

assign PWM = (ServoCount < ServoPulse);

// =====================================================
// 7. STATUS OUTPUTS
// =====================================================

// LED turns on when ball is before center

assign red1 = PositionError[16];

// Debug output

assign TestA2 = EchoSync[1];

// =====================================================
// 8. SEVEN SEGMENT DISPLAY
// =====================================================

SSEG IN106(
    .clk100(clk100),
    .distance_tenths(Distance),
    .error_tenths(PositionError),
    .auto_mode(AutoMode),
    .seg(seg),
    .disp(disp)
);

endmodule


// =====================================================
// SEVEN SEGMENT DISPLAY MODULE
// =====================================================

module SSEG(
    input clk100,
    input [15:0] distance_tenths,
    input signed [16:0] error_tenths,
    input auto_mode,
    output reg [7:0] seg,
    output reg [7:0] disp
);

// =====================================================
// DISPLAY REFRESH
// =====================================================

reg [15:0] RefreshCount = 0;

always @(posedge clk100) begin
    RefreshCount <= RefreshCount + 1;
end

wire [2:0] Location;

assign Location = RefreshCount[15:13];

// =====================================================
// DISTANCE DIGITS
// =====================================================

wire [3:0] DistHundreds;
wire [3:0] DistTens;
wire [3:0] DistOnes;

assign DistHundreds = (distance_tenths / 100) % 10;
assign DistTens     = (distance_tenths / 10) % 10;
assign DistOnes     = distance_tenths % 10;

// =====================================================
// ERROR MAGNITUDE
// =====================================================

wire [16:0] ErrorMagnitude;

assign ErrorMagnitude =
    error_tenths[16] ?
    (~error_tenths + 17'd1) :
    error_tenths;

wire [3:0] ErrorHundreds;
wire [3:0] ErrorTens;
wire [3:0] ErrorOnes;

assign ErrorHundreds = (ErrorMagnitude / 100) % 10;
assign ErrorTens     = (ErrorMagnitude / 10) % 10;
assign ErrorOnes     = ErrorMagnitude % 10;

// =====================================================
// SELECT DISPLAY DIGIT
// =====================================================

reg [3:0] Digit;
reg DecimalPoint;

always @(*) begin

    Digit = 4'hF;
    DecimalPoint = 1'b1;

    case(Location)

        // Rightmost digit: MODE

        3'd0: begin
            Digit = auto_mode ? 4'hA : 4'hD;
        end

        // Error ones

        3'd1: begin
            Digit = ErrorOnes;
        end

        // Error tens

        3'd2: begin
            Digit = ErrorTens;
            DecimalPoint = 1'b0;
        end

        // Error hundreds

        3'd3: begin
            Digit = ErrorHundreds;
        end

        // Error sign

        3'd4: begin

            if (error_tenths[16])
                Digit = 4'hB;
            else
                Digit = 4'hF;

        end

        // Distance ones

        3'd5: begin
            Digit = DistOnes;
        end

        // Distance tens

        3'd6: begin
            Digit = DistTens;
            DecimalPoint = 1'b0;
        end

        // Distance hundreds

        3'd7: begin
            Digit = DistHundreds;
        end

    endcase

end

// =====================================================
// SEVEN SEGMENT DECODER
// =====================================================

// Active-low segment patterns.
// D uses the seven-segment D/d approximation.

reg [6:0] SegPattern;

always @(*) begin

    case(Digit)

        4'h0: SegPattern = 7'b1000000;
        4'h1: SegPattern = 7'b1001111;
        4'h2: SegPattern = 7'b0100100;
        4'h3: SegPattern = 7'b0110000;
        4'h4: SegPattern = 7'b0011001;
        4'h5: SegPattern = 7'b0010010;
        4'h6: SegPattern = 7'b0000010;
        4'h7: SegPattern = 7'b1111000;
        4'h8: SegPattern = 7'b0000000;
        4'h9: SegPattern = 7'b0011000;
        4'hA: SegPattern = 7'b0001000; // A
        4'hB: SegPattern = 7'b1111110; // Minus
        4'hD: SegPattern = 7'b0100001; // D/d
        4'hF: SegPattern = 7'b1111111; // Blank

        default: SegPattern = 7'b1111111;

    endcase

end

// =====================================================
// DISPLAY OUTPUT
// =====================================================

always @(*) begin

    // Active-low digit selection

    disp = ~(8'b00000001 << Location);

    seg[6:0] = SegPattern;

    // Active-low decimal point

    seg[7] = DecimalPoint;

end

endmodule
