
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
// SW15 = 1: Automatic PID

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

// One-clock pulse when a new Echo measurement is complete
reg DistanceValid = 0;

// Synchronize Echo input to FPGA clock
reg [1:0] EchoSync = 0;

always @(posedge clk100) begin
    EchoSync <= {EchoSync[0], Echo};
end

// Ultrasonic state machine
always @(posedge clk100) begin

    // Default: DistanceValid is only high for one clock
    DistanceValid <= 0;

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

                // Save completed measurement
                EchoTicks <= EchoCount;

                // Notify PID that a new measurement is ready
                DistanceValid <= 1;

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

wire [63:0] DistanceProduct;

assign DistanceProduct =
    (EchoTicks * 64'd27) + 64'd20000;

wire [31:0] RawDistance;

assign RawDistance =
    DistanceProduct / 64'd40000;

// =====================================================
// 4. CALIBRATE DISTANCE
// =====================================================

// Raw starting position = 0.8 inches
// Raw ending position   = 19.6 inches
//
// Calibrated beam range = 0.0 to 22.0 inches
//
// Distance = (RawDistance - 8) * 220 / 188
//
// All values are in tenths of inches.

wire [63:0] CalibrationProduct;

assign CalibrationProduct =
    (RawDistance <= 32'd8) ?
    64'd0 :
    (((RawDistance - 32'd8) * 64'd220) + 64'd94);

wire [15:0] Distance;

assign Distance =
    (RawDistance <= 32'd8)   ? 16'd0 :
    (RawDistance >= 32'd196) ? 16'd220 :
    CalibrationProduct / 64'd188;

// Distance ranges from 0.0 to 22.0 inches.

// =====================================================
// 5. POSITION ERROR
// =====================================================

// Target = 12.8 inches
// 12.8 inches = 128 tenths
//
// Positive error = ball is BEFORE target
// Negative error = ball is BEYOND target
//
// Error = Target - Distance

wire signed [16:0] PositionError;

assign PositionError =
    17'sd128 - $signed({1'b0, Distance});

// =====================================================
// 6. PID CONTROLLER
// =====================================================

wire [20:0] AutoServoPulse;

BallBeamPID PID1 (
    .clk(clk100),
    .distance_valid(DistanceValid),
    .distance_tenths(Distance),
    .servo_pulse(AutoServoPulse)
);

// =====================================================
// 7. SERVO PWM
// =====================================================

// 100MHz clock
// 20ms period = 2,000,000 clocks
//
// 1ms   = 100,000 clocks
// 1.5ms = 150,000 clocks
// 2ms   = 200,000 clocks
//
// Manual: SW15 = 0
// Auto:   SW15 = 1

reg [20:0] ServoCount = 0;

wire [31:0] ManualProduct;
wire [31:0] ManualServoPulse;
wire [31:0] SelectedServoPulse;

assign ManualProduct =
    sw[14:0] * 32'd100000;

assign ManualServoPulse =
    32'd100000 + (ManualProduct / 32'd32767);

// Select manual or automatic servo pulse
assign SelectedServoPulse =
    AutoMode ? {11'd0, AutoServoPulse} : ManualServoPulse;

// Generate 20ms servo period
always @(posedge clk100) begin

    if (ServoCount >= 21'd1_999_999)
        ServoCount <= 0;
    else
        ServoCount <= ServoCount + 1;

end

assign PWM = (ServoCount < SelectedServoPulse);

// =====================================================
// 8. STATUS OUTPUTS
// =====================================================

// LED turns on when ball is BEFORE 12.8 inches
assign red1 = (PositionError > 0);

// Debug output
assign TestA2 = EchoSync[1];

// =====================================================
// 9. SEVEN SEGMENT DISPLAY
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
// PID CONTROLLER MODULE
// =====================================================

module BallBeamPID #(
    parameter integer KP = 100,
    parameter integer KI = 0,
    parameter integer KD = 100,
    parameter integer SERVO_DIR = 1
)(
    input clk,
    input distance_valid,
    input [15:0] distance_tenths,
    output reg [20:0] servo_pulse = 21'd150000
);

// Target is 12.8 inches (128 tenths).
localparam signed [31:0] SETPOINT     = 32'sd128;
localparam signed [31:0] SERVO_CENTER = 32'sd150000;
localparam signed [31:0] SERVO_MIN    = 32'sd120000;
localparam signed [31:0] SERVO_MAX    = 32'sd180000;
localparam signed [31:0] I_LIMIT      = 32'sd2000;

// Smoothing and motion settings:
// IIR distance filter: 75% previous value + 25% new median.
// PID executes once per 2 ultrasonic measurements (~120 ms).
// Servo pulse changes by no more than 2500 clocks (25 us) per PID update.
localparam integer UPDATE_DIV      = 2;
localparam signed [31:0] MAX_STEP   = 32'sd2500;

reg signed [31:0] error_previous = 0;
reg signed [31:0] integral = 0;
reg [15:0] previous_distance1 = 0;
reg [15:0] previous_distance2 = 0;
reg [1:0] sample_count = 0;
reg update_phase = 0;
reg filter_started = 0;
reg [15:0] smooth_distance = 0;

// Three-sample median suppresses isolated ultrasonic spikes.
wire [15:0] filtered_distance;
assign filtered_distance =
    ((previous_distance1 <= previous_distance2) &&
     (previous_distance2 <= distance_tenths)) ? previous_distance2 :
    ((previous_distance1 <= distance_tenths) &&
     (distance_tenths <= previous_distance2)) ? distance_tenths :
    ((previous_distance2 <= previous_distance1) &&
     (previous_distance1 <= distance_tenths)) ? previous_distance1 :
    ((previous_distance2 <= distance_tenths) &&
     (distance_tenths <= previous_distance1)) ? distance_tenths :
    ((distance_tenths <= previous_distance1) &&
     (previous_distance1 <= previous_distance2)) ? previous_distance1 :
    previous_distance2;

// Calculate the next filtered distance combinationally so the controller
// can use the newest result on the same valid-measurement event.
wire [17:0] smooth_sum;
wire [15:0] smooth_next;
assign smooth_sum = filter_started ?
    ({2'b0, smooth_distance} * 18'd3) + {2'b0, filtered_distance} :
    {2'b0, filtered_distance};
assign smooth_next = filter_started ? (smooth_sum >> 2) : filtered_distance;

wire signed [31:0] error_now;
assign error_now = SETPOINT - $signed({16'd0, smooth_next});

// A small deadband prevents needless corrections around the setpoint.
wire signed [31:0] error_used;
assign error_used = ((error_now >= -32'sd1) && (error_now <= 32'sd1))
                 ? 32'sd0 : error_now;

wire signed [31:0] integral_sum;
assign integral_sum = integral + error_used;
wire signed [31:0] integral_next;
assign integral_next =
    (integral_sum > I_LIMIT)  ? I_LIMIT :
    (integral_sum < -I_LIMIT) ? -I_LIMIT : integral_sum;

wire signed [31:0] derivative;
assign derivative = error_used - error_previous;

wire signed [31:0] p_term, i_term, d_term;
assign p_term = KP * error_used;
assign i_term = KI * integral_next;
assign d_term = KD * derivative;

wire signed [31:0] correction;
assign correction = p_term + i_term + d_term;

wire signed [31:0] servo_candidate_raw;
assign servo_candidate_raw = SERVO_CENTER + (SERVO_DIR * correction);
wire signed [31:0] servo_candidate;
assign servo_candidate =
    (servo_candidate_raw < SERVO_MIN) ? SERVO_MIN :
    (servo_candidate_raw > SERVO_MAX) ? SERVO_MAX :
    servo_candidate_raw;

wire signed [31:0] pulse_delta;
assign pulse_delta = servo_candidate - $signed({11'd0, servo_pulse});

wire signed [31:0] limited_delta;
assign limited_delta =
    (pulse_delta > MAX_STEP)  ? MAX_STEP :
    (pulse_delta < -MAX_STEP) ? -MAX_STEP :
    pulse_delta;

wire signed [31:0] pulse_next;
assign pulse_next = $signed({11'd0, servo_pulse}) + limited_delta;

always @(posedge clk) begin
    if (distance_valid) begin
        // Update median history and low-pass filter on every measurement.
        previous_distance2 <= previous_distance1;
        previous_distance1 <= distance_tenths;
        smooth_distance <= smooth_next;
        filter_started <= 1'b1;

        if (sample_count < 3)
            sample_count <= sample_count + 1'b1;

        // Decimate the control loop: act on every second sensor reading.
        if (update_phase == 1'b0) begin
            update_phase <= 1'b1;
        end else begin
            update_phase <= 1'b0;

            // Give the median history time to fill before moving the servo.
            if (sample_count < 2) begin
                servo_pulse <= 21'd150000;
                error_previous <= error_used;
                integral <= 0;
            end else begin
                integral <= integral_next;
                error_previous <= error_used;

                // Apply the bounded pulse change for smoother motion.
                if (pulse_next < SERVO_MIN)
                    servo_pulse <= 21'd120000;
                else if (pulse_next > SERVO_MAX)
                    servo_pulse <= 21'd180000;
                else
                    servo_pulse <= pulse_next[20:0];
            end
        end
    end
end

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







