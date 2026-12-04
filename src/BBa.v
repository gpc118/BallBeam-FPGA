`timescale 1ns / 1ps
// =====================================================================
// BBa_blended.v  -  your BBa structure + the filter chain
//
// Echo -> [3-vote] -> [width gate] -> [calibration, no dividers]
//      -> [median-3] -> [jump gate] -> [alpha-beta pos+vel]
//      -> [PID, D on velocity, pipelined] -> [slew] -> [latched PWM]
//
// Units: c-in = 0.01 in, Q4 = value x16, pulse = 10 ns clocks
// sw[15] = 0 manual, 1 auto
// sw[0]  = 1 -> right half of display shows servo pulse in us (calibration)
// =====================================================================

module BBa(
    input         clk100,
    input  [15:0] sw,
    output [7:0]  seg,
    output [7:0]  disp,
    output        PWM,
    output        Trig,
    input         Echo,
    output        red1,
    output        TestA2
);

// =====================================================
// 1. MODE SELECTION + SETTINGS
// =====================================================

wire AutoMode  = sw[15];
wire ShowPulse = sw[0];                 // manual LSB = 30 ns, harmless to reuse

localparam [15:0] SETPOINT_C = 16'd1280;   // 12.80 in

// =====================================================
// 2. ULTRASONIC SENSOR
// =====================================================

wire [18:0] EchoTicks;
wire        EchoValid, EchoMiss, EchoClean;

us_ranger US1 (
    .clk(clk100), .echo(Echo), .trig(Trig),
    .ticks(EchoTicks), .valid(EchoValid), .miss(EchoMiss), .echo_f(EchoClean)
);

// =====================================================
// 3 + 4. RAW DISTANCE + CALIBRATION  (pipelined, no dividers)
// =====================================================

wire [15:0] DistanceCal_c;
wire        DistanceValid;

dist_calib CAL1 (
    .clk(clk100), .ticks(EchoTicks), .valid(EchoValid),
    .dist_c(DistanceCal_c), .dist_v(DistanceValid)
);

// =====================================================
// 5. MEASUREMENT FILTER
// =====================================================

wire signed [23:0] Pos_q4, Vel_q4;
wire               FilterUpdate, SensorFault;

meas_filter FLT1 (
    .clk(clk100), .z_valid(DistanceValid), .z(DistanceCal_c), .miss(EchoMiss),
    .x_q4(Pos_q4), .v_q4(Vel_q4), .upd(FilterUpdate), .fault(SensorFault)
);

wire [15:0] Distance_c = Pos_q4[19:4];     // filtered, 0..2200

// =====================================================
// 6. PID CONTROLLER
// =====================================================

wire [31:0] ManualProduct    = sw[14:0] * 32'd3125;           // 100000/32768 = 3125/1024
wire [20:0] ManualServoPulse = 21'd100000 + ManualProduct[26:10];
wire [20:0] ServoPulse;

BallBeamPID #(
    .KP(25), .KI(1), .KD(250),           // = 250 / 10 / 2500 in your old per-0.1-in units
    .SERVO_DIR(1),                       // -1 if the ball is pushed the wrong way
    .LEVEL_TRIM(0),                      // pulse offset so the beam is level at "center"
    .DEADBAND(10),                       // 0.10 in
    .GSH(4),
    .SLEW(40000),
    .I_LIMIT(160000),                    // max I term = KI*I_LIMIT>>4 = 10000 clk
    .I_ZONE(300)                         // integrate only within 3.00 in of setpoint
) PID1 (
    .clk(clk100), .auto_mode(AutoMode), .update(FilterUpdate), .fault(SensorFault),
    .pos_q4(Pos_q4), .vel_q4(Vel_q4), .setpoint_c(SETPOINT_C),
    .manual_pulse(ManualServoPulse), .servo_pulse(ServoPulse)
);

// =====================================================
// 7. SERVO PWM  (pulse latched at frame start, registered output)
// =====================================================

reg [20:0] ServoCount   = 0;
reg [20:0] PulseLatched = 21'd150000;
reg        PWM_r        = 0;

always @(posedge clk100) begin
    if (ServoCount == 21'd1_999_999) begin
        ServoCount   <= 0;
        PulseLatched <= ServoPulse;
    end else
        ServoCount <= ServoCount + 1'b1;
    PWM_r <= (ServoCount < PulseLatched);
end

assign PWM = PWM_r;

// =====================================================
// 8. STATUS + DISPLAY VALUES  (registered)
// =====================================================

wire signed [17:0] ErrW = $signed({2'b00, SETPOINT_C}) - $signed({2'b00, Distance_c});

reg signed [17:0] ErrC       = 0;
reg        [17:0] ErrMag     = 0;
reg               ErrNeg     = 0;
reg        [10:0] DistTenths = 0;
reg        [10:0] ErrTenths  = 0;
reg        [10:0] PulseUs    = 0;

always @(posedge clk100) begin
    ErrC       <= ErrW;
    ErrNeg     <= ErrW[17];
    ErrMag     <= ErrW[17] ? -ErrW : ErrW;
    DistTenths <= ((Distance_c   + 32'd5)  * 32'd6554) >> 16;   // /10
    ErrTenths  <= ((ErrMag       + 32'd5)  * 32'd6554) >> 16;   // /10
    PulseUs    <= ((PulseLatched + 32'd50) * 32'd5243) >> 19;   // /100
end

assign red1   = (ErrC > 0);            // ball before target
assign TestA2 = EchoClean;

// =====================================================
// 9. SEVEN SEGMENT DISPLAY
// =====================================================

SSEG IN106 (
    .clk100(clk100),
    .left_val(DistTenths),
    .right_val(ShowPulse ? PulseUs : ErrTenths),
    .right_neg(ShowPulse ? 1'b0 : ErrNeg),
    .show_pulse(ShowPulse),
    .auto_mode(AutoMode),
    .fault(SensorFault),
    .seg(seg),
    .disp(disp)
);

endmodule


// =====================================================================
// us_ranger : fixed 60 ms period, 3-sample echo vote, runt + timeout reject
// =====================================================================
module us_ranger #(
    parameter integer PERIOD       = 6_000_000,   // 60 ms
    parameter integer TRIG_CLKS    = 1000,        // 10 us
    parameter integer WAIT_TIMEOUT = 300_000,     // 3 ms for echo to rise
    parameter integer ECHO_TIMEOUT = 450_000,     // 4.5 ms ~ 30 in (old 3 ms = 20.3 in!)
    parameter integer MIN_TICKS    = 4000         // reject echoes < ~0.27 in
)(
    input             clk,
    input             echo,
    output reg        trig   = 0,
    output reg [18:0] ticks  = 0,
    output reg        valid  = 0,
    output reg        miss   = 0,
    output reg        echo_f = 0
);

(* ASYNC_REG = "TRUE" *) reg [2:0] sr = 0;
reg [22:0] per = 0;
reg [18:0] cnt = 0;
reg [1:0]  st  = 0;

localparam S_IDLE = 2'd0, S_TRIG = 2'd1, S_WAIT = 2'd2, S_MEAS = 2'd3;

wire start = (per == PERIOD-1);

always @(posedge clk) begin
    sr <= {sr[1:0], echo};
    if (&sr)       echo_f <= 1'b1;
    else if (~|sr) echo_f <= 1'b0;

    per   <= start ? 23'd0 : per + 1'b1;
    valid <= 1'b0;
    miss  <= 1'b0;

    case (st)
        S_IDLE: if (start) begin
            trig <= 1'b1; cnt <= 0; st <= S_TRIG;
        end

        S_TRIG: if (cnt == TRIG_CLKS-1) begin
            trig <= 1'b0; cnt <= 0; st <= S_WAIT;
        end else cnt <= cnt + 1'b1;

        S_WAIT:
            if (echo_f) begin
                cnt <= 0; st <= S_MEAS;
            end else if (cnt == WAIT_TIMEOUT-1) begin
                miss <= 1'b1; st <= S_IDLE;
            end else cnt <= cnt + 1'b1;

        S_MEAS:
            if (echo_f) begin
                if (cnt == ECHO_TIMEOUT-1) begin miss <= 1'b1; st <= S_IDLE; end
                else cnt <= cnt + 1'b1;
            end else begin
                if (cnt >= MIN_TICKS) begin ticks <= cnt; valid <= 1'b1; end
                else miss <= 1'b1;
                st <= S_IDLE;
            end
    endcase
end

endmodule


// =====================================================================
// dist_calib : ticks -> raw c-in -> calibrated c-in   (3 pipeline stages)
//   raw = ticks * 27/4000        (constant 27/4000 * 2^32)
//   cal = (raw - 80) * 220/188   (constant 220/188 * 2^16), clamp 0..2200
// =====================================================================
module dist_calib #(
    parameter [31:0] K_RAW    = 32'd28991029,
    parameter [15:0] RAW_OFFS = 16'd80,        // 0.80 in
    parameter [23:0] CAL_GAIN = 24'd76694,
    parameter [15:0] FULL     = 16'd2200       // 22.00 in
)(
    input             clk,
    input      [18:0] ticks,
    input             valid,
    output reg [15:0] dist_c = 0,
    output reg        dist_v = 0
);

reg        v1 = 0, v2 = 0;
reg [15:0] raw = 0;
reg [15:0] rel = 0;

wire [47:0] p0 = ticks * K_RAW + 48'h0000_8000_0000;
wire [39:0] p1 = rel * CAL_GAIN + 40'h00_0000_8000;
wire [23:0] c  = p1[39:16];

always @(posedge clk) begin
    v1     <= valid;
    v2     <= v1;
    dist_v <= v2;
    if (valid) raw  <= p0[47:32];
    if (v1)    rel  <= (raw > RAW_OFFS) ? (raw - RAW_OFFS) : 16'd0;
    if (v2)    dist_c <= (c > FULL) ? FULL : c[15:0];
end

endmodule


// =====================================================================
// meas_filter : median-3 -> jump gate -> alpha-beta, coast on miss
// =====================================================================
module meas_filter #(
    parameter integer ALPHA_SH = 1,     // alpha = 1/2
    parameter integer BETA_SH  = 3,     // beta  = 1/8  (2 = faster velocity)
    parameter integer GATE     = 400,   // 4.00 in max jump per sample
    parameter integer MAX_REJ  = 3,
    parameter integer MAX_MISS = 8
)(
    input                    clk,
    input                    z_valid,
    input             [15:0] z,
    input                    miss,
    output reg signed [23:0] x_q4  = 0,
    output reg signed [23:0] v_q4  = 0,
    output reg               upd   = 0,
    output reg               fault = 0
);

localparam signed [23:0] X_MAX  = 24'sd35200;
localparam signed [23:0] GATE_Q = GATE * 16;

reg [15:0] m1 = 0, m2 = 0;
reg        primed = 0;
reg [3:0]  rej = 0, mis = 0;

function [15:0] med3;
    input [15:0] a, b, c;
    reg   [15:0] lo, hi;
    begin
        lo   = (a < b) ? a : b;
        hi   = (a < b) ? b : a;
        med3 = (c < lo) ? lo : (c > hi) ? hi : c;
    end
endfunction

function signed [23:0] clampx;
    input signed [23:0] a;
    begin
        clampx = (a < 0) ? 24'sd0 : (a > X_MAX) ? X_MAX : a;
    end
endfunction

wire        [15:0] med      = med3(z, m1, m2);
wire signed [23:0] zq       = $signed({8'd0, med}) <<< 4;
wire signed [23:0] zq_raw   = $signed({8'd0, z})   <<< 4;
wire signed [23:0] xp       = x_q4 + v_q4;
wire signed [23:0] r        = zq - xp;
wire signed [23:0] r_abs    = r[23] ? -r : r;
wire               gate_bad = (r_abs > GATE_Q);

always @(posedge clk) begin
    upd <= 1'b0;

    if (z_valid) begin
        mis   <= 0;
        fault <= 1'b0;
        upd   <= 1'b1;

        if (!primed) begin
            m1 <= z; m2 <= z;
            x_q4 <= zq_raw; v_q4 <= 0;
            primed <= 1'b1; rej <= 0;
        end else begin
            m2 <= m1; m1 <= z;
            if (!gate_bad) begin
                x_q4 <= clampx(xp + (r >>> ALPHA_SH));
                v_q4 <= v_q4 + (r >>> BETA_SH);
                rej  <= 0;
            end else if (rej < MAX_REJ) begin
                x_q4 <= clampx(xp);
                v_q4 <= v_q4 - (v_q4 >>> 2);
                rej  <= rej + 1'b1;
            end else begin
                x_q4 <= zq; v_q4 <= 0; rej <= 0;
            end
        end
    end
    else if (miss) begin
        if (primed) begin
            x_q4 <= clampx(xp);
            v_q4 <= v_q4 - (v_q4 >>> 2);
        end
        if (mis != 4'hF) mis <= mis + 1'b1;
        if (mis >= MAX_MISS-1) fault <= 1'b1;
        upd <= primed | (mis >= MAX_MISS-1);
    end
end

endmodule


// =====================================================================
// BallBeamPID : 6-stage pipeline (meets 100 MHz timing)
//   soft deadband, D on filtered velocity, integral zone + anti-windup,
//   fault -> center, slew limit, bumpless manual -> auto
// =====================================================================
module BallBeamPID #(
    parameter integer KP         = 25,
    parameter integer KI         = 1,
    parameter integer KD         = 250,
    parameter integer SERVO_DIR  = 1,
    parameter integer LEVEL_TRIM = 0,
    parameter integer DEADBAND   = 10,
    parameter integer GSH        = 4,
    parameter integer SLEW       = 40000,
    parameter integer I_LIMIT    = 160000,
    parameter integer I_ZONE     = 300
)(
    input                    clk,
    input                    auto_mode,
    input                    update,
    input                    fault,
    input  signed     [23:0] pos_q4,
    input  signed     [23:0] vel_q4,
    input             [15:0] setpoint_c,
    input             [20:0] manual_pulse,
    output reg        [20:0] servo_pulse = 21'd150000
);

localparam signed [31:0] CENTER = 32'sd150000 + LEVEL_TRIM;
localparam signed [31:0] PMIN   = 32'sd120000;
localparam signed [31:0] PMAX   = 32'sd180000;
localparam signed [31:0] DB_Q4  = DEADBAND * 16;
localparam signed [31:0] IZ_Q4  = I_ZONE * 16;

reg [4:0] stg = 0;
always @(posedge clk) stg <= {stg[3:0], update};

wire signed [31:0] e_w  = ($signed({16'd0, setpoint_c}) <<< 4) - pos_q4;
wire signed [31:0] e_dw = (e_w >  DB_Q4) ? (e_w - DB_Q4) :
                          (e_w < -DB_Q4) ? (e_w + DB_Q4) : 32'sd0;

reg signed [31:0] integ = 0;
reg signed [31:0] e_db = 0, v_r = 0;
reg signed [31:0] p_r = 0, d_r = 0, i_r = 0, inext = 0, corr = 0, tgt = 0;
reg               in_zone = 0, sat = 0;

wire signed [31:0] isum = integ + e_db;
wire signed [31:0] cand = CENTER + SERVO_DIR * corr;
wire signed [31:0] cur  = $signed({11'd0, servo_pulse});
wire signed [31:0] dlt  = tgt - cur;

always @(posedge clk) begin
    // S1: capture error (soft deadband) and velocity
    if (update) begin
        e_db <= e_dw;
        v_r  <= vel_q4;
    end

    // S2: P, D, next integral, zone check
    if (stg[0]) begin
        p_r     <= KP * e_db;
        d_r     <= KD * v_r;                  // D on measurement: d(err)/dt = -v
        inext   <= (isum >  I_LIMIT) ?  I_LIMIT :
                   (isum < -I_LIMIT) ? -I_LIMIT : isum;
        in_zone <= (e_db < IZ_Q4) && (e_db > -IZ_Q4);
    end

    // S3: I
    if (stg[1]) i_r <= KI * inext;

    // S4: sum
    if (stg[2]) corr <= (p_r + i_r - d_r) >>> GSH;

    // S5: clamp, fault
    if (stg[3]) begin
        sat <= (cand < PMIN) || (cand > PMAX);
        tgt <= fault        ? CENTER :
               (cand < PMIN) ? PMIN  :
               (cand > PMAX) ? PMAX  : cand;
    end

    // S6: integral update + slew-limited output
    if (!auto_mode) begin
        servo_pulse <= manual_pulse;          // bumpless: start auto from here
        integ       <= 0;
    end
    else if (stg[4]) begin
        if (fault)                integ <= 0;
        else if (!sat && in_zone) integ <= inext;

        if      (dlt >  SLEW) servo_pulse <= servo_pulse + SLEW;
        else if (dlt < -SLEW) servo_pulse <= servo_pulse - SLEW;
        else                  servo_pulse <= tgt[20:0];
    end
end

endmodule


// =====================================================================
// SSEG : sequential double-dabble (11-bit -> 4 BCD), no dividers
//   left  : distance  xx.x
//   right : error    -xx.x   or servo pulse  xxxx us (sw[0])
//   digit 0 : A auto / d manual / E sensor fault
// =====================================================================
module SSEG(
    input            clk100,
    input     [10:0] left_val,
    input     [10:0] right_val,
    input            right_neg,
    input            show_pulse,
    input            auto_mode,
    input            fault,
    output reg [7:0] seg,
    output reg [7:0] disp
);

reg [15:0] RefreshCount = 0;
always @(posedge clk100) RefreshCount <= RefreshCount + 1'b1;
wire [2:0] Location = RefreshCount[15:13];

function [26:0] dab;
    input [26:0] s;
    reg   [26:0] t;
    begin
        t = s;
        if (t[26:23] >= 5) t[26:23] = t[26:23] + 4'd3;
        if (t[22:19] >= 5) t[22:19] = t[22:19] + 4'd3;
        if (t[18:15] >= 5) t[18:15] = t[18:15] + 4'd3;
        if (t[14:11] >= 5) t[14:11] = t[14:11] + 4'd3;
        dab = t << 1;
    end
endfunction

reg [3:0]  bc = 0;
reg [26:0] sl = 0, sr = 0;
reg [15:0] L = 0, R = 0;

always @(posedge clk100) begin
    if (bc == 0) begin
        sl <= {16'd0, left_val}; sr <= {16'd0, right_val}; bc <= 4'd1;
    end else if (bc <= 4'd11) begin
        sl <= dab(sl); sr <= dab(sr); bc <= bc + 1'b1;
    end else begin
        L <= sl[26:11]; R <= sr[26:11]; bc <= 4'd0;
    end
end

reg [3:0] Digit;
reg       DecimalPoint;        // active low

always @(*) begin
    Digit        = 4'hF;
    DecimalPoint = 1'b1;
    case (Location)
        3'd0: Digit = fault ? 4'hE : (auto_mode ? 4'hA : 4'hD);
        3'd1: Digit = R[3:0];
        3'd2: begin Digit = R[7:4]; DecimalPoint = show_pulse; end
        3'd3: Digit = (!show_pulse && R[11:8] == 0) ? 4'hF : R[11:8];
        3'd4: Digit = show_pulse ? R[15:12] : (right_neg ? 4'hB : 4'hF);
        3'd5: Digit = L[3:0];
        3'd6: begin Digit = L[7:4]; DecimalPoint = 1'b0; end
        3'd7: Digit = (L[11:8] == 0) ? 4'hF : L[11:8];
    endcase
end

reg [6:0] SegPattern;
always @(*) begin
    case (Digit)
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
        4'hA: SegPattern = 7'b0001000;   // A
        4'hB: SegPattern = 7'b1111110;   // minus
        4'hD: SegPattern = 7'b0100001;   // d
        4'hE: SegPattern = 7'b0000110;   // E
        default: SegPattern = 7'b1111111;
    endcase
end

always @(*) begin
    disp     = ~(8'b00000001 << Location);
    seg[6:0] = SegPattern;
    seg[7]   = DecimalPoint;
end

endmodule
