`timescale 1ns / 1ps
// =====================================================================
// BBa_patrol.v - Ball & Beam controller (Nexys A7-100T pinout kept)
// Units: distance = 0.01 in (c-in), Q4 = value*16, servo pulse = 10 ns clocks
// Pipeline: us_ranger -> dist_calib -> meas_filter -> sp_patrol
//           -> BallBeamPID -> PWM
// sw[15]=auto, sw[14]=patrol A<->B (auto mode only)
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

localparam signed [15:0] SP_BASE = 16'sd1280;  // 12.80 in
localparam TRIM_EN = 0;                        // 1: sw[5:0] signed trim, 0.05 in/step

wire AutoMode = sw[15];                        // 0 manual, 1 auto PID
wire Patrol   = sw[14] & sw[15];               // patrol only in auto

// ---------------- 1. ultrasonic ranger ----------------
wire        us_valid, us_miss, echo_f;
wire [18:0] us_ticks;

us_ranger #(.PERIOD(6_000_000)) U_US (
    .clk(clk100), .echo(Echo), .trig(Trig),
    .ticks(us_ticks), .valid(us_valid), .miss(us_miss), .echo_f(echo_f)
);

// ---------------- 2. ticks -> calibrated 0.01 in ----------------
wire [15:0] cal_c;
wire        cal_v;

dist_calib U_CAL (
    .clk(clk100), .ticks(us_ticks), .valid(us_valid),
    .dist(cal_c), .dist_v(cal_v)
);

// ---------------- 3. measurement filter ----------------
wire signed [23:0] x_q4, v_q4;
wire f_upd, f_fault;

meas_filter U_FLT (
    .clk(clk100), .z_valid(cal_v), .z(cal_c), .miss(us_miss),
    .x_q4(x_q4), .v_q4(v_q4), .upd(f_upd), .fault(f_fault)
);

wire [15:0] pos_c = x_q4[19:4];                // filtered position, 0.01 in

// ---------------- 4. setpoint (fixed / patrol) + manual pulse ----------------
wire signed [15:0] trim    = TRIM_EN ? ($signed(sw[5:0]) * 5) : 16'sd0;
wire signed [15:0] sp_fix  = SP_BASE + trim;
wire signed [15:0] sp_pat;

sp_patrol #(
    .PT_A(16'sd500),      // 5.00 in
    .PT_B(16'sd1800),     // 18.00 in
    .SP_STEP(16'sd40),    // 0.40 in per update (~6.7 in/s) -> caps momentum
    .TOL(16'sd60),        // +/-0.60 in counts as arrived
    .DWELL(25)            // updates (~1.5 s) held at each point
) U_PAT (
    .clk(clk100), .en(Patrol), .upd(f_upd), .fault(f_fault),
    .pos_c(pos_c), .sp_init(sp_fix), .sp_c(sp_pat)
);

wire signed [15:0] sp_c = Patrol ? sp_pat : sp_fix;

wire [31:0] man_prod = sw[14:0] * 32'd3125;    // 100000/32768 = 3125/1024 exactly
wire [20:0] manual_pulse = 21'd100000 + {4'd0, man_prod[26:10]};

// ---------------- 5. PID ----------------
wire [20:0] servo_pulse;

BallBeamPID #(
    .KP(40), .KI(2), .KD(60),
    .SERVO_DIR(1),         // flip to -1 if ball is pushed to the wrong end
    .LEVEL_TRIM(0),        // +/- clocks so beam is level at "center"
    .DEADBAND(10), .GSH(4),
    .SLEW(40000), .I_LIMIT(60000)
) PID1 (
    .clk(clk100), .en(AutoMode), .upd(f_upd), .fault(f_fault),
    .x_q4(x_q4), .v_q4(v_q4), .sp_c(sp_c),
    .manual_pulse(manual_pulse), .servo_pulse(servo_pulse)
);

// ---------------- 6. glitch-free servo PWM ----------------
reg [20:0] ServoCount = 0;
reg [20:0] pulse_lat  = 21'd150000;
reg        PWM_r      = 0;

always @(posedge clk100) begin
    if (ServoCount == 21'd1_999_999) begin
        ServoCount <= 0;
        pulse_lat  <= servo_pulse;             // latch only at frame start
    end else
        ServoCount <= ServoCount + 1;
    PWM_r <= (ServoCount < pulse_lat);         // registered output
end
assign PWM = PWM_r;

// ---------------- 7. status / display ----------------
assign red1   = (sp_c > $signed({1'b0, pos_c}));
assign TestA2 = echo_f;

wire signed [17:0] err_c = $signed({{2{sp_c[15]}}, sp_c}) - $signed({2'b00, pos_c});
wire        err_neg = err_c[17];
wire [17:0] err_mag = err_neg ? -err_c : err_c;

wire [31:0] err_t  = ((err_mag + 18'd5) * 32'd6554) >> 16;   // /10 w/ rounding
wire [31:0] dist_t = ((pos_c + 16'd5)   * 32'd6554) >> 16;

SSEG IN106 (
    .clk100(clk100), .dist_t(dist_t[9:0]), .err_t(err_t[9:0]),
    .err_neg(err_neg), .auto_mode(AutoMode), .fault(f_fault),
    .seg(seg), .disp(disp)
);

endmodule


// =====================================================================
// sp_patrol : ramped setpoint that alternates between PT_A and PT_B
// =====================================================================
module sp_patrol #(
    parameter signed [15:0] PT_A    = 16'sd500,
    parameter signed [15:0] PT_B    = 16'sd1800,
    parameter signed [15:0] SP_STEP = 16'sd40,
    parameter signed [15:0] TOL     = 16'sd60,
    parameter integer       DWELL   = 25
)(
    input                     clk,
    input                     en,
    input                     upd,
    input                     fault,
    input      [15:0]         pos_c,
    input  signed [15:0]      sp_init,
    output reg signed [15:0]  sp_c = 16'sd1280
);

reg        to_b  = 1'b0;                       // 0: heading to A, 1: heading to B
reg [7:0]  dwell = 8'd0;

wire signed [15:0] tgt   = to_b ? PT_B : PT_A;
wire signed [16:0] d_sp  = $signed({tgt[15], tgt}) - $signed({sp_c[15], sp_c});
wire signed [16:0] d_pos = $signed({tgt[15], tgt}) - $signed({1'b0, pos_c});
wire signed [16:0] ad_pos = d_pos[16] ? -d_pos : d_pos;
wire               sp_at  = (d_sp == 17'sd0);
wire               arrived = sp_at && (ad_pos <= TOL);

always @(posedge clk) begin
    if (!en) begin
        sp_c  <= sp_init;                      // bumpless entry
        to_b  <= 1'b0;
        dwell <= 8'd0;
    end else if (upd && !fault) begin
        // ramp setpoint toward target (limits ball speed / momentum)
        if (d_sp > SP_STEP)        sp_c <= sp_c + SP_STEP;
        else if (d_sp < -SP_STEP)  sp_c <= sp_c - SP_STEP;
        else                       sp_c <= tgt;

        if (arrived) begin
            if (dwell >= DWELL) begin
                to_b  <= ~to_b;
                dwell <= 8'd0;
            end else
                dwell <= dwell + 1'b1;
        end else
            dwell <= 8'd0;
    end
end

endmodule


// =====================================================================
// us_ranger : fixed-period trigger, glitch-filtered echo, width qualifier
// =====================================================================
module us_ranger #(
    parameter integer PERIOD       = 6_000_000, // 60 ms, constant dt for PID
    parameter integer TRIG_CLKS    = 1000,      // 10 us
    parameter integer ECHO_TIMEOUT = 300_000,   // 3 ms
    parameter integer MIN_TICKS    = 4000       // reject runt echoes (<~0.3 in)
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
    // 3-sample unanimous vote: kills glitches shorter than 30 ns
    sr <= {sr[1:0], echo};
    if (&sr)       echo_f <= 1'b1;
    else if (~|sr) echo_f <= 1'b0;

    per   <= start ? 23'd0 : per + 1'b1;       // free-running period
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
            if (echo_f) begin cnt <= 0; st <= S_MEAS; end
            else if (cnt == ECHO_TIMEOUT-1) begin miss <= 1'b1; st <= S_IDLE; end
            else cnt <= cnt + 1'b1;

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
// dist_calib : ticks -> 0.01 in -> calibrated beam position (no dividers)
// =====================================================================
module dist_calib #(
    parameter [31:0] K_RAW    = 32'd28991029, // 27/4000 * 2^32 (ticks -> 0.01 in)
    parameter [15:0] RAW_OFFS = 16'd80,       // 0.80 in raw start of beam
    parameter [23:0] CAL_GAIN = 24'd76693,    // 220/188 * 2^16
    parameter [15:0] FULL     = 16'd2200      // 22.00 in
)(
    input             clk,
    input      [18:0] ticks,
    input             valid,
    output reg [15:0] dist   = 0,
    output reg        dist_v = 0
);

reg        v1  = 0;
reg [15:0] raw = 0;

wire [47:0] p0  = ticks * K_RAW + 48'h0000_8000_0000;
wire [15:0] rel = (raw > RAW_OFFS) ? (raw - RAW_OFFS) : 16'd0;
wire [39:0] p1  = rel * CAL_GAIN + 40'h00_0000_8000;
wire [23:0] c   = p1[39:16];

always @(posedge clk) begin
    v1     <= valid;
    dist_v <= v1;
    if (valid) raw <= p0[47:32];
    if (v1)    dist <= (c > FULL) ? FULL : c[15:0];
end

endmodule


// =====================================================================
// meas_filter : median-3 -> outlier gate -> alpha-beta (position+velocity)
// =====================================================================
module meas_filter #(
    parameter integer ALPHA_SH = 1,   // alpha = 1/2
    parameter integer BETA_SH  = 3,   // beta  = 1/8
    parameter integer GATE     = 400, // 4.00 in max jump per sample
    parameter integer MAX_REJ  = 3,   // consecutive rejects before re-acquire
    parameter integer MAX_MISS = 8    // consecutive misses before fault
)(
    input                    clk,
    input                    z_valid,
    input      [15:0]        z,
    input                    miss,
    output reg signed [23:0] x_q4 = 0,
    output reg signed [23:0] v_q4 = 0,
    output reg               upd   = 0,
    output reg               fault = 0
);

localparam signed [23:0] X_MAX  = 24'sd35200;   // 2200 * 16
localparam signed [23:0] GATE_Q = GATE * 16;

reg [15:0] m1 = 0, m2 = 0;
reg        primed = 0;
reg [3:0]  rej = 0, mis = 0;

function [15:0] med3;
    input [15:0] a, b, c;
    reg   [15:0] lo, hi;
    begin
        lo = (a < b) ? a : b;
        hi = (a < b) ? b : a;
        med3 = (c < lo) ? lo : (c > hi) ? hi : c;   // clamp c into [lo,hi]
    end
endfunction

function signed [23:0] clampx;
    input signed [23:0] a;
    begin
        clampx = (a < 0) ? 24'sd0 : (a > X_MAX) ? X_MAX : a;
    end
endfunction

wire [15:0]        med    = med3(z, m1, m2);
wire signed [23:0] zq     = $signed({8'd0, med}) <<< 4;
wire signed [23:0] zq_raw = $signed({8'd0, z})   <<< 4;
wire signed [23:0] xp     = x_q4 + v_q4;            // predict
wire signed [23:0] r      = zq - xp;                // residual
wire signed [23:0] r_abs  = r[23] ? -r : r;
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
            if (!gate_bad) begin                    // normal alpha-beta
                x_q4 <= clampx(xp + (r >>> ALPHA_SH));
                v_q4 <= v_q4 + (r >>> BETA_SH);
                rej  <= 0;
            end else if (rej < MAX_REJ) begin       // outlier: coast
                x_q4 <= clampx(xp);
                v_q4 <= v_q4 - (v_q4 >>> 2);
                rej  <= rej + 1'b1;
            end else begin                          // persistent: snap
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
// BallBeamPID : soft deadband, D on measurement, conditional integral,
// slew limit, bumpless manual->auto
// =====================================================================
module BallBeamPID #(
    parameter integer KP        = 10,
    parameter integer KI        = 0,
    parameter integer KD        = 10,
    parameter integer SERVO_DIR = 1,       // -1 if servo moves wrong way
    parameter integer LEVEL_TRIM = 0,      // shifts the "level beam" pulse (10 ns clk)
    parameter integer DEADBAND  = 10,      // 0.10 in
    parameter integer GSH       = 4,       // output >>> GSH
    parameter integer SLEW      = 20000,   // max pulse change per update
    parameter integer I_LIMIT   = 20000
)(
    input                     clk,
    input                     en,          // auto mode
    input                     upd,
    input                     fault,
    input  signed [23:0]      x_q4,
    input  signed [23:0]      v_q4,
    input  signed [15:0]      sp_c,
    input  [20:0]             manual_pulse,
    output reg [20:0]         servo_pulse = 21'd150000
);

localparam signed [31:0] CENTER = 32'sd150000 + LEVEL_TRIM;
localparam signed [31:0] PMIN   = 32'sd120000;
localparam signed [31:0] PMAX   = 32'sd180000;
localparam signed [31:0] DB_Q4  = DEADBAND * 16;

reg signed [31:0] integ = 0;

wire signed [31:0] e   = ($signed({{8{sp_c[15]}}, sp_c}) <<< 4) - x_q4;
wire signed [31:0] v32 = v_q4;

// soft deadband: continuous at the edges (no derivative kick)
wire signed [31:0] e_db = (e >  DB_Q4) ? (e - DB_Q4) :
                          (e < -DB_Q4) ? (e + DB_Q4) : 32'sd0;

wire signed [31:0] isum  = integ + e_db;
wire signed [31:0] inext = (isum >  I_LIMIT) ?  I_LIMIT :
                           (isum < -I_LIMIT) ? -I_LIMIT : isum;

// D on measurement: d(err)/dt = -v
wire signed [31:0] corr = (KP * e_db + KI * inext - KD * v32) >>> GSH;
wire signed [31:0] cand = CENTER + SERVO_DIR * corr;
wire sat = (cand < PMIN) || (cand > PMAX);

wire signed [31:0] tgt = fault ? CENTER :
                         (cand < PMIN) ? PMIN :
                         (cand > PMAX) ? PMAX : cand;

wire signed [31:0] cur = $signed({11'd0, servo_pulse});
wire signed [31:0] dlt = tgt - cur;

always @(posedge clk) begin
    if (!en) begin
        servo_pulse <= manual_pulse;           // track manual -> bumpless handoff
        integ <= 0;
    end
    else if (upd) begin
        if (fault)      integ <= 0;
        else if (!sat)  integ <= inext;        // anti-windup: freeze when saturated

        if (dlt > SLEW)       servo_pulse <= servo_pulse + SLEW;
        else if (dlt < -SLEW) servo_pulse <= servo_pulse - SLEW;
        else                  servo_pulse <= tgt[20:0];
    end
end

endmodule


// =====================================================================
// SSEG : sequential double-dabble BCD, leading-zero blank, fault digit
// =====================================================================
module SSEG(
    input            clk100,
    input      [9:0] dist_t,
    input      [9:0] err_t,
    input            err_neg,
    input            auto_mode,
    input            fault,
    output reg [7:0] seg,
    output reg [7:0] disp
);

reg [15:0] RefreshCount = 0;
always @(posedge clk100) RefreshCount <= RefreshCount + 1'b1;
wire [2:0] Location = RefreshCount[15:13];

function [21:0] dab;                           // add-3-if->=5, then shift
    input [21:0] s;
    reg   [21:0] t;
    begin
        t = s;
        if (t[21:18] >= 5) t[21:18] = t[21:18] + 4'd3;
        if (t[17:14] >= 5) t[17:14] = t[17:14] + 4'd3;
        if (t[13:10] >= 5) t[13:10] = t[13:10] + 4'd3;
        dab = t << 1;
    end
endfunction

reg [3:0]  bc = 0;
reg [21:0] sd = 0, se = 0;
reg [11:0] bcd_d = 0, bcd_e = 0;

always @(posedge clk100) begin
    if (bc == 0) begin
        sd <= {12'd0, dist_t}; se <= {12'd0, err_t}; bc <= 4'd1;
    end else if (bc <= 4'd10) begin
        sd <= dab(sd); se <= dab(se); bc <= bc + 1'b1;
    end else begin
        bcd_d <= sd[21:10]; bcd_e <= se[21:10]; bc <= 4'd0;
    end
end

reg [3:0] Digit;
reg       DecimalPoint;

always @(*) begin
    Digit = 4'hF;
    DecimalPoint = 1'b1;
    case (Location)
        3'd0: Digit = fault ? 4'hE : (auto_mode ? 4'hA : 4'hD);
        3'd1: Digit = bcd_e[3:0];
        3'd2: begin Digit = bcd_e[7:4]; DecimalPoint = 1'b0; end
        3'd3: Digit = (bcd_e[11:8] == 0) ? 4'hF : bcd_e[11:8];
        3'd4: Digit = err_neg ? 4'hB : 4'hF;
        3'd5: Digit = bcd_d[3:0];
        3'd6: begin Digit = bcd_d[7:4]; DecimalPoint = 1'b0; end
        3'd7: Digit = (bcd_d[11:8] == 0) ? 4'hF : bcd_d[11:8];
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
        4'hE: SegPattern = 7'b0000110;   // E (sensor fault)
        default: SegPattern = 7'b1111111;
    endcase
end

always @(*) begin
    disp = ~(8'b00000001 << Location);
    seg[6:0] = SegPattern;
    seg[7]   = DecimalPoint;
end

endmodule