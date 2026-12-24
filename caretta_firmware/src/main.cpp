#include <Arduino.h>
#include <ESP32Encoder.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

// Caretta motor board: two TT gear motors on one L298N, Hall encoders, INA219 on the battery
// line, serial link to the Pi.
// Protocol (one line per message, see docs/serial_protocol.md):
//   PC -> ESP32: v <left> <right>   wheel speed targets, rad/s, forward = +
//                o <left> <right>   open loop duty in %, forward = + (tests only)
//                s                  stop (brake)
//                z                  zero the encoder counts
//                p                  raw encoder pin levels (wiring check)
//   ESP32 -> PC: e <left> <right>   encoder counts, forward = +, every 20 ms
//                b <volts> <mA>     battery voltage and current drawn, every 100 ms
//                ready / ok / err / timeout lines (ignored by caretta_hardware)

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t CONTROL_PERIOD_US = 5000;   // 200 Hz speed loop
constexpr float DT = CONTROL_PERIOD_US / 1e6f;
constexpr uint32_t ENC_REPORT_MS = 20;         // 50 Hz encoder report
constexpr uint32_t CMD_TIMEOUT_MS = 500;       // same as cmd_vel_timeout in caretta_controllers.yaml
constexpr float MAX_WHEEL_RAD_S = 36.0f;       // max_wheel_speed in caretta.urdf.xacro

constexpr uint32_t PWM_FREQ_HZ = 1000;         // the feedforward curves were measured at 1 kHz
constexpr uint8_t PWM_BITS = 10;
constexpr uint32_t PWM_MAX = (1 << PWM_BITS) - 1;

// Speed control: feedforward from the measured steady-state curve plus a PI on the speed
// error, in volts (duty = volts / SUPPLY_V). The curves were measured at 12 V; there is no
// battery measurement on this board, so 12 V is assumed.
constexpr float SUPPLY_V = 12.0f;
constexpr float TAU_REF_S = 0.100f;            // the reference follows the target with this time constant
constexpr size_t SPEED_TAPS = 4;               // speed = count change over 4 ticks (20 ms)
// Breakaway: while a wheel is stuck the PI is off and a kick, starting at the motor's start
// threshold, rises until it moves. Without it the integral builds up during the stall and the
// wheel lurches once free. With hysteresis, because the speed estimate jumps in ~1.2 RPM steps.
constexpr float STILL_RPM = 8.0f;              // slower than this the wheel is not turning
constexpr uint32_t STILL_MS = 40;              // not turning this long while it should: stuck again
constexpr float FREE_RPM = 30.0f;              // free once faster than this (or half the target)
constexpr float KICK_RATE = 40.0f;             // % per second added while still stuck
constexpr float KICK_MAX = 60.0f;              // %
constexpr uint32_t DEBUG_REPORT_MS = 100;      // 'd' line rate
constexpr float RAD_S_TO_RPM = 60.0f / (2.0f * PI);

// INA219 (CJMCU-219, 0.1 ohm shunt) between the main switch and the power module, so it sees
// everything the battery delivers past the switch: the motors, and the Pi when it runs from the
// power module's 5 V. VIN+ on the battery side.
constexpr int I2C_SDA = 26;
constexpr int I2C_SCL = 27;
constexpr uint8_t INA219_ADDR = 0x40;          // A0 / A1 open
constexpr uint32_t I2C_FREQ_HZ = 400000;       // a battery read takes ~0.3 ms at 400 kHz
constexpr uint16_t I2C_TIMEOUT_MS = 2;         // a stuck bus must not stall the speed loop
constexpr uint32_t BATTERY_REPORT_MS = 100;    // 10 Hz 'b' line
constexpr uint32_t INA_RETRY_MS = 2000;        // not found: look again this often
// Config register: 32 V range, /8 gain (+-320 mV = +-3.2 A), shunt and bus each averaged over
// 64 conversions (34 ms each, 68 ms per pair, so every 100 ms read is a fresh mean), continuous.
// One 0.5 ms sample lands anywhere in the 1 kHz motor PWM period and jumps between 150 and
// 500 mA at 30 % duty; the mean is steady. The library's calibration writes 1 sample, so this
// goes on top of it.
constexpr uint8_t INA219_REG_CONFIG_ADDR = 0x00;
constexpr uint16_t INA219_CONFIG_AVG64 =
    (1 << 13) |     // BRNG: 32 V
    (0b11 << 11) |  // PG: /8, +-320 mV
    (0b1110 << 7) | // BADC: 64 samples
    (0b1110 << 3) | // SADC: 64 samples
    0b111;          // MODE: shunt and bus, continuous

struct FfPoint {
  float rpm;
  float duty;   // % that holds this speed in steady state (12 V); the 0 RPM point is the stop threshold
};

// Measured on these TT motors (wheels in the air, 12 V), ESP32_Advanced_Motor_Controller profiles
constexpr FfPoint M1_FF_PLUS[] = {
  {0, 6.5}, {25.1, 7}, {44.0, 8}, {60.5, 9}, {81.6, 11}, {93.3, 13}, {110.8, 16}, {126.7, 19},
  {142.6, 22}, {159.0, 25}, {184.5, 30}, {235.5, 40}, {286.9, 50}, {331.4, 60}, {408.2, 80}, {452.1, 100}};
constexpr FfPoint M1_FF_MINUS[] = {
  {0, 5.5}, {22.2, 7}, {39.8, 8}, {56.5, 9}, {78.9, 11}, {91.8, 13}, {109.1, 16}, {124.9, 19},
  {141.2, 22}, {157.3, 25}, {183.0, 30}, {235.9, 40}, {282.2, 50}, {321.9, 60}, {408.2, 80}, {433.4, 100}};
constexpr FfPoint M2_FF_PLUS[] = {
  {0, 6.5}, {19.7, 7}, {37.9, 8}, {55.9, 9}, {78.4, 11}, {91.4, 13}, {108.7, 16}, {124.5, 19},
  {140.5, 22}, {156.7, 25}, {183.0, 30}, {232.6, 40}, {280.5, 50}, {323.3, 60}, {390.3, 80}, {439.4, 100}};
constexpr FfPoint M2_FF_MINUS[] = {
  {0, 6.5}, {20.0, 7}, {37.8, 8}, {55.3, 9}, {77.6, 11}, {91.2, 13}, {108.3, 16}, {123.5, 19},
  {140.0, 22}, {156.3, 25}, {182.6, 30}, {235.2, 40}, {288.1, 50}, {339.6, 60}, {430.4, 80}, {489.4, 100}};

struct Motor {
  // pins; the enables (4, 16) stay quiet during boot. GPIO 0, 2 and 15 are strapping pins that
  // can toggle while the chip starts, so they only carry IN lines (ENA LOW, motor stays off)
  int ena, in1, in2, encA, encB;
  uint8_t ch1, ch2;     // LEDC channels for in1 / in2
  // Two signs, so a reversed motor and a reversed encoder are fixed independently:
  // driveSign: +1 if + duty turns the wheel forward, -1 if it turns it backward
  // encSign:   +1 if the raw count goes up when the wheel turns forward, -1 if it goes down
  int8_t driveSign;
  int8_t encSign;
  float cpr;            // counts per wheel turn
  float kp, ki, ka;     // V per RPM, V per RPM*s, V per RPM/s
  float kickPlus, kickMinus;   // % start thresholds: least duty that gets a standing wheel moving
  const FfPoint* ffPlus;
  size_t ffPlusN;
  const FfPoint* ffMinus;
  size_t ffMinusN;
};

// 0: left wheel (motor 1, L298N channel A), 1: right wheel (motor 2, channel B)
Motor motors[2] = {
  {4, 2, 15, 19, 18, 0, 1, +1, -1, 2548.0f, 0.04007f, 0.4229f, 0.00219f, 7.6f, 11.2f,
   M1_FF_PLUS, sizeof(M1_FF_PLUS) / sizeof(FfPoint), M1_FF_MINUS, sizeof(M1_FF_MINUS) / sizeof(FfPoint)},
  // driveSign checked on the robot: + duty turns the wheel forward
  {16, 17, 0, 32, 33, 2, 3, -1, -1, 2526.2f, 0.04084f, 0.4244f, 0.00221f, 8.0f, 9.2f,
   M2_FF_PLUS, sizeof(M2_FF_PLUS) / sizeof(FfPoint), M2_FF_MINUS, sizeof(M2_FF_MINUS) / sizeof(FfPoint)},
};

enum class Mode : uint8_t { Coast, Brake, Speed, OpenLoop };

struct MotorState {
  float targetRpm = 0;    // motor frame (+ = + duty), like everything in here
  float openDuty = 0;     // motor frame, open loop
  float refRpm = 0;
  float integralV = 0;
  float speedRpm = 0;
  bool stuck = true;
  float kickDuty = 0;     // % while stuck, 0 once moving
  uint32_t stillMs = 0;   // how long it has not turned the target's way
  float duty = 0;         // last applied duty, motor frame, for the 'd' report
  int64_t history[SPEED_TAPS + 1] = {};
};

ESP32Encoder encoders[2];
MotorState state[2];
Mode mode = Mode::Coast;   // at boot the motors coast until the first command
uint32_t lastCmdMs = 0;
bool debugReport = false;  // 'd' toggles a 10 Hz line with target, speed and duty

Adafruit_INA219 ina219(INA219_ADDR);
bool inaOk = false;        // INA219 answered; motor control runs without it either way

// ---------- motor output ----------

// duty in % (-100..100) in the motor frame. ENA HIGH with both inputs low brakes the motor
// (the L298N shorts it through the low side); ENA LOW lets it coast.
void applyDuty(size_t i, float duty, bool enable) {
  const Motor& m = motors[i];
  uint32_t pwm = (uint32_t)(fminf(fabsf(duty), 100.0f) / 100.0f * PWM_MAX + 0.5f);
  ledcWrite(m.ch1, duty > 0 ? pwm : 0);
  ledcWrite(m.ch2, duty < 0 ? pwm : 0);
  digitalWrite(m.ena, enable ? HIGH : LOW);
}

// Duty (%) that holds rpm (>= 0) in steady state, linear between the measured points
float interpolate(const FfPoint* p, size_t n, float rpm) {
  if (rpm >= p[n - 1].rpm) return p[n - 1].duty;
  for (size_t k = 1; k < n; k++) {
    if (rpm <= p[k].rpm) {
      float f = (rpm - p[k - 1].rpm) / (p[k].rpm - p[k - 1].rpm);
      return p[k - 1].duty + f * (p[k].duty - p[k - 1].duty);
    }
  }
  return p[n - 1].duty;
}

float feedforwardDuty(const Motor& m, float rpm) {
  if (rpm > 0) return interpolate(m.ffPlus, m.ffPlusN, rpm);
  if (rpm < 0) return -interpolate(m.ffMinus, m.ffMinusN, -rpm);
  return 0;
}

// One 200 Hz step of the speed loop; returns the duty (%) in the motor frame
float speedControl(const Motor& m, MotorState& s) {
  if (s.targetRpm == 0) {
    s.refRpm = 0;
    s.integralV = 0;
    s.kickDuty = 0;
    s.stuck = true;
    s.stillMs = 0;
    return 0;   // braked by the caller
  }
  // the reference approaches the target smoothly; feedforward drives the motor along it
  float refRate = (s.targetRpm - s.refRpm) / TAU_REF_S;   // RPM/s
  s.refRpm += refRate * DT;
  float ffV = feedforwardDuty(m, s.refRpm) / 100.0f * SUPPLY_V + m.ka * refRate;

  // Stuck or free? Free once clearly turning the target's way, stuck again after STILL_MS
  // without turning
  float along = s.targetRpm > 0 ? s.speedRpm : -s.speedRpm;
  float freeLimit = fminf(FREE_RPM, fabsf(s.targetRpm) / 2);
  s.stillMs = along < STILL_RPM ? s.stillMs + CONTROL_PERIOD_US / 1000 : 0;
  if (s.stuck && along >= freeLimit) {
    s.stuck = false;
    // bumpless: the PI starts from the duty that got the wheel moving, so it does not drop
    // back to the wheels-in-the-air feedforward and stall again (turning in place on the floor)
    s.integralV = s.duty / 100.0f * SUPPLY_V - ffV;
  }
  else if (!s.stuck && s.stillMs >= STILL_MS) s.stuck = true;

  if (s.stuck) {
    // hold the reference at the wheel, keep the integral empty, push harder until it moves
    float start = s.targetRpm > 0 ? m.kickPlus : m.kickMinus;
    s.kickDuty = s.kickDuty == 0 ? start : fminf(s.kickDuty + KICK_RATE * DT, KICK_MAX);
    s.refRpm = s.speedRpm;
    s.integralV = 0;
    float ffDuty = ffV / SUPPLY_V * 100.0f;
    return s.targetRpm > 0 ? fmaxf(ffDuty, s.kickDuty) : fminf(ffDuty, -s.kickDuty);
  }
  s.kickDuty = 0;

  // PI on the gap between the reference and the measured speed, with clamping anti-windup
  float error = s.refRpm - s.speedRpm;
  float candidate = s.integralV + m.ki * error * DT;
  float u = ffV + m.kp * error + candidate;
  bool saturated = fabsf(u) > SUPPLY_V;
  if (!saturated || (u > 0) != (error > 0)) s.integralV = candidate;
  u = constrain(ffV + m.kp * error + s.integralV, -SUPPLY_V, SUPPLY_V);
  return u / SUPPLY_V * 100.0f;
}

// Counts every tick; speed in RPM (motor frame) from the change over SPEED_TAPS ticks
void readEncoders() {
  static size_t head = 0;
  head = (head + 1) % (SPEED_TAPS + 1);
  size_t oldest = (head + 1) % (SPEED_TAPS + 1);
  constexpr float windowS = SPEED_TAPS * DT;
  for (size_t i = 0; i < 2; i++) {
    // count in the motor frame: + when + duty turns the wheel, whatever the wiring
    int64_t c = motors[i].driveSign * motors[i].encSign * encoders[i].getCount();
    state[i].history[head] = c;
    state[i].speedRpm = (c - state[i].history[oldest]) / windowS * 60.0f / motors[i].cpr;
  }
}

void controlTick() {
  readEncoders();
  for (size_t i = 0; i < 2; i++) {
    switch (mode) {
      case Mode::Coast:
        state[i].duty = 0;
        applyDuty(i, 0, false);
        break;
      case Mode::Brake:
        state[i].duty = 0;
        applyDuty(i, 0, true);
        break;
      case Mode::OpenLoop:
        state[i].duty = state[i].openDuty;
        applyDuty(i, state[i].openDuty, true);
        break;
      case Mode::Speed: {
        float duty = speedControl(motors[i], state[i]);
        state[i].duty = duty;
        applyDuty(i, duty, true);   // duty 0 with ENA high: a wheel told 0 is held braked
        break;
      }
    }
  }
}

// ---------- battery ----------

// Does anything answer at the INA219 address? A cheap check before every read, so a loose
// cable shows up as "lost" instead of a stream of bogus values.
bool inaPresent() {
  Wire.beginTransmission(INA219_ADDR);
  return Wire.endTransmission() == 0;
}

bool inaWriteConfig(uint16_t value) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(INA219_REG_CONFIG_ADDR);
  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)(value & 0xFF));
  return Wire.endTransmission() == 0;
}

// Config register, or -1 if the read failed
int32_t inaReadConfig() {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(INA219_REG_CONFIG_ADDR);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(INA219_ADDR, (uint8_t)2) != 2) return -1;
  uint16_t hi = Wire.read();
  return (hi << 8) | Wire.read();
}

// Finds the INA219 (again, after a dropout) and sends a 'b' line every BATTERY_REPORT_MS.
void serviceBattery(uint32_t now) {
  static bool started = false;      // ina219.begin() done once; it allocates, so not again
  static bool warned = false;       // "not found" said once
  static uint32_t lastTryMs = 0;
  static uint32_t lastReportMs = 0;

  if (!inaOk) {
    if (lastTryMs != 0 && now - lastTryMs < INA_RETRY_MS) return;
    lastTryMs = now == 0 ? 1 : now;
    if (inaPresent()) {
      if (!started) started = ina219.begin(&Wire);   // also writes the 32 V / 2 A calibration
      else ina219.setCalibration_32V_2A();           // it lost it with its power
      inaOk = started && inaWriteConfig(INA219_CONFIG_AVG64);
    }
    if (inaOk) {
      Serial.println("ok ina219");
      warned = false;
    } else if (!warned) {
      Serial.printf("err: ina219 not found at 0x%02X (SDA %d, SCL %d), retrying\n", INA219_ADDR, I2C_SDA, I2C_SCL);
      warned = true;
    }
    return;
  }

  if (now - lastReportMs < BATTERY_REPORT_MS) return;
  lastReportMs = now;
  // The config read doubles as the presence check. A power glitch resets the INA219 to its
  // single-sample default without it ever going missing: put the averaging back.
  int32_t config = inaReadConfig();
  if (config < 0) {
    inaOk = false;
    Serial.println("err: ina219 lost");
    return;
  }
  if (config != INA219_CONFIG_AVG64) {
    inaWriteConfig(INA219_CONFIG_AVG64);
    Serial.printf("ok ina219 config restored (was 0x%04X)\n", (unsigned)config);
  }
  // Bus voltage is read on VIN- (load side); adding the shunt drop gives the battery side
  float volts = ina219.getBusVoltage_V() + ina219.getShuntVoltage_mV() / 1000.0f;
  float mA = ina219.getCurrent_mA();   // + = drawn from the battery
  Serial.printf("b %.3f %.1f\n", volts, mA);
}

// ---------- commands ----------

void resetControl() {
  for (MotorState& s : state) {
    s.refRpm = s.speedRpm;   // follow on from where the wheel is
    s.integralV = 0;
    s.kickDuty = 0;
    s.stuck = true;
    s.stillMs = 0;
  }
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "s" || line == "stop") {
    mode = Mode::Brake;
    Serial.println("ok stop");
    return;
  }
  if (line == "z" || line == "zero") {
    encoders[0].clearCount();
    encoders[1].clearCount();
    for (MotorState& s : state) {
      for (int64_t& h : s.history) h = 0;
    }
    Serial.println("ok zero");
    return;
  }
  // Debug: 10 Hz line "d <target> <speed> <duty> <stuck>" per wheel (RPM, %, wheel frame)
  if (line == "d") {
    debugReport = !debugReport;
    Serial.printf("ok debug %d\n", debugReport ? 1 : 0);
    return;
  }
  // Debug: raw level of the encoder pins, to check the wiring without the counter
  if (line == "p" || line == "pins") {
    Serial.printf("pins m1 A%d=%d B%d=%d | m2 A%d=%d B%d=%d\n",
                  motors[0].encA, digitalRead(motors[0].encA), motors[0].encB, digitalRead(motors[0].encB),
                  motors[1].encA, digitalRead(motors[1].encA), motors[1].encB, digitalRead(motors[1].encB));
    return;
  }

  char cmd = line[0];
  float left = 0, right = 0;
  if ((cmd == 'v' || cmd == 'o') && sscanf(line.c_str() + 1, "%f %f", &left, &right) == 2) {
    float wheel[2] = {left, right};
    if (cmd == 'v') {
      // wheel speed in rad/s (forward = +) -> RPM in the motor frame
      if (mode != Mode::Speed) resetControl();
      for (size_t i = 0; i < 2; i++) {
        float w = constrain(wheel[i], -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
        float target = motors[i].driveSign * w * RAD_S_TO_RPM;
        if ((target > 0) != (state[i].targetRpm > 0)) state[i].integralV = 0;   // friction flips with direction
        state[i].targetRpm = target;
      }
      mode = Mode::Speed;   // no reply: this comes 100 times a second from ros2_control
    } else {
      for (size_t i = 0; i < 2; i++) state[i].openDuty = motors[i].driveSign * constrain(wheel[i], -100.0f, 100.0f);
      mode = Mode::OpenLoop;
      Serial.printf("ok o %.1f %.1f\n", left, right);
    }
    lastCmdMs = millis();
    return;
  }
  Serial.printf("err: unknown command (%s)\n", line.c_str());
}

// ---------- setup / loop ----------

void setup() {
  Serial.begin(SERIAL_BAUD);
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  for (size_t i = 0; i < 2; i++) {
    const Motor& m = motors[i];
    pinMode(m.ena, OUTPUT);
    digitalWrite(m.ena, LOW);   // coast until the first command
    // Arduino core 2.x (espressif32@6.9.0): set up a channel, then attach the pin to it
    ledcSetup(m.ch1, PWM_FREQ_HZ, PWM_BITS);
    ledcSetup(m.ch2, PWM_FREQ_HZ, PWM_BITS);
    ledcAttachPin(m.in1, m.ch1);
    ledcAttachPin(m.in2, m.ch2);
    ledcWrite(m.ch1, 0);
    ledcWrite(m.ch2, 0);
    encoders[i].attachFullQuad(m.encA, m.encB);   // counted by the PCNT hardware
    encoders[i].setFilter(250);                   // ignore glitches shorter than ~3 us
    encoders[i].clearCount();
  }
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  Serial.println("ready: v <left> <right> (rad/s), o <left> <right> (%), s (stop), z (zero), p (pins), d (debug)");
}

void loop() {
  // Collect characters until end of line, so slow typing in a terminal works too
  static String rx;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      handleLine(rx);
      rx = "";
    } else if (rx.length() < 64) {   // drop overlong garbage instead of growing forever
      rx += c;
    }
  }

  // No command for a while (ROS stopped, cable out): brake
  uint32_t now = millis();
  if ((mode == Mode::Speed || mode == Mode::OpenLoop) && now - lastCmdMs >= CMD_TIMEOUT_MS) {
    mode = Mode::Brake;
    Serial.println("timeout: braking");
  }

  // Fixed 200 Hz control tick; the next one is due a period after the previous was due
  static uint32_t nextTickUs = 0;
  uint32_t t = micros();
  if ((int32_t)(t - nextTickUs) >= 0) {
    if ((int32_t)(t - nextTickUs) > (int32_t)CONTROL_PERIOD_US) nextTickUs = t;   // fell behind: resync
    nextTickUs += CONTROL_PERIOD_US;
    controlTick();
  }

  static uint32_t lastDebugMs = 0;
  if (debugReport && now - lastDebugMs >= DEBUG_REPORT_MS) {
    lastDebugMs = now;
    Serial.printf("d L %.0f %.0f %.1f %d | R %.0f %.0f %.1f %d\n",
                  motors[0].driveSign * state[0].targetRpm, motors[0].driveSign * state[0].speedRpm,
                  motors[0].driveSign * state[0].duty, state[0].stuck ? 1 : 0,
                  motors[1].driveSign * state[1].targetRpm, motors[1].driveSign * state[1].speedRpm,
                  motors[1].driveSign * state[1].duty, state[1].stuck ? 1 : 0);
  }

  serviceBattery(now);

  static uint32_t lastReportMs = 0;
  if (now - lastReportMs >= ENC_REPORT_MS) {
    lastReportMs = now;
    long long l = motors[0].encSign * encoders[0].getCount();   // wheel frame: forward = +
    long long r = motors[1].encSign * encoders[1].getCount();
    Serial.printf("e %lld %lld\n", l, r);
  }
}
