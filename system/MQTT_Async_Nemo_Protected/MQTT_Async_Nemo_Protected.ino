// MQTT_Async_Nemo_Protected
// Based on Aetherius/MQTT_Async_Nemo_Ryad_3_copy_20260921132448 + ESC protections:
//  - slew-rate limit, reversal guard (ramp to neutral + pause), deadband, amplitude limit
//  - correct angle wrapping in states 0, 1 and 2
//  - anti-windup on all integrals, filtered derivative without kick after resetval()
//  - speedadjust clamped to [0, level] in state 2
//  - state 2: outer position loop recomputed only when a new (x, y) camera position arrives,
//    with dt = time between positions; robot stops translating if positions stop (> 1 s)
//  - outlier rejection on camera positions (impossible jumps ignored, re-lock after 5 in a row)
//    tune with <name>/max_speed (camera px/s, default 150); counter published on <name>/pos_rejected
// New MQTT topics: <name>/max_cmd (0..90, default 70), <name>/slew_rate (units/s, default 200)
//  - <name>/desired_pos = "x,y": position target in one message, for a target that moves (formation).
//    Unlike desired_x_pos / desired_y_pos it does not reset the controllers, unless the target jumps
//    by more than <name>/target_jump (camera px, default 30): then it is a new goal, reset as before.
// ESC output: 16-bit PWM (0.3 us steps) instead of ESP32Servo (10 bits, 19.5 us steps: write(90) sent
// 1484 us, and the bidirectional ESCs twitched at STOP). Per-motor trim (us) corrects each ESC's
// own neutral: the dashboard sends it in the Init message, from config.json ("trim": [t1, t2, t3]).
// Every safety parameter is tunable live over MQTT (see onMqttMessage). Values are not saved:
// the defaults below come back at every reboot.

#include <WiFi.h>
#include <AsyncMqttClient.h>
#include <Ticker.h>
#include <ArduinoOTA.h>

#include <Wire.h>
#include <LSM303.h>

#include "secrets.h"   // ssid, password, mqtt_server (copy secrets.example.h to create it)
const int mqttPort = 1883;

// DEFAULT IDENTITY: Will be overwritten by the Dashboard on boot
String robotName = "Unassigned"; 

// ESC output, servo-angle convention: 0..180, 90 = neutral.
// Pulse = 1500 us + trim + (angle - 90) * 1000/180, limited to 1000..2000 us.
// trim (us) shifts the whole command onto the ESC's real neutral, measured as the middle of the
// motor's deadband. It comes from the dashboard (Init message); 0 until the robot is initialized.
// Core ESP32 2.0.x (ledcSetup / ledcAttachPin).
const float TRIM_MAX_US = 100;   // a larger trim is refused: more likely a config error than a real ESC

class EscPwm {
  int channel;
  volatile float trim_us = 0;

  uint32_t angleToDuty(float angle) {
    if (isnan(angle)) angle = 90;  // invalid computation: neutral
    angle = constrain(angle, 0.0f, 180.0f);
    float us = constrain(1500.0f + trim_us + (angle - 90.0f) * 1000.0f / 180.0f, 1000.0f, 2000.0f);
    return (uint32_t)(us * 65536.0f / 20000.0f);
  }

public:
  explicit EscPwm(int ch) : channel(ch) {}

  void attach(int pin) {
    ledcSetup(channel, 50, 16);
    write(90);  // neutral ready before the pin is driven
    ledcAttachPin(pin, channel);
  }

  void write(float angle) { ledcWrite(channel, angleToDuty(angle)); }
  void setTrim(float us) { trim_us = constrain(us, -TRIM_MAX_US, TRIM_MAX_US); }
  float getTrim() { return trim_us; }
};

EscPwm Moteur1(0);
EscPwm Moteur2(1);
EscPwm Moteur3(2);

LSM303 compass;

float pi = 3.141592;

// DEFAULT CALIBRATION: Will be overwritten by the Dashboard on boot
float x_offset = 0, y_offset = 0;
float x_scale = 1, y_scale = 1;

// AUTO-CALIBRATION (state 4): robot spins in place and records raw min/max
unsigned long CALIB_DURATION_MS = 20000;   // overridable via <name>/calib_duration (seconds)
float CALIB_SPIN = 7;                      // PWM offset from neutral 90, overridable via <name>/calib_spin
const unsigned long CALIB_SETTLE_MS = 1500; // ignore samples while spinning up
const float CALIB_MIN_SPAN = 500;
unsigned long calib_start = 0;
float mx_min, mx_max, my_min, my_max;
float calib_progress = 0;

float data = 0;
float Kp1 = 0.03, Kp2 = 0, Kp3 = 0;
float Ki1 = 0.01, Ki2 = 0;
float Kd1 = 0.01, Kd2 = 0, Kd3 = 0;

float x_pos = 0, y_pos = 0;
int state = 3;

float desired_direction = 0, desired_rotation = 0, desired_orientation = 0;
float desired_x_pos = 0, desired_y_pos = 0;

float level = 0;
float measured_orientation = 0;
float M1 = 90, M2 = 90, M3 = 90;
float F1 = 0, F2 = 0, F3 = 0;

unsigned long realtime = 0; 
float dt = 0;
float prex = -1, prey = -1;
float dir_theta = 0;
float headingerror = 0, integral = 0, previouserror = 0;
float computed_direction = 0, dir_error = 0;
float poserrorx = 0, poserrory = 0, previous_position_error = 0;
float distance = 0, speedadjust = 0, integral2 = 0, prev_dir_error = 0;

static unsigned long lastPub = 0;
// Watchdog: time of the last message from a controller (dashboard, swarm node, ROS 2 adapter), written
// from the MQTT task, read in loop(). Only commands the firmware handles, and <name>/heartbeat (sent by
// the dashboard 4 times per second), count: the robot also receives its own telemetry back (it subscribes
// to <name>/#) and the scans of the virtual lidar, which must not keep it alive when the controller is gone.
volatile unsigned long last_mqtt_rx = 0;

AsyncMqttClient mqttClient;
Ticker wifiReconnectTimer;
Ticker mqttReconnectTimer;

// =====================================================================
// ESC PROTECTION
// Every motor command goes through protectCommand() before reaching the ESC:
//   1. amplitude limit   : |command - neutral| <= MAX_CMD
//   2. deadband          : tiny commands around neutral -> neutral (no buzzing / micro-reversals)
//   3. reversal guard    : to change direction the motor must ramp down to neutral
//                          and stay there REVERSE_PAUSE_MS before spinning the other way
//   4. slew-rate limit   : command changes by at most SLEW_RATE units per second
// All four limits can be tuned live over MQTT (topics after each "->").
// NEUTRAL stays fixed: the control code writes the literal 90 in many places.
// =====================================================================
const float NEUTRAL = 90;                    // servo-angle neutral (1500 us)
float MAX_CMD = 70;                          // max offset from neutral (0..90)      -> <name>/max_cmd
float SLEW_RATE = 200;                       // max change, command units per second -> <name>/slew_rate
float DEADBAND = 3;                          // |offset| below this is treated as neutral -> <name>/deadband
unsigned long REVERSE_PAUSE_MS = 200;        // dwell time at neutral before reversing   -> <name>/reverse_pause_ms

// PID safety
float I_TERM_MAX_FORCE = 0.5;   // max integral contribution in states 0/1/2 (force units, translation term is ~1.15) -> <name>/i_term_max
float D_FILTER         = 0.2;   // low-pass on the derivative (0..1, smaller = smoother) -> <name>/d_filter

struct EscChannel {
  float out = NEUTRAL;            // command actually sent to the ESC
  int lastDir = 0;                // last non-neutral direction (+1 / -1)
  unsigned long neutralSince = 0; // when the output last reached neutral
};
EscChannel esc[3];

volatile bool pid_fresh = true;   // true right after resetval(): skip derivative on first step (no derivative kick)
float d_heading_filt = 0;

// =====================================================================
// PID TELEMETRY (for tuning, see step_test.py)
// <name>/telemetry_on = N switches it on for N seconds (0 = off, at most 600): it then stops by
// itself, so a test script that dies does not leave it running. While on, every TELEMETRY_PERIOD_MS
// the robot publishes one line on <name>/telemetry (format in the README, section "PID telemetry"):
//   1,t_ms,state,setpoint,measured,error,p,i,d,M1,M2,M3,level
// All values come from the same control step. setpoint/error/p/i/d are "nan" when no heading PID
// runs (states 3 and 4). Off by default: the usual topics and the dashboard are unchanged.
// =====================================================================
const unsigned long TELEMETRY_PERIOD_MS = 20;
volatile unsigned long telemetry_until = 0;  // millis() at which the telemetry stops (written by the MQTT task)
volatile bool telemetry_on = false;
unsigned long lastTelPub = 0;
unsigned long tel_ms = 0;                     // millis() of the control step the values below come from
float tel_setpoint = NAN, tel_error = NAN, tel_p = NAN, tel_i = NAN, tel_d = NAN;

// =====================================================================
// POSITION LOOP (state 2) - runs only when a new camera position arrives
// The dashboard publishes <name>/x_pos then <name>/y_pos for each YOLO detection.
// A complete (x, y) pair = one new sample. The outer loop (direction + speed) is
// computed on that sample with dt = time between two samples; the inner heading
// loop keeps running every 10 ms with the last dir_theta / speedadjust.
// =====================================================================
unsigned long POS_TIMEOUT_MS = 1000;       // no new position for this long -> stop translating -> <name>/pos_timeout_ms
float MIN_MOVE = 2.0;                      // min displacement (camera px) to recompute the heading of travel -> <name>/min_move
                                           // (below this, atan2 of camera noise gives a random direction)
portMUX_TYPE posMux = portMUX_INITIALIZER_UNLOCKED;   // also guards desired_x_pos / desired_y_pos
// Moving target (<name>/desired_pos): a target moving a little at each message is the same goal
// going on, so the integrals and the direction-of-travel estimate are kept. Resetting them at every
// message (as desired_x_pos / desired_y_pos do) would restart the position loop several times per
// second: the robot would stop at each new target and its direction correction would never build up.
float TARGET_JUMP = 30;                    // camera px, a larger move of the target is a new goal -> <name>/target_jump
float pending_x = 0, pending_y = 0;        // written by the MQTT task
volatile bool got_x = false;
volatile bool new_pos = false;             // a complete (x, y) pair is waiting for loop()
unsigned long last_pos_ms = 0;             // time of the last position used by the outer loop

// Outlier rejection (YOLO false positive at the other end of the pool for a frame or two):
// a new position is rejected if it implies a jump larger than JUMP_MARGIN + MAX_SPEED * dt
// from the last accepted position. After RELOCK_COUNT rejections in a row we assume the robot
// really is there (picked up and moved, tracking lost and re-acquired) and re-lock on it.
float MAX_SPEED = 150;                     // max plausible robot speed, camera px/s -> <name>/max_speed
float JUMP_MARGIN = 15;                    // tolerance for detection noise, camera px -> <name>/jump_margin
int RELOCK_COUNT = 5;                      // consecutive rejections before accepting the new position -> <name>/relock_count
int rejected_in_a_row = 0;
unsigned long total_rejected = 0;          // published on <name>/pos_rejected for diagnosis
bool have_accepted_pos = false;
unsigned long accepted_ms = 0;

// =====================================================================
// SWARM (state 5) - lidar swarm, commanded by the swarm node (swarm_node.py on the PC)
// The node sends <name>/swarm_cmd = "direction_deg,thrust": direction of travel in the robot
// frame (0 = heading, counterclockwise) and thrust 0..1. They are applied with the same mixing
// and heading hold as state 0. Without a new command for SWARM_CMD_TIMEOUT_MS, the thrust drops
// to 0 (the heading hold keeps running), so a crashed node or a lost link stops the robot quickly.
// =====================================================================
unsigned long SWARM_CMD_TIMEOUT_MS = 1500; // -> <name>/swarm_cmd_timeout_ms
portMUX_TYPE swarmMux = portMUX_INITIALIZER_UNLOCKED;
float swarm_dir_deg = 0, swarm_thrust = 0; // written by the MQTT task
volatile unsigned long swarm_cmd_ms = 0;   // time of the last swarm command
bool swarm_cmd_received = false;
bool pos_fresh = true;                     // first outer step after resetval(): no derivative
bool outer_ready = false;                  // false until the outer loop has produced a dir_theta

// Wrap an angle in degrees to [-180, 180)
float wrap180(float a) {
  a = fmod(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}

// Wrap an angle in radians to [-PI, PI)
float wrapPi(float a) {
  a = fmod(a + PI, 2 * PI);
  if (a < 0) a += 2 * PI;
  return a - PI;
}

// Anti-windup: bound the integral so that |Ki * integral| <= maxTerm
float clampIntegral(float integ, float Ki, float maxTerm) {
  if (Ki == 0) return 0;
  float lim = maxTerm / fabs(Ki);
  return constrain(integ, -lim, lim);
}

int sign3(float v, float eps) { return (v > eps) - (v < -eps); }

float protectCommand(EscChannel &ch, float target, float dt_s) {
  unsigned long now = millis();
  float cur = ch.out - NEUTRAL;
  int curDir = sign3(cur, 0.5);

  // 1. amplitude limit
  float off = constrain(target - NEUTRAL, -MAX_CMD, MAX_CMD);
  // 2. deadband
  if (fabs(off) < DEADBAND) off = 0;
  int wantDir = sign3(off, 0);

  // 3. reversal guard
  if (wantDir != 0 && curDir != 0 && wantDir != curDir) {
    off = 0;                                   // still spinning the other way: ramp down first
  } else if (wantDir != 0 && curDir == 0 && ch.lastDir != 0 && wantDir != ch.lastDir
             && now - ch.neutralSince < REVERSE_PAUSE_MS) {
    off = 0;                                   // at neutral but not long enough: wait
  }

  // 4. slew-rate limit
  float maxStep = SLEW_RATE * dt_s;
  float next = cur + constrain(off - cur, -maxStep, maxStep);

  int nextDir = sign3(next, 0.5);
  if (nextDir == 0 && curDir != 0) ch.neutralSince = now;
  if (nextDir != 0) ch.lastDir = nextDir;
  if (nextDir == 0) next = 0;

  ch.out = NEUTRAL + next;
  return ch.out;
}

void resetval() {
  integral = 0;
  integral2 = 0;
  previouserror = 0;
  prev_dir_error = 0;
  pid_fresh = true;
  pos_fresh = true;
  outer_ready = false;   // wait for the next camera position before translating again
}

// Filtered derivative of the heading error (deg/s), zero on the first step after a reset
float headingDerivative(float err, float dt_s) {
  if (pid_fresh) { d_heading_filt = 0; return 0; }
  float d = wrap180(err - previouserror) / dt_s;
  d_heading_filt += D_FILTER * (d - d_heading_filt);
  return d_heading_filt;
}

// Heading PID of states 0, 1, 2 and 5: updates the integral (with anti-windup) and returns the
// normalized force. Each term is kept for the telemetry topic.
float headingPid(float setpoint, float err) {
  integral = clampIntegral(integral + err * dt, Ki1, I_TERM_MAX_FORCE);
  tel_setpoint = setpoint;
  tel_error = err;
  tel_p = err * Kp1;
  tel_i = integral * Ki1;
  tel_d = headingDerivative(err, dt) * Kd1;
  return tel_p + tel_i + tel_d;
}

// Take the latest complete (x, y) pair from the MQTT task, if any.
// Returns true when a new position has been copied into x_pos / y_pos.
bool takeNewPosition() {
  if (!new_pos) return false;
  float nx, ny;
  portENTER_CRITICAL(&posMux);
  nx = pending_x; ny = pending_y; new_pos = false;
  portEXIT_CRITICAL(&posMux);

  unsigned long now = millis();
  if (have_accepted_pos) {
    float jump = sqrt((nx - x_pos) * (nx - x_pos) + (ny - y_pos) * (ny - y_pos));
    float allowed = JUMP_MARGIN + MAX_SPEED * (now - accepted_ms) / 1000.0f;
    if (jump > allowed) {
      rejected_in_a_row++;
      total_rejected++;
      if (rejected_in_a_row < RELOCK_COUNT) return false;   // outlier: ignore it
      // Same "outlier" several times in a row: the robot really is there -> re-lock
      Serial.println("Position re-lock after " + String(rejected_in_a_row) + " rejected samples");
      prex = -1;               // forget the direction-of-travel anchor
      outer_ready = false;     // restart the outer loop cleanly (no derivative on the jump)
      pos_fresh = true;
      integral2 = 0;
    }
  }
  rejected_in_a_row = 0;
  have_accepted_pos = true;
  accepted_ms = now;
  x_pos = nx; y_pos = ny;
  return true;
}

// Outer position loop (state 2): called once per new camera position.
// Computes dir_theta (direction to push) and speedadjust (0..level), held by the inner loop.
void updatePositionLoop() {
  unsigned long now = millis();
  bool first = pos_fresh || !outer_ready;            // no derivative on the first sample
  float dt_pos = (now - last_pos_ms) / 1000.0f;
  dt_pos = constrain(dt_pos, 0.02f, 1.0f);           // camera period, bounded
  last_pos_ms = now;

  portENTER_CRITICAL(&posMux);                       // x and y of the same target
  float tx = desired_x_pos, ty = desired_y_pos;
  portEXIT_CRITICAL(&posMux);
  poserrorx = tx - x_pos;
  poserrory = ty - y_pos;
  float target_bearing = -atan2(poserrory, poserrorx);

  // Direction of travel, measured between positions at least MIN_MOVE apart.
  // prex/prey = anchor of that measurement (-1 = no anchor yet).
  bool have_dir = false;
  if (prex == -1) {
    prex = x_pos; prey = y_pos;
  } else {
    float mx = x_pos - prex, my = y_pos - prey;
    if (sqrt(mx * mx + my * my) >= MIN_MOVE) {
      computed_direction = -atan2(my, mx);
      prex = x_pos; prey = y_pos;
      have_dir = true;
    }
  }

  if (have_dir) {
    dir_error = wrapPi(target_bearing - computed_direction);
    integral2 = clampIntegral(integral2 + dir_error * dt_pos, Ki2, PI / 2);  // integral correction <= 90 deg
    float d_dir = first ? 0 : wrapPi(dir_error - prev_dir_error) / dt_pos;
    dir_theta = target_bearing + dir_error * Kp2 + integral2 * Ki2 + d_dir * Kd2;
    prev_dir_error = dir_error;
  } else if (first) {
    dir_theta = target_bearing;   // not moving yet: head straight for the target
  }                               // else: barely moved, keep previous dir_theta

  distance = sqrt(poserrorx * poserrorx + poserrory * poserrory);
  float d_dist = first ? 0 : (distance - previous_position_error) / dt_pos;
  float s = d_dist * Kd3 + distance * Kp3;
  speedadjust = (s < 1) ? level * s : level;
  // A negative speedadjust used to flip every motor at once (full reversal) -> keep it in [0, level]
  speedadjust = constrain(speedadjust, 0.0f, level);
  previous_position_error = distance;

  pos_fresh = false;
  outer_ready = true;
}

void startCalibration() {
  calib_start = millis();
  calib_progress = 0;
  mx_min = 32767; mx_max = -32768;
  my_min = 32767; my_max = -32768;
  Serial.println("Compass calibration started.");
}

void publishCalibResult(String result) {
  mqttClient.publish((robotName + "/calib_result").c_str(), 1, false, result.c_str());
  Serial.println("Calibration result: " + result);
}

void finishCalibration() {
  state = 3;
  M1 = 90; M2 = 90; M3 = 90;

  float xs = mx_max - mx_min;
  float ys = my_max - my_min;
  if (xs < CALIB_MIN_SPAN || ys < CALIB_MIN_SPAN) {
    publishCalibResult("FAIL,span too small (robot did not turn?)");
    return;
  }
  if (xs / ys < 0.6 || xs / ys > 1.6) {
    publishCalibResult("FAIL,x/y scale ratio out of range");
    return;
  }

  x_offset = (mx_max + mx_min) / 2;
  y_offset = (my_max + my_min) / 2;
  x_scale = xs;
  y_scale = ys;
  calib_progress = 100;
  publishCalibResult(String(x_offset, 0) + "," + String(y_offset, 0) + "," + String(x_scale, 0) + "," + String(y_scale, 0));
}

void onMqttMessage(char* topic, char* payload, AsyncMqttClientMessageProperties properties,
                   size_t len, size_t index, size_t total) {
  String message = "";
  for (size_t i = 0; i < len; i++) {
    message += (char)payload[i];
  }

  // Intercept Dashboard Initialization Response
  String mac = WiFi.macAddress();
  if (String(topic) == "Init/" + mac) {
    int comma1 = message.indexOf(',');
    int comma2 = message.indexOf(',', comma1 + 1);
    int comma3 = message.indexOf(',', comma2 + 1);
    int comma4 = message.indexOf(',', comma3 + 1);
    // Optional, newer dashboards: ",trim1,trim2,trim3" (us) after the compass calibration
    int comma5 = message.indexOf(',', comma4 + 1);
    int comma6 = comma5 > 0 ? message.indexOf(',', comma5 + 1) : -1;
    int comma7 = comma6 > 0 ? message.indexOf(',', comma6 + 1) : -1;

    if (comma1 > 0 && comma4 > 0) {
      robotName = message.substring(0, comma1);
      x_offset = message.substring(comma1 + 1, comma2).toFloat();
      y_offset = message.substring(comma2 + 1, comma3).toFloat();
      x_scale = message.substring(comma3 + 1, comma4).toFloat();
      y_scale = message.substring(comma4 + 1, comma5 > 0 ? comma5 : message.length()).toFloat();

      if (comma7 > 0) {
        Moteur1.setTrim(message.substring(comma5 + 1, comma6).toFloat());
        Moteur2.setTrim(message.substring(comma6 + 1, comma7).toFloat());
        Moteur3.setTrim(message.substring(comma7 + 1).toFloat());
      }
      Serial.printf("ESC trims (us): %.1f %.1f %.1f\n", Moteur1.getTrim(), Moteur2.getTrim(), Moteur3.getTrim());

      last_mqtt_rx = millis();
      Serial.println("--- SWARM INITIALIZED ---");
      Serial.println("Identity: " + robotName);
      
      // Subscribe to our freshly assigned command topics
      mqttClient.subscribe((robotName + "/#").c_str(), 0);
      ArduinoOTA.setHostname(robotName.c_str()); 
    }
    return; // Exit function so we don't try to parse this string as a float
  }

  // Echo of our own telemetry line (we subscribe to <name>/#): not a command
  if (String(topic) == robotName + "/telemetry") return;

  // Swarm command from the swarm node: "direction_deg,thrust" (two values, so not a single float)
  if (String(topic) == robotName + "/swarm_cmd") {
    last_mqtt_rx = millis();
    int comma = message.indexOf(',');
    if (comma > 0) {
      float dir = message.substring(0, comma).toFloat();
      float thrust = constrain(message.substring(comma + 1).toFloat(), 0.0f, 1.0f);
      portENTER_CRITICAL(&swarmMux);
      swarm_dir_deg = dir; swarm_thrust = thrust; swarm_cmd_ms = millis(); swarm_cmd_received = true;
      portEXIT_CRITICAL(&swarmMux);
    }
    return;
  }

  // Moving position target: "x,y" (see TARGET_JUMP)
  if (String(topic) == robotName + "/desired_pos") {
    last_mqtt_rx = millis();
    int comma = message.indexOf(',');
    if (comma > 0) {
      float tx = message.substring(0, comma).toFloat();
      float ty = message.substring(comma + 1).toFloat();
      portENTER_CRITICAL(&posMux);
      float jump = sqrt((tx - desired_x_pos) * (tx - desired_x_pos) + (ty - desired_y_pos) * (ty - desired_y_pos));
      portEXIT_CRITICAL(&posMux);
      if (jump > TARGET_JUMP) resetval();            // a new goal, not the same one moving on
      portENTER_CRITICAL(&posMux);
      desired_x_pos = tx; desired_y_pos = ty;
      portEXIT_CRITICAL(&posMux);
    }
    return;
  }

  // Process standard telemetry commands
  data = message.toFloat();
  bool from_controller = true;   // false for a topic we do not handle (own telemetry echo, scans...)

  if (String(topic) == robotName + "/heartbeat") { /* keep-alive of the dashboard, nothing else */ }
  else if (String(topic) == robotName + "/Kp1") { resetval(); Kp1 = data; }
  else if (String(topic) == robotName + "/Kp2") { resetval(); Kp2 = data; }
  else if (String(topic) == robotName + "/Kp3") { resetval(); Kp3 = data; }
  else if (String(topic) == robotName + "/Ki1") { resetval(); Ki1 = data; }
  else if (String(topic) == robotName + "/Ki2") { resetval(); Ki2 = data; }
  else if (String(topic) == robotName + "/Kd1") { resetval(); Kd1 = data; }
  else if (String(topic) == robotName + "/Kd2") { resetval(); Kd2 = data; }
  else if (String(topic) == robotName + "/Kd3") { resetval(); Kd3 = data; }
  else if (String(topic) == robotName + "/x_pos") {
    portENTER_CRITICAL(&posMux); pending_x = data; got_x = true; portEXIT_CRITICAL(&posMux);
  }
  else if (String(topic) == robotName + "/y_pos") {
    portENTER_CRITICAL(&posMux);
    if (got_x) { pending_y = data; got_x = false; new_pos = true; }  // complete pair -> new sample
    portEXIT_CRITICAL(&posMux);
  }
  else if (String(topic) == robotName + "/state") {
    resetval();
    if (state == 4 && int(data) != 4) { publishCalibResult("FAIL,cancelled"); }
    state = int(data);
    if (state == 4) { startCalibration(); }
  }
  else if (String(topic) == robotName + "/calib_duration") { CALIB_DURATION_MS = data * 1000; }
  else if (String(topic) == robotName + "/calib_spin") { CALIB_SPIN = data; }
  else if (String(topic) == robotName + "/desired_direction") { resetval(); desired_direction = data; }
  else if (String(topic) == robotName + "/desired_rotation") { resetval(); desired_rotation = data; }
  else if (String(topic) == robotName + "/desired_orientation") { resetval(); desired_orientation = data; }
  else if (String(topic) == robotName + "/desired_x_pos") {
    resetval();
    portENTER_CRITICAL(&posMux); desired_x_pos = data; portEXIT_CRITICAL(&posMux);
  }
  else if (String(topic) == robotName + "/desired_y_pos") {
    resetval();
    portENTER_CRITICAL(&posMux); desired_y_pos = data; portEXIT_CRITICAL(&posMux);
  }
  else if (String(topic) == robotName + "/target_jump") { TARGET_JUMP = constrain(data, 0.0f, 640.0f); }
  else if (String(topic) == robotName + "/level") { level = constrain(data / 100, 0.0f, 1.0f); }
  else if (String(topic) == robotName + "/max_cmd") { MAX_CMD = constrain(data, 0.0f, 90.0f); }
  else if (String(topic) == robotName + "/slew_rate") { SLEW_RATE = constrain(data, 10.0f, 2000.0f); }
  else if (String(topic) == robotName + "/max_speed") { MAX_SPEED = constrain(data, 10.0f, 5000.0f); }
  else if (String(topic) == robotName + "/deadband") { DEADBAND = constrain(data, 0.0f, 20.0f); }
  else if (String(topic) == robotName + "/reverse_pause_ms") { REVERSE_PAUSE_MS = (unsigned long)constrain(data, 0.0f, 2000.0f); }
  else if (String(topic) == robotName + "/i_term_max") { I_TERM_MAX_FORCE = constrain(data, 0.0f, 2.0f); }
  else if (String(topic) == robotName + "/d_filter") { D_FILTER = constrain(data, 0.01f, 1.0f); }
  else if (String(topic) == robotName + "/pos_timeout_ms") { POS_TIMEOUT_MS = (unsigned long)constrain(data, 100.0f, 10000.0f); }
  else if (String(topic) == robotName + "/min_move") { MIN_MOVE = constrain(data, 0.0f, 50.0f); }
  else if (String(topic) == robotName + "/jump_margin") { JUMP_MARGIN = constrain(data, 0.0f, 640.0f); }
  else if (String(topic) == robotName + "/relock_count") { RELOCK_COUNT = constrain(int(data), 1, 100); }
  else if (String(topic) == robotName + "/swarm_cmd_timeout_ms") { SWARM_CMD_TIMEOUT_MS = (unsigned long)constrain(data, 100.0f, 5000.0f); }
  else if (String(topic) == robotName + "/telemetry_on") {
    float seconds = constrain(data, 0.0f, 600.0f);
    telemetry_until = millis() + (unsigned long)(seconds * 1000);
    telemetry_on = seconds > 0;
  }
  else { from_controller = false; }

  if (from_controller) last_mqtt_rx = millis();
}

void connectToMqtt() {
  Serial.println("Connecting to MQTT...");
  mqttClient.connect();
}

void onMqttConnect(bool sessionPresent) {
  Serial.println("Connected to MQTT.");
  
  // Ask the Dashboard for Identity and Calibration on boot
  String mac = WiFi.macAddress();
  mqttClient.subscribe(("Init/" + mac).c_str(), 0); 
  mqttClient.publish("Swarm/Hello", 0, false, mac.c_str());
  
  last_mqtt_rx = millis();
}

void onMqttDisconnect(AsyncMqttClientDisconnectReason reason) {
  Serial.println("MQTT Disconnected.");
  mqttReconnectTimer.once(2, connectToMqtt);
}

void connectToWifi() {
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
}

void onWifiConnect(WiFiEvent_t event, WiFiEventInfo_t info) {
  Serial.print("Connected! IP: ");
  Serial.println(WiFi.localIP());
  connectToMqtt();
}

void onWifiDisconnect(WiFiEvent_t event, WiFiEventInfo_t info) {
  // Reason codes: 201 = SSID not found (wrong name, 5 GHz only, out of range),
  // 202/15/204 = auth/handshake failure (wrong password or WPA3-only), 200 = beacon timeout,
  // 203 = association refused by the router (MAC filter, client limit, WPA3/PMF), 8 = we left on purpose
  uint8_t reason = info.wifi_sta_disconnected.reason;
  // Reason 8 is the echo of our own WiFi.disconnect(): reconnecting on it would cut the attempt in progress
  if (reason == WIFI_REASON_ASSOC_LEAVE) return;
  Serial.printf("WiFi lost connection (reason %d), reconnecting in 5 s...\n", reason);
  wifiReconnectTimer.once(5, connectToWifi);
}

void setup() {
  Serial.begin(115200);

  Moteur1.attach(25);
  Moteur2.attach(26);
  Moteur3.attach(32);
  // attach() already sends neutral (1500 us, no trim yet), so the bidirectional ESCs arm on it,
  // never on a random pulse

  Wire.begin(21, 22);
  compass.init();
  compass.enableDefault();

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);       // don't rewrite credentials to flash on every attempt
  WiFi.setAutoReconnect(false); // our onWifiDisconnect handles retries; two retry loops fight each other
  Serial.print("MAC: ");
  Serial.println(WiFi.macAddress());
  WiFi.onEvent(onWifiConnect, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  connectToWifi();

  mqttClient.onConnect(onMqttConnect);
  mqttClient.onDisconnect(onMqttDisconnect);
  mqttClient.onMessage(onMqttMessage);
  mqttClient.setServer(mqtt_server, mqttPort);

  ArduinoOTA.onStart([]() { Moteur1.write(90); Moteur2.write(90); Moteur3.write(90); });
  ArduinoOTA.begin();
}

void loop() {
  ArduinoOTA.handle();

  // Signed difference: last_mqtt_rx can be updated by the MQTT task just after millis() is read,
  // which would make an unsigned difference wrap around to ~4 billion and trigger a false timeout.
  unsigned long last_rx = last_mqtt_rx;
  long since_rx = (long)(millis() - last_rx);
  if (since_rx > 1000) {
    if (state != 3) {
      Serial.println("CRITICAL: MQTT timeout (" + String(since_rx) + " ms). Forcing STOP mode.");
      if (state == 4) { publishCalibResult("FAIL,timeout"); }
      state = 3;
    }
  }

  unsigned long current_time = micros();
  dt = (current_time - realtime) / 1000000.0; 

  if (dt >= 0.01) {
    compass.read();
    float x = (compass.m.x - x_offset) / x_scale;
    float y = (compass.m.y - y_offset) / y_scale;
    float heading = atan2(y, x);
    if (heading < 0) heading += 2 * PI;
    measured_orientation = heading * 180.0 / PI;

    // Telemetry: no heading PID in this step until a state computes one (headingPid)
    tel_ms = millis();
    tel_setpoint = NAN; tel_error = NAN; tel_p = NAN; tel_i = NAN; tel_d = NAN;

    // New camera position? -> run the outer position loop once (state 2 only)
    if (takeNewPosition() && state == 2) { updatePositionLoop(); }

    if (state == 0) {
      dir_theta = desired_direction * pi / 180;
      // NB: C fmod() keeps the sign, so the old fmod(x+180,360)-180 gave -350 instead of +10
      headingerror = wrap180(desired_orientation - measured_orientation);
      float pid1 = headingPid(desired_orientation, headingerror);

      F1 = 2 * cos(dir_theta) / sqrt(3) + pid1;
      F2 = -(cos(dir_theta) + sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;
      F3 = -(cos(dir_theta) - sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;

      M1 = 90 + F1 * 90 * sqrt(3) / 2;
      M2 = 90 + F2 * 90 * sqrt(3) / 2; 
      M3 = 90 + F3 * 90 * sqrt(3) / 2;

      M1 = (M1 - 90) * level + 90;
      M2 = (M2 - 90) * level + 90;
      M3 = (M3 - 90) * level + 90;

      previouserror = headingerror;
      pid_fresh = false;
    }

    else if (state == 1) {
      // Shortest-way rotation error (was not wrapped at all before: 355 deg -> 5 deg gave -350)
      float roterror = wrap180(desired_rotation - measured_orientation);
      float u = headingPid(desired_rotation, roterror);
      // Same scale as states 0 and 2: u is a normalized force, converted with the same 90 * sqrt(3)/2 factor
      M1 = 90 + u * 90 * sqrt(3) / 2; M2 = M1; M3 = M1;
      M1 = (M1 - 90) * level + 90; M2 = (M2 - 90) * level + 90; M3 = (M3 - 90) * level + 90;
      previouserror = roterror;
      pid_fresh = false;
    }

    else if (state == 2) {
      // ---- OUTER LOOP: only on a new camera position (see updatePositionLoop) ----
      // ---- INNER LOOP: heading hold, every 10 ms, with the last dir_theta / speedadjust ----
      if (!outer_ready || millis() - last_pos_ms > POS_TIMEOUT_MS) {
        speedadjust = 0;       // no (recent) position: don't translate blindly
        outer_ready = false;   // next sample restarts the outer loop cleanly
      }

      headingerror = wrap180(desired_orientation - measured_orientation);
      float pid1 = headingPid(desired_orientation, headingerror);

      F1 = 2 * cos(dir_theta) / sqrt(3) + pid1;
      F2 = -(cos(dir_theta) + sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;
      F3 = -(cos(dir_theta) - sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;

      M1 = 90 + F1 * 90 * sqrt(3) / 2; M2 = 90 + F2 * 90 * sqrt(3) / 2; M3 = 90 + F3 * 90 * sqrt(3) / 2;
      M1 = (M1 - 90) * speedadjust + 90; M2 = (M2 - 90) * speedadjust + 90; M3 = (M3 - 90) * speedadjust + 90;
      previouserror = headingerror;
      pid_fresh = false;
    }

    else if (state == 3) { M1 = 90; M2 = 90; M3 = 90; }

    else if (state == 4) {
      // All three thrusters push the same way -> robot spins in place
      M1 = 90 + CALIB_SPIN; M2 = 90 + CALIB_SPIN; M3 = 90 + CALIB_SPIN;

      unsigned long elapsed = millis() - calib_start;
      if (elapsed > CALIB_SETTLE_MS) {
        if (compass.m.x < mx_min) mx_min = compass.m.x;
        if (compass.m.x > mx_max) mx_max = compass.m.x;
        if (compass.m.y < my_min) my_min = compass.m.y;
        if (compass.m.y > my_max) my_max = compass.m.y;
      }
      calib_progress = 100.0 * elapsed / CALIB_DURATION_MS;
      if (elapsed >= CALIB_DURATION_MS) { finishCalibration(); }
    }

    else if (state == 5) {
      // Last command of the swarm node, dropped to zero thrust when too old
      portENTER_CRITICAL(&swarmMux);
      float dir_deg = swarm_dir_deg, thrust = swarm_thrust;
      unsigned long cmd_ms = swarm_cmd_ms;
      bool received = swarm_cmd_received;
      portEXIT_CRITICAL(&swarmMux);
      if (!received || (long)(millis() - cmd_ms) > (long)SWARM_CMD_TIMEOUT_MS) { thrust = 0; }

      dir_theta = dir_deg * pi / 180;
      headingerror = wrap180(desired_orientation - measured_orientation);
      float pid1 = headingPid(desired_orientation, headingerror);

      // Same mixing as state 0, translation scaled by the thrust
      F1 = thrust * 2 * cos(dir_theta) / sqrt(3) + pid1;
      F2 = -thrust * (cos(dir_theta) + sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;
      F3 = -thrust * (cos(dir_theta) - sqrt(3) * sin(dir_theta)) / sqrt(3) + pid1;

      M1 = 90 + F1 * 90 * sqrt(3) / 2; M2 = 90 + F2 * 90 * sqrt(3) / 2; M3 = 90 + F3 * 90 * sqrt(3) / 2;
      M1 = (M1 - 90) * level + 90; M2 = (M2 - 90) * level + 90; M3 = (M3 - 90) * level + 90;
      previouserror = headingerror;
      pid_fresh = false;
    }

    else {
      // Unknown state (a typo, a state from a newer dashboard...): never keep the last command
      M1 = 90; M2 = 90; M3 = 90;
    }

    // ESC protection: amplitude limit, deadband, reversal guard, slew rate.
    // Applies to every state, including STOP (ramped stop) and MQTT-timeout.
    // M1..M3 now hold the command really sent, so the dashboard shows the true output.
    float dt_out = min(dt, 0.05f);   // don't allow a huge step after a long blocking call
    M1 = protectCommand(esc[0], M1, dt_out);
    M2 = protectCommand(esc[1], M2, dt_out);
    M3 = protectCommand(esc[2], M3, dt_out);

    Moteur1.write(M1); Moteur2.write(M2); Moteur3.write(M3);
    realtime = current_time; 
  }

  if (millis() - lastPub > 50 && robotName != "Unassigned") {
    mqttClient.publish((robotName + "/measured_orientation").c_str(), 0, false, String(measured_orientation).c_str());
    mqttClient.publish((robotName + "/M1").c_str(), 0, false, String(M1).c_str());
    mqttClient.publish((robotName + "/M2").c_str(), 0, false, String(M2).c_str());
    mqttClient.publish((robotName + "/M3").c_str(), 0, false, String(M3).c_str());
    mqttClient.publish((robotName + "/computed_direction").c_str(), 0, false, String(computed_direction).c_str());
    mqttClient.publish((robotName + "/pos_rejected").c_str(), 0, false, String((long)total_rejected).c_str());
    if (state == 4) {
      mqttClient.publish((robotName + "/calib_progress").c_str(), 0, false, String(calib_progress).c_str());
    }
    lastPub = millis();
  }

  // PID telemetry: one line per TELEMETRY_PERIOD_MS, only while switched on (see telemetry_on)
  // (only the MQTT task writes telemetry_on / telemetry_until, so a new request is never lost here)
  bool tel_active = telemetry_on && (long)(millis() - telemetry_until) < 0;
  if (tel_active && millis() - lastTelPub >= TELEMETRY_PERIOD_MS && robotName != "Unassigned") {
    String line = "1," + String(tel_ms) + "," + String(state)
                + "," + String(tel_setpoint, 2) + "," + String(measured_orientation, 2) + "," + String(tel_error, 2)
                + "," + String(tel_p, 4) + "," + String(tel_i, 4) + "," + String(tel_d, 4)
                + "," + String(M1, 1) + "," + String(M2, 1) + "," + String(M3, 1) + "," + String(level, 2);
    mqttClient.publish((robotName + "/telemetry").c_str(), 0, false, line.c_str());
    lastTelPub = millis();
  }
}