/*
  ME 696 magnet stage controller (Arduino Uno)
  ------------------------------------------------------------
  Servos (all DS3225-size):
    D9  -> DRIVE servo (270 deg)       gear on rack, moves the cart in x
    D11 -> STEER servo (270 deg)       turns the head = rolling direction
    D10 -> SPIN  servo (continuous)    spins the magnet = rolling

  Open Serial Monitor at 115200 baud, line ending "Newline", and type commands:

    x <mm>          move cart to position (0 = centre, limit +/-38 mm)
    xs <mm/s>       cart speed for moves (default 10 mm/s)
    yaw <deg>       steering angle (-135..135, 0 = straight along the track)
    ys <deg/s>      steering speed (default 10 deg/s)
    spin <pct>      magnet speed, -100..100 % (0 = stop). Sign = direction.
    smax <us>       magnet top speed: pulse offset at 100 % (50..500, default 150)
    sdead <us>      dead band: offset where the magnet starts turning (0..200, default 40)
    stop            stop the magnet and the cart where they are
    jog <pct> <ms>  spin the magnet for <ms> milliseconds, then stop (for small angle steps)
    follow <mm/s>   cart moves at this speed along x while the magnet spins (0 = off)
    trim <us>       adjust the continuous servo's stop point if it creeps at spin 0
    home            cart to 0, yaw to 0, magnet stopped
    status          print the current state
    help            list commands

  Every command prints a log line:  LOG,<ms>,<x_mm>,<yaw_deg>,<spin_pct>,<follow_mm_s>
  Copy these lines from the Serial Monitor into your experiment notes / spreadsheet.
*/
#include <Servo.h>

// ---------------- pins
const uint8_t PIN_DRIVE = 9, PIN_STEER = 11, PIN_SPIN = 10;

// ---------------- servo calibration (edit after testing)
const int US_MIN = 500, US_MAX = 2500;   // pulse range for the 270 deg servos (0..270 deg)
const float SERVO_RANGE_DEG = 270.0;
const float DRIVE_CENTER_DEG = 135.0;    // servo angle when the cart is at x = 0
const float STEER_CENTER_DEG = 135.0;    // servo angle when yaw = 0
int   DRIVE_SIGN = +1;                   // flip to -1 if +x moves the cart the wrong way
int   STEER_SIGN = +1;                   // flip to -1 if +yaw turns the wrong way
int   SPIN_STOP_US = 1500;               // continuous servo "stop" pulse (use 'trim' to adjust)
int   SPIN_SPAN_US = 150;                // pulse offset at spin 100 % (was 500 = full servo speed).
                                         // Smaller = slower magnet. Change live with 'smax'.
int   SPIN_DEADBAND_US = 40;             // pulse offset where the magnet just starts to turn.
                                         // Change live with 'sdead' (0..200).

// ---------------- mechanism
const float PITCH_RADIUS_MM = 32.0;      // 64-tooth module-1 gear
const float MM_PER_DEG = 2.0 * PI * PITCH_RADIUS_MM / 360.0;   // 0.5585 mm per servo degree
const float X_LIMIT_MM = 38.0;           // keep the cart on the track
const float YAW_LIMIT_DEG = 135.0;

Servo drive, steer, spin;

float x_now = 0, x_target = 0, x_speed = 10.0;      // mm, mm/s
float yaw_now = 0, yaw_target = 0, yaw_speed = 10.0; // deg, deg/s
float spin_pct = 0;
float follow_speed = 0;                              // mm/s, signed
long  jog_end_ms = -1;
unsigned long last_ms = 0;
String line;

// ---------------- helpers
int degToUs(float deg) {
  deg = constrain(deg, 0, SERVO_RANGE_DEG);
  return (int)(US_MIN + (US_MAX - US_MIN) * deg / SERVO_RANGE_DEG + 0.5);
}
void writeDrive() { drive.writeMicroseconds(degToUs(DRIVE_CENTER_DEG + DRIVE_SIGN * x_now / MM_PER_DEG)); }
void writeSteer() { steer.writeMicroseconds(degToUs(STEER_CENTER_DEG + STEER_SIGN * yaw_now)); }
// Continuous servos ignore pulses close to the stop point (dead band), so any
// non-zero spin starts just past the dead band and scales up to SPIN_SPAN_US.
void writeSpin()  {
  int off = 0;
  if (spin_pct != 0) {
    int span = max(SPIN_SPAN_US, SPIN_DEADBAND_US + 5);
    off = SPIN_DEADBAND_US + (int)((span - SPIN_DEADBAND_US) * fabs(spin_pct) / 100.0 + 0.5);
    if (spin_pct < 0) off = -off;
  }
  spin.writeMicroseconds(SPIN_STOP_US + off);
}

float stepToward(float now, float target, float maxStep) {
  float d = target - now;
  if (fabs(d) <= maxStep) return target;
  return now + (d > 0 ? maxStep : -maxStep);
}

void logLine() {
  Serial.print(F("LOG,")); Serial.print(millis()); Serial.print(',');
  Serial.print(x_target, 2); Serial.print(','); Serial.print(yaw_target, 1); Serial.print(',');
  Serial.print(spin_pct, 1); Serial.print(','); Serial.println(follow_speed, 2);
}

void printHelp() {
  Serial.println(F("Commands: x <mm> | xs <mm/s> | yaw <deg> | ys <deg/s> | spin <pct> | smax <us> | sdead <us> | stop |"));
  Serial.println(F("          jog <pct> <ms> | follow <mm/s> | trim <us> | home | status | help"));
}

void printStatus() {
  Serial.print(F("x=")); Serial.print(x_now, 2); Serial.print(F(" mm (target ")); Serial.print(x_target, 2);
  Serial.print(F(")  yaw=")); Serial.print(yaw_now, 1); Serial.print(F(" deg (target ")); Serial.print(yaw_target, 1);
  Serial.print(F(")  spin=")); Serial.print(spin_pct, 1); Serial.print(F(" %  follow=")); Serial.print(follow_speed, 2);
  Serial.print(F(" mm/s  trim=")); Serial.print(SPIN_STOP_US);
  Serial.print(F("  smax=")); Serial.print(SPIN_SPAN_US);
  Serial.print(F("  sdead=")); Serial.print(SPIN_DEADBAND_US);
  Serial.print(F("  ys=")); Serial.println(yaw_speed, 1);
}

void handle(String cmd) {
  cmd.trim(); if (cmd.length() == 0) return;
  int sp = cmd.indexOf(' ');
  String key = (sp < 0) ? cmd : cmd.substring(0, sp);
  String rest = (sp < 0) ? "" : cmd.substring(sp + 1);
  rest.trim();
  float a = rest.toFloat();
  key.toLowerCase();

  if (key == "x")          { x_target = constrain(a, -X_LIMIT_MM, X_LIMIT_MM); follow_speed = 0; }
  else if (key == "xs")    { x_speed = max(0.5f, a); }
  else if (key == "yaw")   { yaw_target = constrain(a, -YAW_LIMIT_DEG, YAW_LIMIT_DEG); }
  else if (key == "ys")    { yaw_speed = max(1.0f, a); }
  else if (key == "spin")  { spin_pct = constrain(a, -100, 100); jog_end_ms = -1; writeSpin(); }
  else if (key == "smax")  { SPIN_SPAN_US = constrain((int)a, 50, 500); writeSpin(); printStatus(); return; }
  else if (key == "sdead") { SPIN_DEADBAND_US = constrain((int)a, 0, 200); writeSpin(); printStatus(); return; }
  else if (key == "stop")  { spin_pct = 0; follow_speed = 0; x_target = x_now; jog_end_ms = -1; writeSpin(); }
  else if (key == "jog")   {
    int sp2 = rest.indexOf(' ');
    float pct = rest.substring(0, sp2).toFloat();
    long ms = (sp2 < 0) ? 200 : rest.substring(sp2 + 1).toInt();
    spin_pct = constrain(pct, -100, 100); writeSpin(); jog_end_ms = millis() + ms;
  }
  else if (key == "follow"){ follow_speed = a; }
  else if (key == "trim")  { SPIN_STOP_US = constrain((int)a, 1300, 1700); writeSpin(); }
  else if (key == "home")  { x_target = 0; yaw_target = 0; spin_pct = 0; follow_speed = 0; writeSpin(); }
  else if (key == "status"){ printStatus(); return; }
  else if (key == "help")  { printHelp(); return; }
  else { Serial.print(F("Unknown: ")); Serial.println(cmd); printHelp(); return; }
  logLine();
}

void setup() {
  Serial.begin(115200);
  drive.attach(PIN_DRIVE, US_MIN, US_MAX);
  steer.attach(PIN_STEER, US_MIN, US_MAX);
  spin.attach(PIN_SPIN, 1000, 2000);
  writeDrive(); writeSteer(); writeSpin();
  last_ms = millis();
  Serial.println(F("ME696 magnet stage ready."));
  printHelp();
  logLine();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(line); line = ""; }
    else if (line.length() < 40) line += c;
  }

  unsigned long now = millis();
  float dt = (now - last_ms) / 1000.0;
  if (dt < 0.02) return;              // 50 Hz update
  last_ms = now;

  if (jog_end_ms >= 0 && (long)now >= jog_end_ms) { spin_pct = 0; writeSpin(); jog_end_ms = -1; logLine(); }

  if (follow_speed != 0) {
    x_target = constrain(x_target + follow_speed * dt, -X_LIMIT_MM, X_LIMIT_MM);
    if (fabs(x_target) >= X_LIMIT_MM) {   // reached the end of the track
      follow_speed = 0; spin_pct = 0; writeSpin();
      Serial.println(F("End of track: magnet stopped.")); logLine();
    }
  }
  x_now = stepToward(x_now, x_target, x_speed * dt + fabs(follow_speed) * dt);
  yaw_now = stepToward(yaw_now, yaw_target, yaw_speed * dt);
  writeDrive(); writeSteer();
}
