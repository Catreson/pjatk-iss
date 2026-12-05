#include <math.h>
#include "types.h"

const int pins[6] = {A0, A1, 5, A2, A3, 6};
const int MOTOR_RIGHT = 0;
const int MOTOR_LEFT = 1;
const int FRONT = 0;
const int BACK = 1;
const int MIN_PWM = 120;
const int MAX_PWM = 255;

void moveMotor(int motor, int dir, int pwm) {
  if (motor) {dir = !dir;}
  digitalWrite(pins[0+motor*3], dir); digitalWrite(pins[1+motor*3], !(dir)); analogWrite(pins[2+motor*3], pwm);
}

void setWheel(int motor, int speed) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (speed >= 0) moveMotor(motor, FRONT, speed);
  else moveMotor(motor, BACK, -speed);
}

void setWheels(int left, int right) {
  setWheel(MOTOR_LEFT, left);
  setWheel(MOTOR_RIGHT, right);
}

void stopMotors() {
  setWheels(0, 0);
}

const uint8_t PIN_ENC_LEFT = 3;
const uint8_t PIN_ENC_RIGHT = 2;
const unsigned long ENC_DEBOUNCE_US = 500;

volatile long enc_left = 0, enc_right = 0;
volatile int8_t enc_sign = 1;
volatile unsigned long enc_left_last = 0, enc_right_last = 0;
bool enc_swap = false;

void encLeftIsr() {
  unsigned long t = micros();
  if (t - enc_left_last < ENC_DEBOUNCE_US) return;
  enc_left_last = t;
  enc_left += enc_sign;
}

void encRightIsr() {
  unsigned long t = micros();
  if (t - enc_right_last < ENC_DEBOUNCE_US) return;
  enc_right_last = t;
  enc_right += enc_sign;
}

void encRead(long &left, long &right) {
  noInterrupts();
  long l = enc_left, r = enc_right;
  interrupts();
  if (enc_swap) { left = r; right = l; }
  else { left = l; right = r; }
}

void encReset() {
  noInterrupts();
  enc_left = 0;
  enc_right = 0;
  interrupts();
}

const unsigned long SERIAL_BAUD = 9600;
const uint8_t PIN_TRIG = 11;
const uint8_t PIN_ECHO = 12;
const float US_PER_CM = 58.0;
const float SENSOR_MAX_CM = 450.0;
const unsigned long ECHO_TIMEOUT_US = 27000;
const float NO_ECHO = -1000.0;
const float SENSOR_MIN_CM = 3.0;
const float TRACK_MAX_CM = 400.0;
float sensor_offset_cm = 0.0;

unsigned long read_time_us = 0;

float readDistanceCm() {
  unsigned long t0 = micros();
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long echo = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  read_time_us = micros() - t0;

  if (echo == 0) return NO_ECHO;
  float raw = echo / US_PER_CM;
  if (raw < SENSOR_MIN_CM) return 0.0;
  float d = raw - sensor_offset_cm;
  return (d < 0.0) ? 0.0 : d;
}

const uint8_t NO_ECHO_LIMIT = 3;
const float FAR_NO_ECHO_CM = 250.0;
const float V_PHYS_MAX = 150.0;
const float JUMP_MARGIN_CM = 8.0;
const uint8_t JUMP_LIMIT = 3;

float d_cm = 0;
float v_cms = 0;
bool have_d = false;
unsigned long t_d = 0;
uint8_t no_echo_streak = 0;
uint8_t reject_streak = 0;
unsigned int no_echo_count = 0;
unsigned int jump_count = 0;

const uint8_t N_HIST = 4;
float hist_d[N_HIST];
unsigned long hist_t[N_HIST];
uint8_t hist_n = 0, hist_i = 0;

void histReset() {
  hist_n = 0;
  hist_i = 0;
  v_cms = 0;
}

void histPush(float d, unsigned long t) {
  hist_d[hist_i] = d;
  hist_t[hist_i] = t;
  hist_i = (hist_i + 1) % N_HIST;
  if (hist_n < N_HIST) hist_n++;
  if (hist_n < 2) return;
  uint8_t newest = (hist_i + N_HIST - 1) % N_HIST;
  uint8_t oldest = (hist_n < N_HIST) ? 0 : hist_i;
  unsigned long dt = hist_t[newest] - hist_t[oldest];
  if (dt > 0) v_cms = (hist_d[oldest] - hist_d[newest]) * 1000.0 / dt;
}

void measureReset() {
  have_d = false;
  no_echo_streak = 0;
  reject_streak = 0;
  no_echo_count = 0;
  jump_count = 0;
  histReset();
}

MeasState measure(unsigned long now) {
  float d = readDistanceCm();

  if (d == NO_ECHO) {
    no_echo_count++;
    if (no_echo_streak < 255) no_echo_streak++;
    if (!have_d || d_cm >= FAR_NO_ECHO_CM) return M_FAR;
    return M_HELD;
  }
  if (no_echo_streak >= NO_ECHO_LIMIT) histReset();
  no_echo_streak = 0;

  if (d > TRACK_MAX_CM) d = TRACK_MAX_CM;

  if (have_d) {
    float dt = (now - t_d) / 1000.0;
    float max_jump = V_PHYS_MAX * dt + JUMP_MARGIN_CM;
    if (fabs(d - d_cm) > max_jump) {
      jump_count++;
      if (++reject_streak < JUMP_LIMIT) return M_HELD;
      histReset();
    }
  }
  reject_streak = 0;
  d_cm = d;
  have_d = true;
  t_d = now;
  histPush(d, now);
  return M_OK;
}

const float INF = 10000.0;

const uint8_t N_DIST = 5;
enum { TOO_CLOSE, TARGET, NEAR, MID, FAR };
const char* const DIST_NAMES[N_DIST] = {"TOO_CLOSE", "TARGET", "NEAR", "MID", "FAR"};

const uint8_t N_VEL = 3;
enum { SLOW, MEDIUM, FAST };
const char* const VEL_NAMES[N_VEL] = {"SLOW", "MEDIUM", "FAST"};

const uint8_t N_OUT = 6;
enum { REVERSE, STOP, CRAWL, GENTLE, CRUISE, FULL };
const char* const OUT_NAMES[N_OUT] = {"REVERSE", "STOP", "CRAWL", "GENTLE", "CRUISE", "FULL"};

struct RuleBase {
  char name[10];
  Trapezoid dist[N_DIST];
  Trapezoid vel[N_VEL];
  float out[N_OUT];
  uint8_t rules[N_DIST][N_VEL];
};

const RuleBase RULE_BASES[] PROGMEM = {
  { "v0-safe",
    { { -INF, -INF,  44,  50 },
      {   44,   50,  50,  56 },
      {   50,   70,  90, 130 },
      {   90,  130, 170, 240 },
      {  170,  240, INF, INF } },
    { { -INF, -INF,   8,  25 },
      {    8,   25,  35,  55 },
      {   35,   55, INF, INF } },
    { -150.0, 0.0, MIN_PWM + 15.0, 155.0, 185.0, 220.0 },
    {
      {   STOP,     STOP,     REVERSE },
      {   STOP,     STOP,     STOP    },
      {   CRAWL,    CRAWL,    STOP    },
      {   CRUISE,   GENTLE,   STOP    },
      {   FULL,     FULL,     CRUISE  } },
  },
  { "v1",
    { { -INF, -INF,  44,  50 },
      {   44,   50,  50,  56 },
      {   50,   60,  70, 100 },
      {   70,  100, 130, 180 },
      {  130,  180, INF, INF } },
    { { -INF, -INF,   8,  25 },
      {    8,   25,  35,  55 },
      {   35,   55, INF, INF } },
    { -170.0, 0.0, MIN_PWM + 15.0, 165.0, 205.0, 255.0 },
    {
      {   STOP,     REVERSE,  REVERSE },
      {   STOP,     STOP,     REVERSE },
      {   CRAWL,    CRAWL,    STOP    },
      {   CRUISE,   GENTLE,   CRAWL   },
      {   FULL,     FULL,     FULL    } },
  },
  { "v2-aggr",
    { { -INF, -INF,  46,  50 },
      {   46,   50,  50,  54 },
      {   50,   56,  62,  85 },
      {   62,   85, 105, 140 },
      {  105,  140, INF, INF } },
    { { -INF, -INF,   8,  25 },
      {    8,   25,  35,  55 },
      {   35,   55, INF, INF } },
    { -200.0, 0.0, MIN_PWM + 20.0, 175.0, 215.0, 255.0 },
    {
      {   STOP,     REVERSE,  REVERSE },
      {   STOP,     REVERSE,  REVERSE },
      {   CRAWL,    STOP,     REVERSE },
      {   CRUISE,   CRAWL,    STOP    },
      {   FULL,     FULL,     FULL    } },
  },
  { "v3-ultra",
    { { -INF, -INF,  47,  50 },
      {   47,   50,  50,  53 },
      {   50,   54,  58,  75 },
      {   58,   75,  90, 115 },
      {   90,  115, INF, INF } },
    { { -INF, -INF,  10,  30 },
      {   10,   30,  45,  70 },
      {   45,   70, INF, INF } },
    { -255.0, 0.0, MIN_PWM + 30.0, 190.0, 230.0, 255.0 },
    {
      {   STOP,     REVERSE,  REVERSE },
      {   STOP,     REVERSE,  REVERSE },
      {   CRAWL,    STOP,     REVERSE },
      {   CRUISE,   CRAWL,    REVERSE },
      {   FULL,     FULL,     FULL    } },
  },
};
const uint8_t N_RULE_BASES = sizeof(RULE_BASES) / sizeof(RULE_BASES[0]);
const uint8_t DEFAULT_RULE_BASE = 1;

RuleBase rb;
uint8_t rb_index = DEFAULT_RULE_BASE;

void selectRuleBase(uint8_t n) {
  if (n >= N_RULE_BASES) n = DEFAULT_RULE_BASE;
  memcpy_P(&rb, &RULE_BASES[n], sizeof(RuleBase));
  rb_index = n;
}

float beta = 1.0;

float membership(float x, const Trapezoid &z) {
  if (x < z.a || x > z.d) return 0.0;
  if (x < z.b) return (x - z.a) / (z.b - z.a);
  if (x <= z.c) return 1.0;
  return (z.d - x) / (z.d - z.c);
}

bool zero_weight_sum = false;

float fuzzyController(float dist, float vel, bool verbose) {
  dist = constrain(dist, -INF + 1, INF - 1);
  vel = constrain(vel, -INF + 1, INF - 1);

  float mu_d[N_DIST], mu_v[N_VEL];
  for (uint8_t i = 0; i < N_DIST; i++) mu_d[i] = membership(dist, rb.dist[i]);
  for (uint8_t j = 0; j < N_VEL; j++) mu_v[j] = membership(vel, rb.vel[j]);

  if (verbose) {
    Serial.print(F("FZ;baza=")); Serial.print(rb.name);
    Serial.print(F(";beta=")); Serial.print(beta, 2);
    Serial.print(F(";d=")); Serial.print(dist, 1);
    Serial.print(F(";v=")); Serial.print(vel, 1);
    Serial.print(F(";odl["));
    for (uint8_t i = 0; i < N_DIST; i++) { if (mu_d[i] > 0) { Serial.print(DIST_NAMES[i]); Serial.print('='); Serial.print(mu_d[i], 2); Serial.print(' '); } }
    Serial.print(F("];pred["));
    for (uint8_t j = 0; j < N_VEL; j++) { if (mu_v[j] > 0) { Serial.print(VEL_NAMES[j]); Serial.print('='); Serial.print(mu_v[j], 2); Serial.print(' '); } }
    Serial.print(F("];reguly["));
  }

  float w[N_DIST][N_VEL];
  float w_sum = 0.0, w_max = 0.0;
  for (uint8_t i = 0; i < N_DIST; i++) {
    for (uint8_t j = 0; j < N_VEL; j++) {
      w[i][j] = mu_d[i] * mu_v[j];
      w_sum += w[i][j];
      if (w[i][j] > w_max) w_max = w[i][j];
      if (verbose && w[i][j] > 0) {
        Serial.print(DIST_NAMES[i]); Serial.print('&'); Serial.print(VEL_NAMES[j]);
        Serial.print(F("->")); Serial.print(OUT_NAMES[rb.rules[i][j]]);
        Serial.print(':'); Serial.print(w[i][j], 2); Serial.print(' ');
      }
    }
  }

  float u;
  if (w_max < 1e-6) {
    zero_weight_sum = true;
    u = rb.out[STOP];
  } else {
    zero_weight_sum = false;
    float p_sum = 0.0, pu_sum = 0.0;
    for (uint8_t i = 0; i < N_DIST; i++) {
      for (uint8_t j = 0; j < N_VEL; j++) {
        if (w[i][j] <= 0) continue;
        float p = (beta == 1.0) ? w[i][j] : pow(w[i][j] / w_max, beta);
        p_sum += p;
        pu_sum += p * rb.out[rb.rules[i][j]];
      }
    }
    u = pu_sum / p_sum;
  }

  if (verbose) {
    Serial.print(F("];suma_w=")); Serial.print(w_sum, 3);
    Serial.print(F(";u=")); Serial.println(u, 1);
  }
  return u;
}

int trim = 0;
int drive_dir = -1;

int toMotorPwm(float u) {
  float a = fabs(u);
  if (a < MIN_PWM / 2) return 0;
  int m = constrain((int)(a + 0.5), MIN_PWM, MAX_PWM);
  return (u > 0) ? m : -m;
}

float kp_heading = 0.1;
float ki_heading = 0.0;
float kd_heading = 0.0;
const float HEADING_I_MAX = 30.0;
const int STEER_MAX = 60;
float heading_i = 0;
long heading_prev = 0;
long heading_err = 0;
long heading_err_max = 0;

void headingReset() {
  heading_i = 0;
  heading_prev = 0;
  heading_err = 0;
  heading_err_max = 0;
}

int headingPid(long err) {
  float p = kp_heading * err;
  heading_i = constrain(heading_i + ki_heading * err, -HEADING_I_MAX, HEADING_I_MAX);
  float d = kd_heading * (err - heading_prev);
  heading_prev = err;
  return constrain((int)lround(p + heading_i + d), -STEER_MAX, STEER_MAX);
}

void drive(int m) {
  if (m == 0) { stopMotors(); return; }
  int s = ((m > 0) ? 1 : -1) * drive_dir;
  enc_sign = s;
  int a = abs(m);

  long l, r;
  encRead(l, r);
  heading_err = l - r;
  if (labs(heading_err) > heading_err_max) heading_err_max = labs(heading_err);
  int steer = s * headingPid(heading_err);

  int left = constrain(a + trim - steer, MIN_PWM, MAX_PWM);
  int right = constrain(a - trim + steer, MIN_PWM, MAX_PWM);
  setWheels(s * left, s * right);
}

const int TARGET_CM = 50;
const unsigned long PERIOD_MS = 30;

Phase phase = IDLE;
Phase drive_phase = DRIVE;

unsigned int loop_delay_ms = 0;
float window_cm = 3.0;
float v_stop_cms = 30.0;
bool prediction = true;
int ref_pwm = 160;
float ref_threshold_cm = 50.0;

const float STILL_CM = 1.0;
const uint8_t STILL_TICKS = 5;
const float V_STILL_CMS = 5.0;
const uint8_t ZERO_LIMIT = 3;
const unsigned long BRAKE_TIMEOUT_MS = 2000;
const float APPROACH_CM = 15.0;

unsigned long next_tick = 0;
unsigned long last_tick = 0;
unsigned long period_sum = 0;
unsigned int period_n = 0;
unsigned int tick_n = 0;

unsigned long t_start = 0, t_brake = 0, t_approach = 0;
float d_start = -1;
float v_max = 0;
float u_cmd = 0;
int pwm_cmd = 0;
uint8_t zero_ticks = 0;

unsigned long t_brake_start = 0, t_ref = 0;
float d_ref = 0;
uint8_t still_n = 0;

struct LogEntry { uint16_t t; int16_t d10; int16_t v; int16_t m; int16_t e; };
const uint8_t LOG_N = 64;
const uint8_t LOG_EVERY = 3;
LogEntry log_buf[LOG_N];
uint8_t log_n = 0;

void logTick(unsigned long now, bool out_of_range) {
  if (log_n >= LOG_N || (tick_n % LOG_EVERY) != 0) return;
  log_buf[log_n].t = (uint16_t)(now - t_start);
  log_buf[log_n].d10 = out_of_range ? -1 : (int16_t)(d_cm * 10);
  log_buf[log_n].v = (int16_t)v_cms;
  log_buf[log_n].m = (int16_t)pwm_cmd;
  log_buf[log_n].e = (int16_t)heading_err;
  log_n++;
}

void loopDelay(unsigned int ms) {
  next_tick += ms;
}

void startRun(Phase p) {
  measureReset();
  encReset();
  headingReset();
  phase = p;
  drive_phase = p;
  t_start = millis();
  t_brake = t_approach = 0;
  d_start = -1;
  v_max = 0;
  u_cmd = 0;
  pwm_cmd = 0;
  zero_ticks = 0;
  period_sum = 0;
  period_n = 0;
  tick_n = 0;
  last_tick = 0;
  log_n = 0;
  next_tick = t_start;
}

const unsigned long START_DELAY_MS = 5000;
unsigned long countdown_end = 0;
Phase pending_phase = DRIVE;
uint8_t countdown_shown = 0;

void startCountdown(Phase p) {
  stopMotors();
  pending_phase = p;
  countdown_end = millis() + START_DELAY_MS;
  countdown_shown = START_DELAY_MS / 1000 + 1;
  phase = COUNTDOWN;
}

void countdownStep() {
  long left_ms = (long)(countdown_end - millis());
  if (left_ms <= 0) {
    startRun(pending_phase);
    Serial.println(pending_phase == DRIVE ? F("Start FUZZY") : F("Start REF"));
    return;
  }
  uint8_t sec = (left_ms + 999) / 1000;
  if (sec < countdown_shown) {
    countdown_shown = sec;
    Serial.println(sec);
  }
}

void enterBraking(unsigned long now) {
  stopMotors();
  pwm_cmd = 0;
  if (t_brake == 0) t_brake = now;
  if (t_approach == 0) t_approach = now;
  phase = BRAKING;
  t_brake_start = now;
  t_ref = now;
  d_ref = d_cm;
  still_n = 0;
}

void finishRun(unsigned long t_stop) {
  stopMotors();
  phase = STOPPED;
  unsigned long tb = (t_brake > t_start) ? t_brake : t_start;
  unsigned long ta = (t_approach > tb) ? t_approach : tb;
  if (ta > t_stop) ta = t_stop;
  if (tb > ta) tb = ta;
  bool in_window = fabs(d_cm - TARGET_CM) <= window_cm;
  Serial.print(F("WYNIK;tryb=")); Serial.print(drive_phase == DRIVE ? F("FUZZY") : F("REF"));
  if (drive_phase == REFERENCE) { Serial.print(F(";ref_pwm=")); Serial.print(ref_pwm); Serial.print(F(";prog=")); Serial.print(ref_threshold_cm, 0); }
  else {
    Serial.print(F(";reguly=")); Serial.print(rb.name);
    Serial.print(F(";beta=")); Serial.print(beta, 2);
    Serial.print(F(";pred=")); Serial.print(prediction);
  }
  Serial.print(F(";opoz_ms=")); Serial.print(loop_delay_ms);
  Serial.print(F(";start_cm=")); Serial.print(d_start, 1);
  Serial.print(F(";czas_ms=")); Serial.print(t_stop - t_start);
  Serial.print(F(";stop_cm=")); Serial.print(d_cm, 1);
  Serial.print(F(";w_oknie=")); Serial.print(in_window);
  Serial.print(F(";odc_jazda=")); Serial.print(tb - t_start);
  Serial.print(F(";odc_ham=")); Serial.print(ta - tb);
  Serial.print(F(";odc_dojazd=")); Serial.print(t_stop - ta);
  Serial.print(F(";okres_sr_ms=")); Serial.print(period_n ? (float)period_sum / period_n : 0.0, 1);
  Serial.print(F(";v_max=")); Serial.print(v_max, 0);
  long l, r;
  encRead(l, r);
  Serial.print(F(";brak_echa=")); Serial.print(no_echo_count);
  Serial.print(F(";skoki=")); Serial.print(jump_count);
  Serial.print(F(";enc_l=")); Serial.print(l);
  Serial.print(F(";enc_p=")); Serial.print(r);
  Serial.print(F(";kurs_max=")); Serial.println(heading_err_max);
}

void fuzzyStep(unsigned long now, bool out_of_range) {
  float d_in;
  if (out_of_range) {
    d_in = TRACK_MAX_CM;
  } else {
    float horizon = prediction ? (PERIOD_MS + loop_delay_ms) / 1000.0 : 0.0;
    d_in = d_cm - v_cms * horizon;
  }
  u_cmd = fuzzyController(d_in, v_cms, false);
  pwm_cmd = toMotorPwm(u_cmd);
  drive(pwm_cmd);

  if (t_brake == 0 && u_cmd < 0.9 * rb.out[FULL]) t_brake = now;
  if (out_of_range) return;

  if (pwm_cmd == 0 && fabs(v_cms) <= V_STILL_CMS) zero_ticks++;
  else zero_ticks = 0;
  bool in_window = fabs(d_cm - TARGET_CM) <= window_cm && fabs(v_cms) <= v_stop_cms;
  if (in_window || zero_ticks >= ZERO_LIMIT) enterBraking(now);
}

void referenceStep(unsigned long now, bool out_of_range) {
  pwm_cmd = ref_pwm;
  drive(pwm_cmd);
  if (!out_of_range && d_cm <= ref_threshold_cm) enterBraking(now);
}

void brakingStep(unsigned long now, MeasState m) {
  stopMotors();
  if (m == M_OK) {
    if (fabs(d_cm - d_ref) > STILL_CM) {
      d_ref = d_cm;
      t_ref = now;
      still_n = 0;
    } else {
      still_n++;
    }
  }
  if (still_n >= STILL_TICKS || now - t_brake_start > BRAKE_TIMEOUT_MS) finishRun(t_ref);
}

void controlStep() {
  unsigned long now = millis();
  if (last_tick) { period_sum += now - last_tick; period_n++; }
  last_tick = now;
  tick_n++;

  MeasState m = measure(now);
  if (m == M_OK) {
    if (d_start < 0) d_start = d_cm;
    if (v_cms > v_max) v_max = v_cms;
    if (t_approach == 0 && phase != BRAKING && d_cm <= TARGET_CM + APPROACH_CM) t_approach = now;
  }

  switch (phase) {
    case DRIVE:
    case REFERENCE:
      if (m == M_FAR && no_echo_streak == 1) Serial.println(F("Brak echa - jazda do przodu"));
      if (phase == DRIVE) fuzzyStep(now, m == M_FAR);
      else referenceStep(now, m == M_FAR);
      break;
    case BRAKING:
      brakingStep(now, m);
      break;
    default:
      stopMotors();
      pwm_cmd = 0;
      break;
  }
  logTick(now, m == M_FAR);
}

void singleReading() {
  float d = readDistanceCm();
  Serial.print(F("ODL;"));
  if (d == NO_ECHO) Serial.print(F("BRAK_ECHA"));
  else Serial.print(d, 1);
  Serial.print(F(";czas_us=")); Serial.println(read_time_us);
}

void readingSeries(int n) {
  n = constrain(n, 1, LOG_N);
  float sum = 0, sum2 = 0, mn = INF, mx = -INF;
  unsigned long time_sum = 0;
  int ok = 0, lost = 0;
  for (int i = 0; i < n; i++) {
    float d = readDistanceCm();
    time_sum += read_time_us;
    if (d == NO_ECHO) { lost++; log_buf[i].d10 = -1; }
    else {
      ok++;
      sum += d; sum2 += d * d;
      if (d < mn) mn = d;
      if (d > mx) mx = d;
      log_buf[i].d10 = (int16_t)(d * 10);
    }
    delay(60);
  }
  log_n = 0;
  Serial.print(F("SERIA;"));
  for (int i = 0; i < n; i++) {
    if (log_buf[i].d10 < 0) Serial.print(F("BRAK"));
    else Serial.print(log_buf[i].d10 / 10.0, 1);
    Serial.print(i + 1 < n ? ',' : '\n');
  }
  Serial.print(F("STAT;n=")); Serial.print(n);
  Serial.print(F(";brak=")); Serial.print(lost);
  if (ok > 0) {
    float mean = sum / ok;
    float var = sum2 / ok - mean * mean;
    Serial.print(F(";sr=")); Serial.print(mean, 2);
    Serial.print(F(";odch=")); Serial.print(var > 0 ? sqrt(var) : 0.0, 2);
    Serial.print(F(";min=")); Serial.print(mn, 1);
    Serial.print(F(";max=")); Serial.print(mx, 1);
  }
  Serial.print(F(";czas_sr_us=")); Serial.println(time_sum / n);
}

void printTrapezoid(const char* name, const Trapezoid &z) {
  Serial.print(F("  ")); Serial.print(name); Serial.print(F(": "));
  const float v[4] = {z.a, z.b, z.c, z.d};
  for (uint8_t k = 0; k < 4; k++) {
    if (v[k] <= -INF) Serial.print(F("-inf"));
    else if (v[k] >= INF) Serial.print(F("inf"));
    else Serial.print(v[k], 0);
    Serial.print(k < 3 ? ' ' : '\n');
  }
}

void printRuleBase() {
  Serial.print(F("Baza regul ")); Serial.print(rb_index); Serial.print(F(": ")); Serial.print(rb.name);
  Serial.print(F(", beta=")); Serial.println(beta, 2);
  Serial.println(F("Odleglosc [cm] (a b c d):"));
  for (uint8_t i = 0; i < N_DIST; i++) printTrapezoid(DIST_NAMES[i], rb.dist[i]);
  Serial.println(F("Predkosc zblizania [cm/s] (a b c d):"));
  for (uint8_t j = 0; j < N_VEL; j++) printTrapezoid(VEL_NAMES[j], rb.vel[j]);
  Serial.println(F("Wyjscie [PWM]:"));
  for (uint8_t k = 0; k < N_OUT; k++) { Serial.print(F("  ")); Serial.print(OUT_NAMES[k]); Serial.print(F(" = ")); Serial.println(rb.out[k], 0); }
  Serial.print(F("odl \\ v"));
  for (uint8_t j = 0; j < N_VEL; j++) { Serial.print('\t'); Serial.print(VEL_NAMES[j]); }
  Serial.println();
  for (uint8_t i = 0; i < N_DIST; i++) {
    Serial.print(DIST_NAMES[i]);
    for (uint8_t j = 0; j < N_VEL; j++) { Serial.print('\t'); Serial.print(OUT_NAMES[rb.rules[i][j]]); }
    Serial.println();
  }
}

void printSurface() {
  int zero_points = 0;
  Serial.print(F("POW;d\\v"));
  for (int v = -20; v <= 100; v += 10) { Serial.print(';'); Serial.print(v); }
  Serial.println();
  for (int d = 0; d <= 300; d += 10) {
    Serial.print(F("POW;")); Serial.print(d);
    for (int v = -20; v <= 100; v += 10) {
      float u = fuzzyController(d, v, false);
      if (zero_weight_sum) zero_points++;
      Serial.print(';'); Serial.print((int)u);
    }
    Serial.println();
  }
  for (float d = 40; d <= 60; d += 0.5) {
    for (int v = -20; v <= 100; v += 5) {
      fuzzyController(d, v, false);
      if (zero_weight_sum) zero_points++;
    }
  }
  Serial.print(F("POW_KONIEC;punkty_bez_reguly=")); Serial.println(zero_points);
}

void printLog() {
  Serial.println(F("LOG;t_ms;d_cm;v_cms;pwm;kurs_l-p"));
  for (uint8_t i = 0; i < log_n; i++) {
    Serial.print(F("LOG;")); Serial.print(log_buf[i].t);
    Serial.print(';'); Serial.print(log_buf[i].d10 / 10.0, 1);
    Serial.print(';'); Serial.print(log_buf[i].v);
    Serial.print(';'); Serial.print(log_buf[i].m);
    Serial.print(';'); Serial.println(log_buf[i].e);
  }
}

void printSettings() {
  Serial.print(F("opoz_ms=")); Serial.print(loop_delay_ms);
  Serial.print(F(" okno=")); Serial.print(window_cm, 1);
  Serial.print(F(" v_stop=")); Serial.print(v_stop_cms, 0);
  Serial.print(F(" pred=")); Serial.print(prediction);
  Serial.print(F(" przes=")); Serial.print(sensor_offset_cm, 1);
  Serial.print(F(" trym=")); Serial.print(trim);
  Serial.print(F(" kier=")); Serial.print(drive_dir);
  Serial.print(F(" kurs_kp=")); Serial.print(kp_heading, 3);
  Serial.print(F(" kurs_ki=")); Serial.print(ki_heading, 4);
  Serial.print(F(" kurs_kd=")); Serial.print(kd_heading, 3);
  Serial.print(F(" enc_zamiana=")); Serial.print(enc_swap);
  Serial.print(F(" ref_pwm=")); Serial.print(ref_pwm);
  Serial.print(F(" ref_prog=")); Serial.print(ref_threshold_cm, 0);
  Serial.print(F(" reguly=")); Serial.print(rb.name);
  Serial.print(F(" beta=")); Serial.println(beta, 2);
}

void printRuleBaseList() {
  char name[sizeof(rb.name)];
  for (uint8_t n = 0; n < N_RULE_BASES; n++) {
    memcpy_P(name, RULE_BASES[n].name, sizeof(name));
    Serial.print(n == rb_index ? F("* ") : F("  "));
    Serial.print(n); Serial.print(F(": ")); Serial.println(name);
  }
}

bool isRunning() {
  return phase != IDLE && phase != STOPPED;
}

void handleCommand(unsigned char cmd, float value, bool has_value) {
  switch (cmd) {
    case 'g':
      startCountdown(DRIVE);
      Serial.println(F("FUZZY za 5 s (:s; przerywa)"));
      break;
    case 'a':
      if (has_value) ref_pwm = constrain((int)value, MIN_PWM, MAX_PWM);
      startCountdown(REFERENCE);
      Serial.print(F("REF pwm=")); Serial.print(ref_pwm); Serial.println(F(" za 5 s (:s; przerywa)"));
      break;
    case 'h': ref_threshold_cm = value; printSettings(); break;
    case 's':
      stopMotors();
      phase = IDLE;
      Serial.println(F("Stop"));
      break;
    case 'l':
      loop_delay_ms = (unsigned int)constrain(value, 0, 1000);
      printSettings();
      break;
    case 'r':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      singleReading();
      break;
    case 'n':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      readingSeries(has_value ? (int)value : 20);
      break;
    case 'o': sensor_offset_cm = value; printSettings(); break;
    case 'w': window_cm = value; printSettings(); break;
    case 'v': v_stop_cms = value; printSettings(); break;
    case 'p': prediction = (value != 0); printSettings(); break;
    case 'b':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      beta = constrain(value, 0.1, 20.0);
      printSettings();
      break;
    case 'z':
      if (!has_value) { printRuleBaseList(); break; }
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      if (value < 0 || value >= N_RULE_BASES) { Serial.println(F("Nie ma takiej wersji")); printRuleBaseList(); break; }
      selectRuleBase((uint8_t)value);
      printSettings();
      break;
    case 't': trim = (int)value; printSettings(); break;
    case 'd':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      if (!has_value) drive_dir = -drive_dir;
      else drive_dir = (value < 0) ? -1 : 1;
      printSettings();
      break;
    case 'e': kp_heading = constrain(value, 0.0, 50.0); printSettings(); break;
    case 'i': ki_heading = constrain(value, 0.0, 50.0); printSettings(); break;
    case 'j': kd_heading = constrain(value, 0.0, 50.0); printSettings(); break;
    case 'c': {
      if (has_value) {
        if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
        enc_swap = (value != 0);
        printSettings();
        break;
      }
      long l, r;
      encRead(l, r);
      Serial.print(F("ENC;l=")); Serial.print(l);
      Serial.print(F(";p=")); Serial.print(r);
      Serial.print(F(";l-p=")); Serial.println(l - r);
      break;
    }
    case 'f': {
      float d = d_cm;
      if (!isRunning()) {
        d = readDistanceCm();
        if (d == NO_ECHO) { Serial.println(F("FZ;BRAK_ECHA")); break; }
      }
      fuzzyController(d, has_value ? value : (isRunning() ? v_cms : 0.0), true);
      break;
    }
    case 'u': printRuleBase(); break;
    case 'y':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      printSurface();
      break;
    case 'x':
      if (isRunning()) { Serial.println(F("Najpierw :s;")); break; }
      printLog();
      break;
    case 'k': printSettings(); break;
    default:
      Serial.println(F("Nieznana komenda"));
      break;
  }
}

String rx_buf = "";

void handleInput(String input) {
  int start = input.lastIndexOf(':');
  if (start < 0) return;
  input = input.substring(start);
  int delim = input.indexOf(',');
  String command = (delim < 0) ? input.substring(1) : input.substring(1, delim);
  float value = (delim < 0) ? 0 : input.substring(delim + 1).toFloat();
  if (command.length() == 0) return;
  handleCommand(command[0], value, delim >= 0);
}

void pollSerial() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == ';') {
      handleInput(rx_buf);
      rx_buf = "";
    }
    else if (rx_buf.length() < 32) {
      rx_buf += ch;
    }
  }
}

void setup() {
  pinMode(A0, OUTPUT); pinMode(A1, OUTPUT); pinMode(5, OUTPUT);
  pinMode(A2, OUTPUT); pinMode(A3, OUTPUT); pinMode(6, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ENC_LEFT, INPUT);
  pinMode(PIN_ENC_RIGHT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT), encLeftIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), encRightIsr, CHANGE);
  stopMotors();
  selectRuleBase(DEFAULT_RULE_BASE);
  Serial.begin(SERIAL_BAUD);
  delay(100);
  Serial.println(F("sciano-unikacz. :g; start, :s; stop, :l,ms; opoznienie, :u; baza"));
  printSettings();
}

void loop() {
  pollSerial();
  if (phase == COUNTDOWN) { countdownStep(); return; }
  if (!isRunning()) return;
  unsigned long now = millis();
  if ((long)(now - next_tick) >= 0) {
    next_tick += PERIOD_MS;
    if ((long)(now - next_tick) > (long)PERIOD_MS) {
      next_tick = now + PERIOD_MS;
    }
    loopDelay(loop_delay_ms);
    controlStep();
  }
}
