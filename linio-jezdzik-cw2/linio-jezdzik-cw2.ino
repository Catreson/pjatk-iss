#include "TRSensors.h"

const int pins[6] = {A0, A1, 5, A2, A3, 6};
const int MOTOR_RIGHT = 0;
const int MOTOR_LEFT = 1;
const int FRONT = 0;
const int BACK = 1;
const int MIN_PWM = 120;
const int MAX_PWM = 255;
const uint8_t LOST_TICKS = 4;
uint8_t lost_count = 0;

const uint8_t NUM_SENSORS = 5;
const int SETPOINT = 2000;
const int LOST_LIMIT = 2000;
const int BROKEN_SENSOR = -1;
const unsigned int MIN_CAL_SPAN = 69;
TRSensors trs = TRSensors();
unsigned int sensor_values[NUM_SENSORS];
bool calibrated = false;

float kp = 1.0;
float ki = 0.0;
float kd = 7.0;
int base_speed = 180;
const float I_MAX = 80;
const int WHEEL_MIN = 0;
float i_term = 0;
int prev_error = 0;
bool first_step = true;

const unsigned long PERIOD_MS = 10;
unsigned long next_tick = 0;

const int SEARCH_PWM = 120;
const unsigned long SEARCH_TIMEOUT_MS = 3000;
const unsigned long CAL_MS = 6000;
const unsigned long SWING_MS = 400;
unsigned long search_start = 0;
int search_dir = 1;

enum Mode { IDLE, FOLLOW, SEARCH };
Mode mode = IDLE;

String rx_buf = "";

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

int readLinePos() {
  static int last_pos = 0;
  trs.readCalibrated(sensor_values);
  unsigned long avg = 0;
  unsigned int sum = 0;
  bool on_line = false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int value = sensor_values[i];
    value = 1000 - value;
    sensor_values[i] = value;
    if (value > 300) {
      on_line = true;
    }
    if (value > 50) {
      avg += (long)value * (i * 1000);
      sum += value;
    }
  }
  if (!on_line) {
    if (last_pos < SETPOINT) return -1;
    return (NUM_SENSORS - 1) * 1000 + 1;
  }
  last_pos = avg / sum;
  return last_pos;
}

int readError() {
  int pos = readLinePos();
  return pos - SETPOINT;
}

bool lineLost(int e) {
  return e > LOST_LIMIT || e < -LOST_LIMIT;
}

void pidReset() {
  i_term = 0;
  first_step = true;
  lost_count = 0;
}

int pidStep(int error) {
  float p_term = kp * error;
  i_term += ki * error;
  i_term = constrain(i_term, -I_MAX, I_MAX);
  if (first_step) {
    prev_error = error;
    first_step = false;
  }
  float d_term = kd * (error - prev_error);
  prev_error = error;
  return (int)(p_term + i_term + d_term);
}

int deadzoneComp(int speed) {
  if (speed == 0) return 0;
  int mag = map(abs(speed), 1, MAX_PWM, MIN_PWM, MAX_PWM);
  return (speed > 0) ? mag : -mag;
}

void applyCorrection(int u) {
  int left = constrain(base_speed + u, WHEEL_MIN, MAX_PWM);
  int right = constrain(base_speed - u, WHEEL_MIN, MAX_PWM);
  setWheels(deadzoneComp(left), deadzoneComp(right));
}

void startSearch(int e) {
  pidReset();
  search_dir = (e > 0) ? 1 : -1;
  search_start = millis();
  mode = SEARCH;
  Serial.println("Szukanie linii");
}

void searchStep() {
  int s = search_dir * SEARCH_PWM;
  setWheels(s, -s);
}

void controlStep() {
  int e = readError();
  if (mode == FOLLOW) {
    if (lineLost(e)) {
      if (++lost_count >= LOST_TICKS) {
        startSearch(e);
        searchStep();
      }
      return;
    }
    lost_count = 0;
    applyCorrection(pidStep(e));
  }
  else if (mode == SEARCH) {
    if (!lineLost(e)) {
      pidReset();
      mode = FOLLOW;
      Serial.println("Linia znaleziona");
      applyCorrection(pidStep(e));
      return;
    }
    if (millis() - search_start > SEARCH_TIMEOUT_MS) {
      stopMotors();
      mode = IDLE;
      Serial.println("Nie znaleziono linii stop");
      return;
    }
    searchStep();
  }
}

void calibrateSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    trs.calibratedMin[i] = 1023;
    trs.calibratedMax[i] = 0;
  }
  Serial.println("Kalibracja");
  unsigned long t0 = millis();
  unsigned long next_flip = t0 + SWING_MS / 2;
  int dir = 1;
  while (millis() - t0 < CAL_MS) {
    if (millis() >= next_flip) {
      dir = -dir;
      next_flip += SWING_MS;
    }
    setWheels(dir * SEARCH_PWM, -dir * SEARCH_PWM);
    trs.calibrate();
  }
  stopMotors();

  calibrated = true;
  Serial.print("min: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(trs.calibratedMin[i]); Serial.print(' ');
  }
  Serial.println();
  Serial.print("max: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(trs.calibratedMax[i]); Serial.print(' ');
  }
  Serial.println();
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (i == BROKEN_SENSOR) continue;
    if (trs.calibratedMax[i] < trs.calibratedMin[i] + MIN_CAL_SPAN) {
      calibrated = false;
      Serial.print("Czujnik "); Serial.print(i); Serial.println(" bez zakresu - powtorz :c;");
    }
  }
  if (calibrated) {
    Serial.println("Kalibracja ok");
  }
}

void printSettings() {
  Serial.print("kp="); Serial.print(kp, 3);
  Serial.print("ki="); Serial.print(ki, 4);
  Serial.print("kd="); Serial.print(kd, 3);
  Serial.print("base="); Serial.println(base_speed);
}

void handleCommand(unsigned char cmd, float value) {
  switch (cmd) {
    case 'c':
      stopMotors();
      mode = IDLE;
      delay(10000);
      calibrateSensors();
      break;
    case 'g':
      if (!calibrated) {
        Serial.println("Najpierw kalibracja (:c;)");
        break;
      }
      pidReset();
      mode = FOLLOW;
      next_tick = millis();
      Serial.println("Start");
      break;
    case 's':
      stopMotors();
      mode = IDLE;
      Serial.println("Stop");
      break;
    case 'r': {
      unsigned int raw[NUM_SENSORS];
      trs.AnalogRead(raw);
      Serial.print("raw: ");
      for (int i = 0; i < NUM_SENSORS; i++) {
        Serial.print(raw[i]); Serial.print(' ');
      }
      if (calibrated) {
        int e = readError();
        Serial.print(" line: ");
        for (int i = 0; i < NUM_SENSORS; i++) {
          Serial.print(sensor_values[i]);
          Serial.print(' ');
        }
        Serial.print(" e: "); Serial.print(e);
      }
      Serial.println();
      break;
    }
    case 'p': kp = value; printSettings(); break;
    case 'i': ki = value; printSettings(); break;
    case 'd': kd = value; printSettings(); break;
    case 'b':
      base_speed = (int)value;
      if (base_speed < MIN_PWM) {
        Serial.println("Uwaga: base ponizej martwej strefy");
      }
      printSettings();
      break;
    case 'k': printSettings(); break;
    default:
      Serial.println("Nieznana komenda");
      break;
  }
}

void handleInput(String input) {
  int start = input.lastIndexOf(':');
  if (start < 0) return;
  input = input.substring(start);
  int delim = input.indexOf(',');
  String command = (delim < 0) ? input.substring(1) : input.substring(1, delim);
  float value = (delim < 0) ? 0 : input.substring(delim + 1).toFloat();
  if (command.length() == 0) return;
  handleCommand(command[0], value);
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
  stopMotors();
  Serial.begin(9600);
  delay(100);
  Serial.println("linio-jezdzik. :c; kalibracja, :g; start, :s; stop");
  printSettings();
}

void loop() {
  pollSerial();
  if (mode == IDLE) return;
  unsigned long now = millis();
  if ((long)(now - next_tick) >= 0) {
    next_tick += PERIOD_MS;
    if ((long)(now - next_tick) > (long)PERIOD_MS) {
      next_tick = now + PERIOD_MS;
    }
    controlStep();
  }
}
