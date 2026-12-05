int pins[6] = {A0, A1, 5, A2, A3, 6};
int MOTOR_RIGHT = 0;
int MOTOR_LEFT = 1;
int TURN_L = 0;
int TURN_R = 1;
int FRONT = 0;
int BACK = 1;
volatile int target_left = 0, dir_left = 0;
volatile int target_right = 0, dir_right = 0;
volatile int count_right = 0, count_left = 0;
int MINIMUM = 100;
unsigned int SERIAL_SPEED = 9600;
unsigned short DEFAULT_PWM = 180;
unsigned short MIN_PWM = 120;
unsigned short MAX_PWM = 255;
float K_P = 7.0;
float K_I = 0.1;
float err_integral = 0;
void readTargets(int &tr, int &tl) {
 noInterrupts();
 tr = target_right;
 tl = target_left;
 interrupts();
}
unsigned int clampPwm(float v) {
 if (v < MIN_PWM) return MIN_PWM;
 if (v > MAX_PWM) return MAX_PWM;
 return (unsigned int)v;
}
void turnMotorsBlocking(int angle) {
 angle = angle/15;
 int turn = angle >= 0;
 angle = angle > 0 ? angle : -angle;
 noInterrupts();
 target_left = angle;
 target_right = angle;
 interrupts();
 int dir = 1;
 if (turn) {
   dir = 0;
 }
 moveMotor(MOTOR_LEFT, dir, 110);
 moveMotor(MOTOR_RIGHT, !dir, 110);
 int tr, tl;
 readTargets(tr, tl);
 while (tr > 0 || tl > 0) {
   delay(10);
   readTargets(tr, tl);
 }
}
unsigned int adjustSpeed(int base_pwm) {
 int tr, tl;
 readTargets(tr, tl);
 float err = tl - tr;
 err_integral += err;
 err_integral = constrain(err_integral, -500, 500);
 float corr = K_P * err + K_I * err_integral;
 unsigned int target_pwm_left = clampPwm(base_pwm + corr);
 unsigned int target_pwm_right = clampPwm(base_pwm - corr);
 return (target_pwm_right << 8) + target_pwm_left;
}
void moveMotor(int motor, int dir, int pwm) {
 if (motor == MOTOR_RIGHT) {
   dir_right = dir;
 }
 else {
   dir_left = dir;
 }
 digitalWrite(pins[0+motor*3], dir); digitalWrite(pins[1+motor*3], !(dir)); analogWrite(pins[2+motor*3], pwm);
}
void moveDistanceBlocking(int dist, int pwm) {
 int pwm_left = pwm;
 int pwm_right = pwm;
 int dir = dist >= 0;
 dist = dist > 0 ? dist : -dist;
 noInterrupts();
 target_right = dist;
 target_left = dist;
 interrupts();
 err_integral = 0;
 moveMotor(MOTOR_RIGHT, dir, pwm);
 moveMotor(MOTOR_LEFT, dir, pwm);
 int tr, tl;
 readTargets(tr, tl);
 while (tr > 0 || tl > 0) {
   unsigned int combined_pwm = adjustSpeed(pwm);
   pwm_right = combined_pwm >> 8;
   pwm_left = combined_pwm & 0x00FF;
   noInterrupts();
   if (target_right > 0) {
     moveMotor(MOTOR_RIGHT, dir, pwm_right);
   }
   if (target_left > 0) {
     moveMotor(MOTOR_LEFT, dir, pwm_left);
   }
   interrupts();
   delay(10);
   readTargets(tr, tl);
 }
}
void manageRight() {
 count_right++;
 target_right--;
 if (target_right <= 0) {
   moveMotor(MOTOR_RIGHT, FRONT, 0);
 }
}
void manageLeft() {
 count_left++;
 target_left--;
 if (target_left <= 0) {
   moveMotor(MOTOR_LEFT, FRONT, 0);
 }
}

void setup() {
 pinMode(A0, OUTPUT); pinMode(A1, OUTPUT); pinMode(5, OUTPUT);
 pinMode(A2, OUTPUT); pinMode(A3, OUTPUT); pinMode(6, OUTPUT);
 pinMode(2, INPUT); pinMode(3, INPUT);
 attachInterrupt(0, manageRight, RISING);
 attachInterrupt(1, manageLeft, RISING);
 Serial.begin(SERIAL_SPEED);
 delay(100);
 Serial.println("Uruchomienie robota!");
 delay(2000);
}

void handleCommand(unsigned char cmd, int value){

}

void loop() {
  if (Serial.available() > 0) {
  String input = Serial.readStringUntil(';');
  int start = input.lastIndexOf(':');
  input = input.substring(start);
  int delim = input.indexOf(',');
  String command = input.substring(1, delim);
  String value_raw = input.substring(delim+1);
  int value = value_raw.toInt();
  unsigned char command_byte = command[0];

  Serial.println("Command: " + command + " value: " + value);
   switch (command_byte) {
     case 'm':
       moveDistanceBlocking(value, DEFAULT_PWM);
       Serial.println("Wykonano ruch");
     break;
     case 't':
       turnMotorsBlocking(value);
       Serial.println("Wykonano obrot");
     break;
     case 'd':
      delay(value*1000);
     break;
     case 's':

     break ;
   }
  }
  delay(3000);
  target_left=0;
  target_right=0;
}
