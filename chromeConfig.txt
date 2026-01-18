#include <Servo.h>


// константы
#define DIR_R 4
#define PWM_R 5
#define DIR_L 7
#define PWM_L 6

#define TRIG 12
#define ECHO 11

#define SERVO_UP 10
#define SERVO_GRAB 9

#define ENC_R 2
#define ENC_L 3

#define LIGHT_L A3
#define LIGHT_R A2

#define KP 1
#define KD 1

#define KP_LEN 1

#define ENC_MAX 1500
#define WHEEL_LEN 23.56
#define BASE_LEN 0.1744

#define LIGHT_L_MIN 280
#define LIGHT_L_MAX 981

#define LIGHT_R_MIN 82
#define LIGHT_R_MAX 700


#define spid 65 // общая скорость


// переменные
Servo servo_grab;
Servo servo_up;

volatile unsigned int cnt_l = 0;
volatile unsigned int cnt_r = 0;

bool places[5] = {false, false, false, false, false};
int places_cnt = 0;

// энкодеры
void encL() {
  cnt_l ++;
}

void encR() {
  cnt_r ++;
}

// датчики линии
int lightL() {
  return min(max(map(analogRead(LIGHT_L), LIGHT_L_MIN, LIGHT_L_MAX, 100, 0), 0), 100);
}

int lightR() {
  return min(max(map(analogRead(LIGHT_R), LIGHT_R_MIN, LIGHT_R_MAX, 100, 0), 0), 100);
}

// датчик растояния
bool dist() {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  uint32_t us = pulseIn(ECHO, HIGH);

  return (us / 58.2) < 20;
}


// сервоприводы
void grab(bool use) {
  if (use)
    servo_grab.write(0);
  else
    servo_grab.write(180);
  delay(1500);

}
void up(bool use) {
  return;
  if (use)
    servo_up.write(0);
  else
    servo_up.write(140);
  delay(1500);
}


//управление моторами
void motorPower(int L, int R) {
  digitalWrite(DIR_L, L < 0);
  digitalWrite(DIR_R, R > 0);
  analogWrite(PWM_L, constrain(abs(L), 0, 255));
  analogWrite(PWM_R, constrain(abs(R), 0, 255));
}

void motorStop() {
  for (int i = 0; i < 100; i++) {
    motorPower(255 * (i % 2 ? 1 : -1), 255 * (i % 2 ? 1 : -1));
    delay(1);
  }
  motorPower(0, 0);
}

void moveLen(int speed, int len) {
  int len_cnt = len * ENC_MAX / WHEEL_LEN;
  cnt_l = 0;
  cnt_r = 0;

  while ((cnt_l + cnt_r) / 2 < len_cnt) {
    int p = (cnt_r - cnt_l) * KP_LEN * (speed > 0 ? 1 : -1);
    motorPower(speed + p, speed - p);
  }
  motorStop();
}


void moveTurn(int speed, int ang, int dist = 10) {
  moveLen(speed, dist);

  int ang_cnt = abs(ang) * BASE_LEN * ENC_MAX / WHEEL_LEN;
  cnt_l = 0;
  cnt_r = 0;

  while ((cnt_l + cnt_r) / 2 < ang_cnt) {
    int p = (cnt_r - cnt_l) * KP_LEN;
    motorPower( (ang > 0 ? 1 : -1) * (speed + p), (ang > 0 ? -1 : 1) * (speed - p) );
  }
  motorStop();
}


void moveLine(int speed, int cnt = 1) {
  for (int i = 0; i < cnt; i++) {
    int last_e = 0;
    while (lightL() < 80 or lightR() < 80) {
      int e = (lightR() - lightL());
      int pd = (e * KP + (e - last_e) * KD) * speed / 255;
      last_e = e;
      motorPower(speed + pd, speed - pd);
    }
    motorStop();
    if (i < cnt - 1) {
      moveLen(speed, 5);
    }
  }
  motorStop();
}
void moveLineLen(int speed, int len) {
  int len_cnt = len * ENC_MAX / WHEEL_LEN;
  cnt_l = 0;
  cnt_r = 0;
  int last_e = 0;

  while ((cnt_l + cnt_r) / 2 < len_cnt) {
    int e = (lightR() - lightL());
    int pd = (e * KP + (e - last_e) * KD) * speed / 255;
    last_e = e;
    motorPower(speed + pd, speed - pd);
  }
  motorStop();
}

void setup() {
  Serial.begin(115200);

  servo_grab.attach(SERVO_GRAB);
  servo_up.attach(SERVO_UP);

  pinMode(DIR_L, OUTPUT);
  pinMode(PWM_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  pinMode(PWM_R, OUTPUT);

  pinMode(LIGHT_L, INPUT);
  pinMode(LIGHT_R, INPUT);
  //  pinMode(SHARP, INPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), encL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), encR, CHANGE);


  grab(false);
  up(true);
  moveLine(spid, 1);
  findCubs();
  moveTurn(spid, 180);
  moveLen(-spid, 12);
  int pos;
  for (places_cnt = places_cnt; places_cnt != 0; places_cnt--) {
    pos = firstPart();
    //
    moveLine(spid, 1);
    moveTurn(spid, 90);
    moveLen(-spid, 12);
    secondPart(pos);
    if (places_cnt != 1) {
      moveLine(spid, 1);
      moveTurn(spid, 90);
      moveLen(-spid, 12);
    }
  }
  delay(3000);
  moveTurn(spid, -90);
  moveLine(spid, 5);
}

void loop() {
  //  Serial.print(analogRead(LIGHT_L));
  //  Serial.print(" ");
  //  Serial.println(analogRead(LIGHT_R));
  //  Serial.print(lightL());
  //  Serial.print(" ");
  //  Serial.println(lightR());
  Serial.println(dist());
  delay(200);
}

void findCubs() {
  for (int i = 0; i < 4; i++) {
    Serial.print(i);
    moveLen(spid, 3);
    if (dist()) {
      places[i] = true;
      places_cnt++;
      delay(2000);
    }
    moveLen(spid, 2);
    moveLine(spid, 1);
    Serial.println(i);
  }
  Serial.println("END FIND");
  if (dist()) {
    places[4] = true;
    delay(2000);
  }
  Serial.println("FULL END FIND");
}

int firstPart () {
  int pos = 0;
  for (int i = 4; i >= 0; i--) {
    moveLine(spid, 1);
    if (places[i]) {
      pos = i;
      places[i] = false;
      places_cnt--;
      break;
    }
    moveLen(spid, 5);
  }
  moveTurn(spid, -90);
  moveLen(-spid, 3);
  up(false);
  moveLen(spid, 7);
  grab(true);
  up(true);

  moveLen(-spid, 4);

  if (pos == 4) {
    moveTurn(spid, 180);
  }
  else {
    moveTurn(spid, -90, 0);
    moveLine(spid, 4 - pos);
    moveTurn(spid, -90);
  }

  return pos;
}
//
void secondPart (int pos) {
  moveLine(spid, pos + 1);
  moveTurn(spid, -90);
  up(false);
  moveLen(spid, 4);
  grab(false);

  up(true);

  moveLen(-spid, 4);
  if (pos == 0) {
    moveTurn(spid, 180, 0);
  }
  else {
    moveTurn(spid, -90, 0);
    moveLine(spid, pos);
    moveTurn(spid, -90);
  }
}
