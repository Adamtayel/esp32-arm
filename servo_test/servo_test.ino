// Multi-servo sweep test for ESP32 (Arduino core 2.x, no extra library needed).
// Wiring on the expansion board, each servo plug on its own header row:
//   brown -> G, red -> V (yellow jumper on 5V), orange -> S
//   servos on D13, D2 and D4
// The servos move one after another (0 -> 180 -> 0), so you can see
// each one is alive, then all together. Angles are printed on Serial (115200).

const int PINS[] = {13, 2, 4};
const int N = sizeof(PINS) / sizeof(PINS[0]);
const int FREQ_HZ = 50;        // standard servo frame: 20 ms
const int RES_BITS = 16;       // 0..65535 duty
const int MIN_US = 500;        // pulse width at 0 degrees (SG90)
const int MAX_US = 2400;       // pulse width at 180 degrees (SG90)

uint32_t angleToDuty(int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, MIN_US, MAX_US);
  return (uint32_t)us * 65535UL / 20000UL;
}

void writeServo(int i, int deg) { ledcWrite(i, angleToDuty(deg)); }

void sweep(int i) {  // i = -1 means all servos together
  for (int a = 0; a <= 180; a += 2) {
    for (int k = 0; k < N; k++) if (i < 0 || k == i) writeServo(k, a);
    delay(15);
  }
  delay(300);
  for (int a = 180; a >= 0; a -= 2) {
    for (int k = 0; k < N; k++) if (i < 0 || k == i) writeServo(k, a);
    delay(15);
  }
  delay(300);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("SERVO TEST start: D13, D2, D4");
  for (int k = 0; k < N; k++) {
    ledcSetup(k, FREQ_HZ, RES_BITS);
    ledcAttachPin(PINS[k], k);
    writeServo(k, 90);
  }
  delay(500);
}

void loop() {
  for (int k = 0; k < N; k++) {
    Serial.printf("servo on D%d: 0 -> 180 -> 0\n", PINS[k]);
    sweep(k);
  }
  Serial.println("all servos together");
  sweep(-1);
}
