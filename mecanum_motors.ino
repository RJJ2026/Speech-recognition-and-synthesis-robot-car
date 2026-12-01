// Cytron MOTION 2350 Pro mecanum firmware (Arduino IDE, arduino-pico core).
// Receives lines "vx vy w\n", each -1..1: forward, strafe right, spin clockwise.
// M1 = front left, M2 = front right, M3 = rear left, M4 = rear right.
#include <Arduino.h>

const int PIN_A[4] = {8, 10, 12, 14};
const int PIN_B[4] = {9, 11, 13, 15};
const int INVERT[4] = {1, 1, 1, 1};       // use -1 for a wheel that runs backwards
const unsigned long TIMEOUT_MS = 1000;     // stop if the Pi goes quiet

char line[64];
size_t len = 0;
unsigned long lastCommand = 0;

void setMotor(int i, float speed) {
  speed *= INVERT[i];
  int duty = (int)(fabsf(speed) * 255);
  analogWrite(PIN_A[i], speed > 0 ? duty : 0);
  analogWrite(PIN_B[i], speed < 0 ? duty : 0);
}

void drive(float vx, float vy, float w) {
  float s[4] = {vx + vy + w, vx - vy - w, vx - vy + w, vx + vy - w};
  float scale = 1.0f;
  for (int i = 0; i < 4; i++) scale = max(scale, fabsf(s[i]));
  for (int i = 0; i < 4; i++) setMotor(i, s[i] / scale);
}

void handleLine() {
  float vx, vy, w;
  if (sscanf(line, "%f %f %f", &vx, &vy, &w) == 3 &&
      isfinite(vx) && isfinite(vy) && isfinite(w)) {
    drive(constrain(vx, -1.0f, 1.0f), constrain(vy, -1.0f, 1.0f),
          constrain(w, -1.0f, 1.0f));
    lastCommand = millis();
  } else {
    drive(0, 0, 0);
  }
}

void setup() {
  analogWriteFreq(10000);
  analogWriteRange(255);
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_A[i], OUTPUT);
    pinMode(PIN_B[i], OUTPUT);
  }
  drive(0, 0, 0);
  Serial.begin(115200);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[len] = '\0';
      handleLine();
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
  if (millis() - lastCommand > TIMEOUT_MS) drive(0, 0, 0);
}
