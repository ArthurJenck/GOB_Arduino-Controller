#include <Wire.h>

// CONFIG
const int16_t ACC_THRESH = 500;
const int16_t GYRO_THRESH = 500;

const long BAUD_RATE = 115200;
const char* CONTROLLER_NAME = "magic-wand";
const unsigned long TICK_INTERVAL = 1000;

String incomingLine;
unsigned long lastTick = 0;

/**
 * Protocol
 */
void sendReady() {
  Serial.print("type:ready__controller:");
  Serial.println(CONTROLLER_NAME);
}

void sendTick() {
  Serial.println("type:alternative__event:tick");
}

/**
 * Serial input
 */
void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      incomingLine.trim();
      if (incomingLine == "type:ping") sendReady();
      incomingLine = "";
    } else if (incomingLine.length() < 64) {
      incomingLine += c;
    }
  }
}

/**
 * Tick
 */
void updateTick() {
  if (millis() - lastTick < TICK_INTERVAL) return;
  lastTick = millis();
  sendTick();
}

/**
 * Lifecycle
 */
void setupSerial() {
  Serial.begin(BAUD_RATE);
  // Wait for the host to open the port.
  while (!Serial && millis() < 2000) {}
}

const uint8_t GYRO_PORT = 0x68;  // 0x69 si AD0 est relié à VCC
const int LED_PIN = 13;
const int TOUCH_SENSOR_PIN = A0;
const int BUTTON_PIN = 9;

int16_t ax, ay, az, gx, gy, gz;
int16_t ax0, ay0, az0, gx0, gy0, gz0;

void readGyro() {
  // Lecture à partir de ACCEL_XOUT_H (0x3B)
  Wire.beginTransmission(GYRO_PORT);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(GYRO_PORT, (uint8_t)14);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read();
  Wire.read();  // température, ignorée
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

void tareGyro() {
  long sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  const int N = 200;
  for (int i = 0; i < 200; i++) {
    readGyro();
    sax += ax;
    say += ay;
    saz += az;
    sgx += gx;
    sgy += gy;
    sgz += gz;
    delay(5);
  }
  ax0 = sax / N;
  ay0 = say / N;
  az0 = saz / N;
  gx0 = sgx / N;
  gy0 = sgy / N;
  gz0 = sgz / N;
}

int16_t deadzone(int16_t v, int16_t thresh) {
  return abs(v) < thresh ? 0 : v;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(TOUCH_SENSOR_PIN, INPUT);
  Wire.begin();

  pinMode(BUTTON_PIN, INPUT);

  // Sortie du mode veille (registre PWR_MGMT_1)
  Wire.beginTransmission(GYRO_PORT);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  setupSerial();
  sendReady();

  delay(500);
  tareGyro();
}

void sendGyro() {
  Serial.print("type:alternative__key:gyro__x:");
  Serial.print(gx);
  Serial.print("__y:");
  Serial.print(gy);
  Serial.print("__z:");
  Serial.println(gz);
  Serial.print("\r\n");
}

void sendAccel() {
  Serial.print("type:alternative__key:accel__x:");
  Serial.print(ax);
  Serial.print("__y:");
  Serial.print(ay);
  Serial.print("__z:");
  Serial.print(az);
  Serial.print("\r\n");
}

int touchValue = 0;
float tension = 0;
float tensionIntensity = 0;
float resistance = 0;

bool prevBtnState = false;

void loop() {
  readSerial();
  updateTick();

  touchValue = analogRead(TOUCH_SENSOR_PIN);
  tension = (touchValue * 5.0) / 1023;
  tensionIntensity = (5.0 - tension) / 10000;
  resistance = tension / tensionIntensity;
  Serial.print("type:alternative__key:squeeze__press:");
  Serial.print(resistance);
  Serial.println("\r\n");
  if (resistance < 20000) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, LOW);
  }

  bool btnState = digitalRead(BUTTON_PIN);
  if (btnState != prevBtnState) {
    Serial.print("type:alternative__key:button__press:");
    Serial.print(btnState);
    Serial.print("\r\n");

    prevBtnState = btnState;
  }

  readGyro();
  ax = deadzone(ax - ax0, ACC_THRESH);
  ay = deadzone(ay - ay0, ACC_THRESH);
  az = deadzone(az - az0, ACC_THRESH);
  gx = deadzone(gx - gx0, GYRO_THRESH);
  gy = deadzone(gy - gy0, GYRO_THRESH);
  gz = deadzone(gz - gz0, GYRO_THRESH);

  sendGyro();
  sendAccel();

  delay(100);
}