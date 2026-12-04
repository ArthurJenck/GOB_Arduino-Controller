#include <Wire.h>

/**
* Config
*/
// AXIS
const long BAUD_RATE = 115200;
const char* CONTROLLER_NAME = "magic-wand";

// Thresholds
const int16_t GYRO_THRESH = 15;
const unsigned long SQUEEZE_LED_THRESH = 50000;

// Intervals
const unsigned long TICK_INTERVAL = 1000;
const unsigned long GYRO_INTERVAL = 20;
const unsigned long SQUEEZE_INTERVAL = 100;

// Pins
const int LED_PIN = 13;
const int TOUCH_SENSOR_PIN = A0;
const int BUTTON_PIN = 9;
const uint8_t GYRO_ADDR = 0x68;  // 0x69 if AD0 is linked with VCC

// Global state
String incomingLine;
int16_t ax, ay, az, gx, gy, gz;
int16_t gx0, gy0, gz0;
unsigned long lastTick = 0;
unsigned long lastGyroUpdate = 0;
unsigned long lastSqueezeUpdate = 0;
bool prevBtnState = false;
const int TARE_COUNT = 200;
const unsigned long TENSION_RESISTOR = 10000;

/**
 * Lifecycle
 */
void setupSerial() {
  Serial.begin(BAUD_RATE);
  // Wait for the host to open the port.
  while (!Serial && millis() < 2000) {}
}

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

void updateTick() {
  if (millis() - lastTick < TICK_INTERVAL) return;
  lastTick = millis();
  sendTick();
}

/**
 * Sending
 */
void sendReady() {
  Serial.print("type:ready__controller:");
  Serial.println(CONTROLLER_NAME);
}

void sendTick() {
  Serial.println("type:alternative__event:tick");
}

void sendVec3(const char* key, int16_t x, int16_t y, int16_t z) {
  Serial.print("type:alternative__key:");
  Serial.print(key);
  Serial.print("__x:");
  Serial.print(x);
  Serial.print("__y:");
  Serial.print(y);
  Serial.print("__z:");
  Serial.println(z);
}

void sendButton(bool btnState) {
  Serial.print("type:alternative__key:button__press:");
  Serial.println(btnState);
}

void sendSqueeze(float resistance) {
  Serial.print("type:alternative__key:squeeze__resistance:");
  Serial.println(resistance);
}

/**
 * Sensor functions
 */
void updateSensors() {
  updateButton();

  if (millis() - lastSqueezeUpdate >= SQUEEZE_INTERVAL) {
    updateTension();
    lastSqueezeUpdate = millis();
  }

  if (millis() - lastGyroUpdate >= GYRO_INTERVAL) {
    updateGyro();
    lastGyroUpdate = millis();
  }
}

void updateTension() {
  int touchValue = analogRead(TOUCH_SENSOR_PIN);
  float tension = (touchValue * 5.0) / 1023;
  float tensionIntensity = (5.0 - tension) / TENSION_RESISTOR;
  float resistance = tension / tensionIntensity;

  sendSqueeze(resistance);

  if (resistance < SQUEEZE_LED_THRESH) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, LOW);
  }
}

void updateButton() {
  bool btnState = digitalRead(BUTTON_PIN);
  if (btnState != prevBtnState) {
    sendButton(btnState);
    prevBtnState = btnState;
  }
}

void wakeGyro() {
  Wire.begin();
  // Exiting sleep mode (PWR_MGMT_1 registry)
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();  // filter approx. 44 Hz
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(0x1B);
  Wire.write(0x10);
  Wire.endTransmission();  // gyro approx. 1000 °/s
}

void readGyro() {
  // Reading from ACCEL_XOUT_H (0x3B)
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(GYRO_ADDR, (uint8_t)14);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read();
  Wire.read();  // temperature, ignored
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
}

void tareGyro() {
  long sgx = 0, sgy = 0, sgz = 0;
  for (int i = 0; i < TARE_COUNT; i++) {
    readGyro();
    sgx += gx;
    sgy += gy;
    sgz += gz;
    delay(5);
  }
  gx0 = sgx / TARE_COUNT;
  gy0 = sgy / TARE_COUNT;
  gz0 = sgz / TARE_COUNT;
}

void updateGyro() {
  readGyro();

  gx = calibrate(gx, gx0, GYRO_THRESH);
  gy = calibrate(gy, gy0, GYRO_THRESH);
  gz = calibrate(gz, gz0, GYRO_THRESH);

  sendVec3("gyro", gx, gy, gz);
  sendVec3("accel", ax, ay, az);
}

int16_t calibrate(int16_t raw, int16_t offset, int16_t thresh) {
  long value = constrain((long)raw - offset, -32768, 32767);
  return abs(value) < thresh ? 0 : value;
}

/**
* Main
*/
void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(TOUCH_SENSOR_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT);

  wakeGyro();

  setupSerial();
  sendReady();

  delay(500);
  tareGyro();
}

void loop() {
  readSerial();
  updateTick();
  updateSensors();
}