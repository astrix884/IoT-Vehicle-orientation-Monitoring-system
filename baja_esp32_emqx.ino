#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <mpu6050.h>
#include <math.h>

// =====================================================
//  BAJA SAE - ESP32 + MPU6050 + EMQX CLOUD
//  Sensor processing: 100 Hz
//  MQTT publishing:   1 Hz
// =====================================================

// ---------- Wi-Fi credentials ----------
const char* WIFI_SSID = "Airtel_suya_5090";
const char* WIFI_PASSWORD = "air74815";

// ---------- EMQX Cloud credentials ----------
const char* MQTT_HOST = "tca978aa.ala.eu-central-1.emqxsl.com";
const int MQTT_PORT = 8883;
const char* MQTT_USER = "suyash1";
const char* MQTT_PASS = "suy@sh#04";

const char* MQTT_TOPIC = "baja/esp32/telemetry";

// ---------- MPU6050 ----------
#define MPU_ADDRESS 0x68

const float GRAVITY = 9.80665f;
const float ACCEL_SCALE = 16384.0f;  // +/-2g
const unsigned long SAMPLE_INTERVAL_US = 10000UL; // 100 Hz
const unsigned long MQTT_INTERVAL_MS = 1000UL;    // 1 Hz

const float ACCEL_FILTER_HZ = 20.0f;
const float COMPLEMENTARY_TAU = 0.49f;
const float ANGLE_DEADBAND = 0.5f;
const float ACCEL_DEADBAND = 0.10f;

// DigiCert Global Root G2 certificate from your example.
// Keep the certificate exactly as supplied by your broker configuration.
const char* ROOT_CA = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=

-----END CERTIFICATE-----
)EOF";

WiFiClientSecure secureClient;
PubSubClient mqtt(secureClient);

// Sensor values
float rawAX, rawAY, rawAZ;
float rawGX, rawGY, rawGZ;
float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;

// Calibration offsets
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float rollZero = 0, pitchZero = 0;

// Orientation in radians
float roll = 0, pitch = 0, yaw = 0;

// Filtered linear acceleration in m/s^2
float filteredAX = 0, filteredAY = 0, filteredAZ = 0;

// Timing
unsigned long previousSampleUs = 0;
unsigned long lastPublishMs = 0;
unsigned long lastWiFiAttemptMs = 0;
unsigned long lastMQTTAttemptMs = 0;

float wrapRadians(float value) {
  while (value > PI) value -= 2.0f * PI;
  while (value < -PI) value += 2.0f * PI;
  return value;
}

float wrapDegrees(float value) {
  while (value > 180.0f) value -= 360.0f;
  while (value < -180.0f) value += 360.0f;
  return value;
}

float cleanAngle(float value) {
  value = wrapDegrees(value);
  return (fabsf(value) < ANGLE_DEADBAND) ? 0.0f : value;
}

float cleanAcceleration(float value) {
  return (fabsf(value) < ACCEL_DEADBAND) ? 0.0f : value;
}

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  if (Wire.endTransmission() != 0) {
    Serial.printf("I2C write error at register 0x%02X\n", reg);
  }
}

void configureMPU6050() {
  writeRegister(0x6B, 0x00); // Wake up
  delay(100);
  writeRegister(0x1A, 0x03); // DLPF
  writeRegister(0x19, 0x09); // 100 Hz sample rate
  writeRegister(0x1B, 0x00); // Gyro +/-250 deg/s
  writeRegister(0x1C, 0x00); // Accel +/-2g
  delay(100);
}

void calibrateSensor() {
  Serial.println("\nMPU6050 calibration");
  Serial.println("Keep the IMU FLAT and COMPLETELY STILL for calibration.");
  delay(3000);

  const int samples = 1000;
  double sumAX = 0, sumAY = 0, sumAZ = 0;
  double sumGX = 0, sumGY = 0, sumGZ = 0;

  for (int i = 0; i < samples; i++) {
    readAccelData(MPU_ADDRESS, rawAX, rawAY, rawAZ);
    readGyroData(MPU_ADDRESS, rawGX, rawGY, rawGZ);

    float gx, gy, gz;
    rawGyroToDPS(rawGX, rawGY, rawGZ, gx, gy, gz);

    sumAX += rawAX;
    sumAY += rawAY;
    sumAZ += rawAZ;
    sumGX += gx;
    sumGY += gy;
    sumGZ += gz;
    delay(5);
  }

  accelOffsetX = sumAX / samples;
  accelOffsetY = sumAY / samples;
  accelOffsetZ = (sumAZ / samples) - ACCEL_SCALE;

  gyroOffsetX = sumGX / samples;
  gyroOffsetY = sumGY / samples;
  gyroOffsetZ = sumGZ / samples;

  readAccelData(MPU_ADDRESS, rawAX, rawAY, rawAZ);
  rawAccelToGForce(
    rawAX - accelOffsetX,
    rawAY - accelOffsetY,
    rawAZ - accelOffsetZ,
    accelX, accelY, accelZ
  );

  rollZero = atan2f(accelY, accelZ);
  pitchZero = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ));

  roll = 0;
  pitch = 0;
  yaw = 0;

  Serial.println("Calibration complete. Initial roll/pitch/yaw reference set to zero.");
}

void connectWiFiIfNeeded() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastWiFiAttemptMs >= 10000UL || lastWiFiAttemptMs == 0) {
    lastWiFiAttemptMs = now;
    Serial.println("Starting/retrying Wi-Fi connection...");
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void connectMQTTIfNeeded() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;

  unsigned long now = millis();
  if (now - lastMQTTAttemptMs < 5000UL && lastMQTTAttemptMs != 0) return;
  lastMQTTAttemptMs = now;

  char clientId[48];
  snprintf(clientId, sizeof(clientId), "BAJA_ESP32_%llX",
           (unsigned long long)ESP.getEfuseMac());

  Serial.print("Connecting to EMQX... ");
  if (mqtt.connect(clientId, MQTT_USER, MQTT_PASS)) {
    Serial.println("connected");
  } else {
    Serial.printf("failed, MQTT state = %d\n", mqtt.state());
  }
}

void updateIMU() {
  unsigned long nowUs = micros();
  if ((unsigned long)(nowUs - previousSampleUs) < SAMPLE_INTERVAL_US) return;

  float dt = (nowUs - previousSampleUs) / 1000000.0f;
  previousSampleUs = nowUs;
  if (dt <= 0.0f || dt > 0.03f) return;

  readAccelData(MPU_ADDRESS, rawAX, rawAY, rawAZ);
  readGyroData(MPU_ADDRESS, rawGX, rawGY, rawGZ);

  rawAccelToGForce(
    rawAX - accelOffsetX,
    rawAY - accelOffsetY,
    rawAZ - accelOffsetZ,
    accelX, accelY, accelZ
  );

  rawGyroToDPS(rawGX, rawGY, rawGZ, gyroX, gyroY, gyroZ);
  gyroX -= gyroOffsetX;
  gyroY -= gyroOffsetY;
  gyroZ -= gyroOffsetZ;

  float accelRoll = atan2f(accelY, accelZ);
  float accelPitch = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ));
  accelRoll = wrapRadians(accelRoll - rollZero);
  accelPitch = wrapRadians(accelPitch - pitchZero);

  float p = gyroX * PI / 180.0f;
  float q = gyroY * PI / 180.0f;
  float r = gyroZ * PI / 180.0f;

  float cp = cosf(pitch);
  if (fabsf(cp) < 0.05f) cp = (cp >= 0) ? 0.05f : -0.05f;

  float sr = sinf(roll), cr = cosf(roll), sp = sinf(pitch);

  float rollRate = p + q * sr * sp / cp + r * cr * sp / cp;
  float pitchRate = q * cr - r * sr;
  float yawRate = (q * sr + r * cr) / cp;

  float alpha = COMPLEMENTARY_TAU / (COMPLEMENTARY_TAU + dt);
  float predictedRoll = roll + rollRate * dt;
  float predictedPitch = pitch + pitchRate * dt;

  roll = alpha * predictedRoll +
         (1.0f - alpha) * (predictedRoll + wrapRadians(accelRoll - predictedRoll));
  pitch = alpha * predictedPitch +
          (1.0f - alpha) * (predictedPitch + wrapRadians(accelPitch - predictedPitch));
  yaw = wrapRadians(yaw + yawRate * dt); // No magnetometer: yaw drifts over time.

  float gravityX = -sinf(pitch);
  float gravityY = sinf(roll) * cosf(pitch);
  float gravityZ = cosf(roll) * cosf(pitch);

  float linearAX = (accelX - gravityX) * GRAVITY;
  float linearAY = (accelY - gravityY) * GRAVITY;
  float linearAZ = (accelZ - gravityZ) * GRAVITY;

  float rc = 1.0f / (2.0f * PI * ACCEL_FILTER_HZ);
  float filterAlpha = dt / (rc + dt);

  filteredAX += filterAlpha * (linearAX - filteredAX);
  filteredAY += filterAlpha * (linearAY - filteredAY);
  filteredAZ += filterAlpha * (linearAZ - filteredAZ);
}

void publishTelemetry() {
  if (!mqtt.connected()) return;

  float ax = cleanAcceleration(filteredAX);
  float ay = cleanAcceleration(filteredAY);
  float az = cleanAcceleration(filteredAZ);
  float rollDeg = cleanAngle(roll * 180.0f / PI);
  float pitchDeg = cleanAngle(pitch * 180.0f / PI);
  float yawDeg = cleanAngle(yaw * 180.0f / PI);

  char payload[384];
  snprintf(payload, sizeof(payload),
    "{\"device\":\"BAJA_ESP32\",\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
    "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"uptime_ms\":%lu}",
    ax, ay, az, rollDeg, pitchDeg, yawDeg,
    gyroX, gyroY, gyroZ, millis()
  );

  if (mqtt.publish(MQTT_TOPIC, payload)) {
    Serial.print("MQTT -> ");
    Serial.println(payload);
  } else {
    Serial.println("MQTT publish failed");
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Wire.begin();
  Wire.setClock(400000);

  wakeSensor(MPU_ADDRESS);
  configureMPU6050();
  calibrateSensor();

  secureClient.setCACert(ROOT_CA);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWiFiAttemptMs = millis();

  previousSampleUs = micros();
  lastPublishMs = millis();

  Serial.println("\nBAJA IMU + EMQX telemetry ready");
  Serial.println("IMU sampling: 100 Hz | MQTT publish: 1 Hz");
  Serial.print("Topic: ");
  Serial.println(MQTT_TOPIC);
}

void loop() {
  connectWiFiIfNeeded();
  connectMQTTIfNeeded();

  // Always service MQTT frequently; do not return early from loop().
  mqtt.loop();

  // Keep sensor filtering at 100 Hz even though publishing is once per second.
  updateIMU();

  unsigned long nowMs = millis();
  if (nowMs - lastPublishMs >= MQTT_INTERVAL_MS) {
    lastPublishMs = nowMs;
    publishTelemetry();
  }

  delay(1); // Yield to ESP32 Wi-Fi tasks; sensor sampling remains time-based.
}
