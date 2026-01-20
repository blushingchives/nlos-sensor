#include <Wire.h>
#include "Arduino.h"
#include <ArduinoJson.h>
#include <WiFiS3.h>
#include <ArduinoHttpClient.h>
#include <config.h>

WiFiClient wifi; // Use WiFiClient for HTTP, WiFiSSLClient for HTTPS
 HttpClient client = HttpClient(wifi, SERVER_ADDRESS, PORT);

const int MPUPin = 104;
int16_t AcX,AcY,AcZ,Tmp,GyX,GyY,GyZ;
int16_t lastAcX,lastAcY,lastAcZ,lastGyX,lastGyY,lastGyZ;

// Motion detection thresholds
const int ACCEL_THRESHOLD = 150;  // Accelerometer change threshold
const int GYRO_THRESHOLD = 1000;   // Gyroscope change threshold

const int ledPin = 2;   // The pin the LED is connected to

// Track last 50 motion detections
bool motionHistory[50] = {false};
int historyIndex = 0;
const int MOTION_THRESHOLD_PERCENT = 66;  // 66% threshold for status change
bool currentStatus = false;  // Current motion status (false = stationary, true = motion)
bool ledToggle = true;
const int ledTogglePin = 3;
void  setup(){
  Serial.println("Starting...");
  randomSeed(analogRead(0));

  pinMode(ledTogglePin, OUTPUT);
  pinMode(ledPin, OUTPUT);
  Serial.begin(9600);

  Serial.println("Connecting to WiFi...");
  WiFi.begin(SSID, PASSWORD);

  while (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0,0,0,0)) {
    delay(1000);
    Serial.print(".");
  }

  Serial.println("\nConnected to WiFi!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  Wire.begin();
  delay(100);

  Serial.println("Scanning I2C bus...");
  bool found = false;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C device found at 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      found = true;
    }
  }

  if (!found) {
    Serial.println("No I2C devices found!");
    Serial.println("Check wiring:");
    Serial.println("  SDA -> A4 (Uno) or 20 (Mega)");
    Serial.println("  SCL -> A5 (Uno) or 21 (Mega)");
    Serial.println("  VCC -> 3.3V or 5V");
    Serial.println("  GND -> GND");
  }

  Serial.println("\nTesting MPU6050 at 0x68...");
  Wire.beginTransmission(MPUPin);
  byte error = Wire.endTransmission();

  if (error == 0) {
    Serial.println("MPU6050 found at 0x68!");
    Wire.beginTransmission(MPUPin);
    Wire.write(0x6B);
    Wire.write(0);
    Wire.endTransmission(true);
    delay(100);

    // Set accelerometer full-scale range to ±8g
    Wire.beginTransmission(MPUPin);
    Wire.write(0x1C);  // ACCEL_CONFIG register
    Wire.write(0x00);  // ±8g (0x00=±2g, 0x08=±4g, 0x10=±8g, 0x18=±16g)
    Wire.endTransmission(true);
    delay(100);

    // Set gyroscope full-scale range to ±500°/s
    Wire.beginTransmission(MPUPin);
    Wire.write(0x1B);  // GYRO_CONFIG register
    Wire.write(0x00);  // ±500°/s (0x00=±250°/s, 0x08=±500°/s, 0x10=±1000°/s, 0x18=±2000°/s)
    Wire.endTransmission(true);
    delay(100);

    // Initialize baseline readings
    Wire.beginTransmission(MPUPin);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPUPin,14,true);
    lastAcX=Wire.read()<<8|Wire.read();
    lastAcY=Wire.read()<<8|Wire.read();
    lastAcZ=Wire.read()<<8|Wire.read();
    Tmp=Wire.read()<<8|Wire.read();
    lastGyX=Wire.read()<<8|Wire.read();
    lastGyY=Wire.read()<<8|Wire.read();
    lastGyZ=Wire.read()<<8|Wire.read();

    Serial.println("\n=== Motion Detection Active ===\n");
  } else {
    Serial.println("MPU6050 not found at 0x68");
    Serial.println("If device found at 0x69, change MPU=0x69 in code");
  }
}

void  loop(){
  if (ledToggle) {
    digitalWrite(ledTogglePin, HIGH);
  }else{
    digitalWrite(ledTogglePin, LOW);
  }
  ledToggle = !ledToggle;

  Wire.beginTransmission(MPUPin);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPUPin,14,true);
  AcX=Wire.read()<<8|Wire.read();
  AcY=Wire.read()<<8|Wire.read();
  AcZ=Wire.read()<<8|Wire.read();
  Tmp=Wire.read()<<8|Wire.read();
  GyX=Wire.read()<<8|Wire.read();
  GyY=Wire.read()<<8|Wire.read();
  GyZ=Wire.read()<<8|Wire.read();

  // Display sensor values
  // Serial.print("Accel: X="); Serial.print(AcX);
  // Serial.print(" Y="); Serial.print(AcY);
  // Serial.print(" Z="); Serial.print(AcZ);
  // Serial.print(" | Gyro: X="); Serial.print(GyX);
  // Serial.print(" Y="); Serial.print(GyY);
  // Serial.print(" Z="); Serial.println(GyZ);
  // Serial.println();

  // Calculate the change from last reading
  int16_t deltaAcX = abs(AcX - lastAcX);
  int16_t deltaAcY = abs(AcY - lastAcY);
  int16_t deltaAcZ = abs(AcZ - lastAcZ);
  int16_t deltaGyX = abs(GyX - lastGyX);
  int16_t deltaGyY = abs(GyY - lastGyY);
  int16_t deltaGyZ = abs(GyZ - lastGyZ);
  
  // Check if motion detected
  bool motionDetected = (deltaAcX > ACCEL_THRESHOLD ||
                         deltaAcY > ACCEL_THRESHOLD ||
                         deltaAcZ > ACCEL_THRESHOLD ||
                         deltaGyX > GYRO_THRESHOLD ||
                         deltaGyY > GYRO_THRESHOLD ||
                         deltaGyZ > GYRO_THRESHOLD);

  if (motionDetected) {
    Serial.print("*** MOTION DETECTED *** ");
    digitalWrite(ledPin, HIGH);
  } else {
    Serial.print("--- Stationary --- ");
    digitalWrite(ledPin, LOW);
  }


  // Create JSON document
  JsonDocument doc;

  // Add sensor data to JSON
  doc["sensor_id"] = SENSOR_ID;
  doc["event_id"] = String(random());
  doc["raw_acx"] = AcX;
  doc["raw_acy"] = AcY;
  doc["raw_acz"] = AcZ;
  doc["raw_gcx"] = GyX;
  doc["raw_gcy"] = GyY;
  doc["raw_gcz"] = GyZ;
  doc["delta_acx"] = deltaAcX;
  doc["delta_acy"] = deltaAcY;
  doc["delta_acz"] = deltaAcZ;
  doc["delta_gcx"] = deltaGyX;
  doc["delta_gcy"] = deltaGyY;
  doc["delta_gcz"] = deltaGyZ;

  // Serialize JSON to string
  String jsonPayload;
  serializeJson(doc, jsonPayload);

  // Print JSON for debugging
  // Serial.println("\nJSON Payload:");
  // Serial.println(jsonPayload);

  // Send POST request (uncomment when WiFi is enabled)
  
  Serial.println("\nMaking POST request...");
  client.beginRequest();
  client.post("/submit"); // Replace with your actual endpoint
  client.sendHeader("Content-Type", "application/json");
  client.sendHeader("Content-Length", jsonPayload.length());
  client.beginBody();
  client.print(jsonPayload);
  client.endRequest();

  // Read the response
  // int statusCode = client.responseStatusCode();
  // String response = client.responseBody();

  // Serial.print("Status code: ");
  // Serial.println(statusCode);
  // Serial.print("Response: ");
  // Serial.println(response);
  

  // Display sensor values
  // Serial.print("Accel: X="); Serial.print(AcX);
  // Serial.print(" Y="); Serial.print(AcY);
  // Serial.print(" Z="); Serial.print(AcZ);
  // Serial.print(" | Gyro: X="); Serial.print(GyX);
  // Serial.print(" Y="); Serial.print(GyY);
  // Serial.print(" Z="); Serial.println(GyZ);
  // Serial.println();

  // Update last readings
  lastAcX = AcX;
  lastAcY = AcY;
  lastAcZ = AcZ;
  lastGyX = GyX;
  lastGyY = GyY;
  lastGyZ = GyZ;

  delay(200);

  // Wire.beginTransmission(MPUPin);
  // Wire.write(0x3B);
  // Wire.endTransmission(false);
  // Wire.requestFrom(MPUPin,14,true);
  // AcX=Wire.read()<<8|Wire.read();
  // AcY=Wire.read()<<8|Wire.read();
  // AcZ=Wire.read()<<8|Wire.read();
  // Tmp=Wire.read()<<8|Wire.read();
  // GyX=Wire.read()<<8|Wire.read();
  // GyY=Wire.read()<<8|Wire.read();
  // GyZ=Wire.read()<<8|Wire.read();

  // // Calculate the change from last reading
  // int16_t deltaAcX = abs(AcX - lastAcX);
  // int16_t deltaAcY = abs(AcY - lastAcY);
  // int16_t deltaAcZ = abs(AcZ - lastAcZ);
  // int16_t deltaGyX = abs(GyX - lastGyX);
  // int16_t deltaGyY = abs(GyY - lastGyY);
  // int16_t deltaGyZ = abs(GyZ - lastGyZ);
  
  // // Check if motion detected
  // bool motionDetected = (deltaAcX > ACCEL_THRESHOLD ||
  //                        deltaAcY > ACCEL_THRESHOLD ||
  //                        deltaAcZ > ACCEL_THRESHOLD ||
  //                        deltaGyX > GYRO_THRESHOLD ||
  //                        deltaGyY > GYRO_THRESHOLD ||
  //                        deltaGyZ > GYRO_THRESHOLD);

  // // Store in history (circular buffer)
  // motionHistory[historyIndex] = motionDetected;
  // historyIndex = (historyIndex + 1) % 50;

  // // Count motion detections in last 50 readings
  // int motionCount = 0;
  // for (int i = 0; i < 50; i++) {
  //   if (motionHistory[i]) {
  //     motionCount++;
  //   }
  // }

  // // Calculate percentage
  // int motionPercent = (motionCount * 100) / 50;
  // int stationaryPercent = 100 - motionPercent;

  // // Update status only if threshold is met
  // if (motionPercent > MOTION_THRESHOLD_PERCENT) {
  //   currentStatus = true;  // Change to motion
  // } else if (stationaryPercent > MOTION_THRESHOLD_PERCENT) {
  //   currentStatus = false;  // Change to stationary
  // }
  // // If neither exceeds 66%, maintain current status

  // // Display motion status based on current status
  // if (currentStatus) {
  //   Serial.print("*** MOTION DETECTED *** ");
  //   digitalWrite(ledPin, HIGH);
  // } else {
  //   Serial.print("--- Stationary --- ");
  //   digitalWrite(ledPin, LOW);
  // }

  // Serial.print("[");
  // Serial.print(motionCount);
  // Serial.print("/50 detections - ");
  // Serial.print(motionPercent);
  // Serial.println("%]");

  // // Create JSON document
  // JsonDocument doc;

  // // Add sensor data to JSON
  // doc["sensor_id"] = sensorId;
  // doc["event_id"] = String(random());
  // doc["raw_acx"] = AcX;
  // doc["raw_acy"] = AcY;
  // doc["raw_acz"] = AcZ;
  // doc["raw_gcx"] = GyX;
  // doc["raw_gcy"] = GyY;
  // doc["raw_gcz"] = GyZ;
  // doc["delta_acx"] = deltaAcX;
  // doc["delta_acy"] = deltaAcY;
  // doc["delta_acz"] = deltaAcZ;
  // doc["delta_gcx"] = deltaGyX;
  // doc["delta_gcy"] = deltaGyY;
  // doc["delta_gcz"] = deltaGyZ;

  // // Serialize JSON to string
  // String jsonPayload;
  // serializeJson(doc, jsonPayload);

  // // Print JSON for debugging
  // // Serial.println("\nJSON Payload:");
  // // Serial.println(jsonPayload);

  // // Send POST request (uncomment when WiFi is enabled)
  
  // Serial.println("\nMaking POST request...");
  // client.beginRequest();
  // client.post("/submit"); // Replace with your actual endpoint
  // client.sendHeader("Content-Type", "application/json");
  // client.sendHeader("Content-Length", jsonPayload.length());
  // client.beginBody();
  // client.print(jsonPayload);
  // client.endRequest();

  // // // Read the response
  // // int statusCode = client.responseStatusCode();
  // // String response = client.responseBody();

  // // Serial.print("Status code: ");
  // // Serial.println(statusCode);
  // // Serial.print("Response: ");
  // // Serial.println(response);
  

  // // Display sensor values
  // // Serial.print("Accel: X="); Serial.print(AcX);
  // // Serial.print(" Y="); Serial.print(AcY);
  // // Serial.print(" Z="); Serial.print(AcZ);
  // // Serial.print(" | Gyro: X="); Serial.print(GyX);
  // // Serial.print(" Y="); Serial.print(GyY);
  // // Serial.print(" Z="); Serial.println(GyZ);
  // // Serial.println();

  // // Update last readings
  // lastAcX = AcX;
  // lastAcY = AcY;
  // lastAcZ = AcZ;
  // lastGyX = GyX;
  // lastGyY = GyY;
  // lastGyZ = GyZ;

  // delay(200);
}