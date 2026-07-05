#include <WiFi.h> 
#include <PubSubClient.h> 
#include <Wire.h> 
#include <LiquidCrystal_I2C.h> 
#include <TinyGPS++.h> 
#include <math.h> 
// =============== WIFI =============== 
const char WIFI_SSID = "Nabin"; 
const char WIFI_PASSWORD = "12345678"; 
// =============== MQTT =============== 
const char MQTT_SERVER = "18.208.228.88"; 
const int MQTT_PORT = 1883; 
const char MQTT_TOPIC = "vehicles/CAR001/accidents"; 
// =============== PINS =============== 
#define SDA_PIN 21 
#define SCL_PIN 22 
#define GPS_RX 16 
#define GPS_TX 17 
#define BUTTON_PIN 13 
// =============== MPU =============== 
const int MPU_ADDR = 0x68; 
// Thresholds 
const float ACCEL_THRESHOLD = 1.5; 
const float GYRO_THRESHOLD = 40.0; 
// =============== OBJECTS =============== 
LiquidCrystal_I2C lcd(0x27, 16, 2); 
TinyGPSPlus gps; 
HardwareSerial gpsSerial(1); 
WiFiClient espClient; 
PubSubClient mqttClient(espClient); 
// =============== SETUP =============== 
void setup() { 
Serial.begin(115200); 
delay(1000); 
pinMode(BUTTON_PIN, INPUT_PULLUP); 
Wire.begin(SDA_PIN, SCL_PIN); 
gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX); 
lcd.init(); 
lcd.backlight(); 
lcd.print("ESP32 Starting"); 
Serial.println("System Starting..."); 
delay(1500); 
setupMPU6050(); 
lcd.clear(); 
lcd.print("System Ready"); 
Serial.println("System Ready"); 
} 
// =============== LOOP =============== 
void loop() { 

// === GPS BACKGROUND === 
while (gpsSerial.available() > 0) { 
gps.encode(gpsSerial.read()); 
} 
// Show GPS status every 3 sec 
static unsigned long lastGPS = 0; 
if (millis() - lastGPS > 3000) { 
lastGPS = millis(); 
Serial.print("GPS chars: "); 
Serial.print(gps.charsProcessed()); 
Serial.print(" | Satellites: "); 
Serial.print(gps.satellites.value()); 
Serial.print(" | Fix: "); 
Serial.println(gps.location.isValid() ? "YES" : "NO"); 
if (gps.location.isValid()) { 
Serial.print("Lat: "); 
Serial.println(gps.location.lat(), 6); 
Serial.print("Lng: "); 
Serial.println(gps.location.lng(), 6); 
} else { 
Serial.println("GPS waiting... go near window/outdoor"); 
} 
} 
// === SENSOR === 
float accelG, gyroDPS; 
readMPU6050(accelG, gyroDPS); 
Serial.print("Accel: "); 
Serial.print(accelG); 
Serial.print(" g | Gyro: "); 
Serial.print(gyroDPS); 
Serial.println(" deg/s"); 
// === ACCIDENT DETECTION === 
if (accelG > ACCEL_THRESHOLD && gyroDPS > GYRO_THRESHOLD) { 
Serial.println(">>> ACCIDENT DETECTED <<<"); 
lcd.clear(); 
lcd.print("Accident"); 
lcd.setCursor(0, 1); 
lcd.print("Detected"); 
delay(1000); 
// Countdown 
 
bool cancelled = countdownCancel(); 
 
if (cancelled) { 
  Serial.println("Alert Cancelled"); 
 
  lcd.clear(); 
  lcd.print("Alert Cancelled"); 
  delay(2000); 
 
  lcd.clear(); 
  lcd.print("System Ready"); 
}  
else { 
  Serial.println("Accident Confirmed"); 
 
  lcd.clear(); 
  lcd.print("Reading GPS"); 
 
  double lat = 0.0, lng = 0.0; 
  readGPS(lat, lng); 
 
  Serial.print("Final Lat: "); 
  Serial.println(lat, 6); 
  Serial.print("Final Lng: "); 
  Serial.println(lng, 6); 
 
  // Connect WiFi 
  lcd.clear(); 
  lcd.print("WiFi..."); 
  Serial.println("Connecting WiFi..."); 
  connectWiFi(); 
 
  // Connect MQTT 
  lcd.clear(); 
  lcd.print("MQTT..."); 
  Serial.println("Connecting MQTT..."); 
  connectMQTT(); 
 
  // Send alert 
  lcd.clear(); 
  lcd.print("Sending..."); 
  Serial.println("Sending alert..."); 
 
  publishAccident(lat, lng); 
 
  lcd.clear(); 
  lcd.print("Alert Sent"); 
  Serial.println("Alert Sent"); 
 
  delay(3000); 
 
  lcd.clear(); 
  lcd.print("System Ready"); 
} 
} 

delay(10); // ~100 Hz 
} 
// =============== MPU SETUP =============== 
void setupMPU6050() { 
Wire.beginTransmission(MPU_ADDR); 
Wire.write(0x6B); 
Wire.write(0); 
Wire.endTransmission(true); 
Serial.println("MPU6050 Initialized"); 
} 
// =============== READ MPU =============== 
void readMPU6050(float &accelG, float &gyroDPS) { 
Wire.beginTransmission(MPU_ADDR); 
Wire.write(0x3B); 
Wire.endTransmission(false); 
Wire.requestFrom(MPU_ADDR, 14, true); 
int16_t AcX = Wire.read() << 8 | Wire.read(); 
int16_t AcY = Wire.read() << 8 | Wire.read(); 
int16_t AcZ = Wire.read() << 8 | Wire.read(); 
Wire.read(); Wire.read(); 
int16_t GyX = Wire.read() << 8 | Wire.read(); 
int16_t GyY = Wire.read() << 8 | Wire.read(); 
int16_t GyZ = Wire.read() << 8 | Wire.read(); 
float ax = AcX / 16384.0; 
float ay = AcY / 16384.0; 
float az = AcZ / 16384.0; 
accelG = sqrt((ax ax) + (ay ay) + (az * az)); 
float gx = GyX / 131.0; 
float gy = GyY / 131.0; 
float gz = GyZ / 131.0; 
gyroDPS = sqrt((gx gx) + (gy gy) + (gz * gz)); 
} 
// =============== COUNTDOWN =============== 
bool countdownCancel() { 

lcd.clear(); 
lcd.setCursor(0, 1); 
lcd.print("Press Button"); 
for (int i = 20; i > 0; i--) { 
lcd.setCursor(0, 0); 
lcd.print("Alert in "); 
lcd.print(i); 
lcd.print("s   "); 
Serial.print("Countdown: "); 
Serial.print(i); 
Serial.print(" | Button: "); 
Serial.println(digitalRead(BUTTON_PIN) == LOW ? "PRESSED" : "WAIT"); 
for (int j = 0; j < 10; j++) { 
if (digitalRead(BUTTON_PIN) == LOW) { 
delay(300); 
return true; 
} 
delay(100); 
} 
} 
return false; 
} 
// =============== READ GPS =============== 
void readGPS(double &lat, double &lng) { 
unsigned long start = millis(); 
while (millis() - start < 30000) { 
while (gpsSerial.available()) { 
gps.encode(gpsSerial.read()); 
} 
if (gps.location.isValid()) { 
lat = gps.location.lat(); 
lng = gps.location.lng(); 
Serial.println("GPS FIX OK"); 
return; 
} 
} 

Serial.println("GPS NOT FOUND"); 
lat = 0; 
lng = 0; 
} 
// =============== WIFI =============== 
void connectWiFi() { 
WiFi.begin(WIFI_SSID, WIFI_PASSWORD); 
while (WiFi.status() != WL_CONNECTED) { 
delay(500); 
Serial.print("."); 
} 
Serial.println("\nWiFi Connected"); 
} 
// =============== MQTT =============== 
void connectMQTT() { 
mqttClient.setServer(MQTT_SERVER, MQTT_PORT); 
while (!mqttClient.connected()) { 
Serial.println("Connecting MQTT..."); 
if (mqttClient.connect("ESP32_CAR001")) { 
Serial.println("MQTT Connected"); 
} else { 
delay(2000); 
} 
} 
} 
// =============== SEND ALERT =============== 
void publishAccident(double lat, double lng) { 
String payload = "{"; 
payload += ""vehicleId":"CAR001","; 
payload += ""status":"Accident Detected","; 
payload += ""latitude":" + String(lat, 6) + ","; 
payload += ""longitude":" + String(lng, 6); 
payload += "}"; 
Serial.println("Payload:"); 
Serial.println(payload); 
mqttClient.publish(MQTT_TOPIC, payload.c_str()); 
}