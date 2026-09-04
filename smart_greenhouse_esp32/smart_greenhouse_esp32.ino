#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <BH1750.h>
#include <Adafruit_SHT31.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>

// Pin connections
#define SOIL_PIN   33
#define FAN_PIN    25
#define PUMP_PIN   26
#define LED_PIN    27
#define MIST_PIN   14

// Low power
#define TIME_TO_SLEEP  900
#define S_TO_uS_FACTOR 1000000ULL

int sleepDuration = -1;
bool lowpowerReceived = false;

// LCD
LiquidCrystal_I2C lcd(0x27, 20, 4);

// FAN status
int fanPWM = 0;

// Control variables
unsigned long pumpOffTime = 0;
bool pumpIsActive = false;
bool isManualMode = false;

// MQTT
const char* health_topic = "greenhouse/health";

// Timing
unsigned long lastHealthUpdate = 0;
const long healthInterval = 10000;
unsigned long lastSendTime = 0;
const unsigned long sendInterval = 5000;

// Internal temp
#ifdef __cplusplus
extern "C" {
#endif
uint8_t temprature_sens_read();
#ifdef __cplusplus
}
#endif

// WiFi + MQTT
const char* ssid = "REDACTED";
const char* password = "REDACTED";
const char* mqtt_server = "192.168.1.2";

WiFiClient espClient;
PubSubClient client(espClient);
BH1750 lightMeter;
Adafruit_SHT31 sht31 = Adafruit_SHT31();

// LCD
void updateLCD(float temp, float hum, float lux, float soil) {
  char line[21];
  snprintf(line, sizeof(line), "%-20s", (String("T:") + String(temp,1) + (char)223 + "C  H:" + String(hum,0) + "%").c_str());
  lcd.setCursor(0, 0); lcd.print(line);
  snprintf(line, sizeof(line), "%-20s", (String("L:") + String(lux,0) + " lx S:" + String(soil,0) + "%").c_str());
  lcd.setCursor(0, 1); lcd.print(line);
  snprintf(line, sizeof(line), "%-20s", (String("LED:") + (digitalRead(LED_PIN) ? "ON" : "OFF") + "  MST:" + (digitalRead(MIST_PIN) ? "ON" : "OFF")).c_str());
  lcd.setCursor(0, 2); lcd.print(line);
  snprintf(line, sizeof(line), "%-20s", (String("F:") + String(fanPWM * 100 / 255) + "%" + "  PUMP:" + (digitalRead(PUMP_PIN) ? "ON" : "OFF")).c_str());
  lcd.setCursor(0, 3); lcd.print(line);
}

void writeOutput(int pin, int state) {
  digitalWrite(pin, (state == 1) ? HIGH : LOW);
}

// SYSTEM HEALTH
void sendSystemHealth() {
  unsigned long now = millis();
  if (now - lastHealthUpdate >= healthInterval) {
    lastHealthUpdate = now;
    unsigned long totalSeconds = now / 1000;
    int days = totalSeconds / 86400;
    int hours = (totalSeconds % 86400) / 3600;
    int mins = (totalSeconds % 3600) / 60;
    char uptimeStr[20];
    sprintf(uptimeStr, "%dd %dh %dm", days, hours, mins);
    float tempC = (temprature_sens_read() - 32) / 1.8;

    StaticJsonDocument<200> doc;
    doc["rssi"] = WiFi.RSSI();
    doc["temp"] = round(tempC * 10) / 10.0;
    doc["uptime"] = uptimeStr;
    doc["status"] = "Online";

    char buffer[200];
    serializeJson(doc, buffer);
    client.publish(health_topic, buffer);

    Serial.println("--- System Health ---");
    Serial.printf("Uptime: %s | RSSI: %d | ESP32 Temp: %.1fC\n", uptimeStr, WiFi.RSSI(), tempC);
  }
}

// MQTT CALLBACK
void callback(char* topic, byte* payload, unsigned int length) {
  String msg = "";
  for (int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();
  String topicStr = String(topic);

  Serial.print("\n[MQTT Command] Topic: ");
  Serial.print(topicStr);
  Serial.print(" | Payload: ");
  Serial.println(msg);

  if (topicStr == "gh/lowpower") {
    sleepDuration = msg.toInt();
    lowpowerReceived = true;

    Serial.print("Low power command received: ");
    Serial.println(sleepDuration);

    return;
  }

  int val = msg.toInt();

  if (topicStr == "gh/led") {
    writeOutput(LED_PIN, val);
    Serial.printf("LED changed to: %s\n", val ? "ON" : "OFF");
    client.publish("gh/stat/led", String(val).c_str());
  }
  else if (topicStr == "gh/mist") {
    writeOutput(MIST_PIN, val);
    Serial.printf("Mist changed to: %s\n", val ? "ON" : "OFF");
    client.publish("gh/stat/mist", String(val).c_str());
  }
  else if (topicStr == "gh/fan/pwm") {
    int pwmVal = constrain(val, 0, 255);
    analogWrite(FAN_PIN, pwmVal);
    fanPWM = pwmVal;
    Serial.printf("Fan PWM set to: %d (%d%%)\n", pwmVal, (pwmVal * 100 / 255));
    client.publish("gh/stat/fan", (pwmVal > 0) ? "1" : "0");
  }
  else if (topicStr == "gh/pump/manual") {
    isManualMode = (val == 1);
    pumpIsActive = false;
    digitalWrite(PUMP_PIN, isManualMode ? HIGH : LOW);
    Serial.printf("Pump Manual Mode: %s\n", isManualMode ? "ENABLED (ON)" : "DISABLED (OFF)");
    client.publish("gh/stat/pump", isManualMode ? "1" : "0");
  }
  else if (topicStr == "gh/pump/time") {
    if (!isManualMode) {
      if (val > 0) {
        digitalWrite(PUMP_PIN, HIGH);
        pumpIsActive = true;
        pumpOffTime = millis() + (val * 1000);
        Serial.printf("Pump Timer: ON for %d seconds\n", val);
        client.publish("gh/stat/pump", "1");
      } else {
        digitalWrite(PUMP_PIN, LOW);
        pumpIsActive = false;
        Serial.println("Pump Timer: Forced OFF");
        client.publish("gh/stat/pump", "0");
      }
    } else {
      Serial.println("Ignored Pump Timer: Manual Mode is ON");
    }
  }
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    String clientId = "ESP32_" + String(random(0xffff), HEX);
    if (client.connect(clientId.c_str())) {
      Serial.println("connected");
      client.subscribe("gh/led");
      client.subscribe("gh/mist");
      client.subscribe("gh/fan/pwm");
      client.subscribe("gh/pump/time");
      client.subscribe("gh/pump/manual");
      client.subscribe("gh/lowpower");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\n--- Greenhouse System Starting ---");
  Wire.begin();
  lcd.init();
  lcd.backlight();

  lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);
  sht31.begin(0x44);

  pinMode(LED_PIN, OUTPUT);
  pinMode(MIST_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(PUMP_PIN, OUTPUT);

  digitalWrite(PUMP_PIN, LOW);
  analogWrite(FAN_PIN, 0);

  Serial.print("Connecting to WiFi: "); Serial.println(ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected!");

  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);
  client.setBufferSize(512);
  lcd.clear();
}

// LOOP
void loop() {
  if (!client.connected()) reconnect();
  client.loop();

  if (pumpIsActive && !isManualMode) {
    if (millis() >= pumpOffTime) {
      digitalWrite(PUMP_PIN, LOW);
      pumpIsActive = false;
      Serial.println("Pump Timer expired: PUMP OFF");
      client.publish("gh/stat/pump", "0");
    }
  }

  sendSystemHealth();

  if (millis() - lastSendTime > sendInterval) {
    lastSendTime = millis();

    float lux = lightMeter.readLightLevel();
    float temp = sht31.readTemperature();
    float hum = sht31.readHumidity();
    int rawSoil = analogRead(SOIL_PIN);
    float soilPercent = map(rawSoil, 4095, 0, 0, 100);
    soilPercent = constrain(soilPercent, 0, 100);

    Serial.println("--- Sensors Update ---");
    Serial.printf("Temp: %.1fC | Hum: %.1f%% | Lux: %.1f | Soil: %.0f%% (Raw: %d)\n",
                  temp, hum, lux, soilPercent, rawSoil);

    if (!isnan(temp) && !isnan(hum)) {
      client.publish("gh/sensor/lux", String(lux, 1).c_str());
      client.publish("gh/sensor/temp", String(temp, 1).c_str());
      client.publish("gh/sensor/hum", String(hum, 1).c_str());
      client.publish("gh/sensor/soil", String(soilPercent, 0).c_str());
      updateLCD(temp, hum, lux, soilPercent);

      lowpowerReceived = false;
      sleepDuration = -1;

      unsigned long waitStart = millis();
      while (millis() - waitStart < 7000) {
        client.loop();
        delay(10);
      }

      if (lowpowerReceived) {
        if (sleepDuration > 0) {
          Serial.print("Entering deep sleep for ");
          Serial.print(sleepDuration);
          Serial.println(" seconds");

          writeOutput(LED_PIN, 0);
          writeOutput(MIST_PIN, 0);
          analogWrite(FAN_PIN, 0);
          digitalWrite(PUMP_PIN, LOW);

          StaticJsonDocument<128> doc;
          doc["status"] = "sleeping";
          doc["duration"] = sleepDuration;

          char buffer[128];
          serializeJson(doc, buffer);

          client.publish("gh/stat/lowpower", buffer);
          client.loop();
          delay(500);

          esp_sleep_enable_timer_wakeup((uint64_t)sleepDuration * S_TO_uS_FACTOR);
          esp_deep_sleep_start();
        }

        if (sleepDuration == 0) {
          Serial.println("Low power disabled. ESP32 stays awake.");
        }
      }
    }
  }
}