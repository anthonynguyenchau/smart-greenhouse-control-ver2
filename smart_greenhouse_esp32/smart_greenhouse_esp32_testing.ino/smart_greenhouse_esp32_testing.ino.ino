#include <WiFi.h>
#include <PubSubClient.h>
#include <DHTesp.h>


// --- Định nghĩa chân (Pinout) ---
#define pinDATA 32     // Cảm biến DHT22
#define SOL_H 33       // Cảm biến Độ ẩm đất
#define PR 35          // Cảm biến Ánh sáng
#define LED_B 21       // Đèn
#define PUMP 18        // Máy bơm
#define VENT 23        // Quạt
#define HUMIDIFIER 19  // Phun sương (Chính là cái HUMID bạn bị lỗi)

DHTesp dht;

// --- Thông tin mạng ---
const char* ssid = "REDACTED";  
const char* password = "REDACTED"; 
const char* mqtt_server = "test.mosquitto.org";
const char* mqtt_id = "ESP32_GH_Final_V3"; 

WiFiClient espclient;
PubSubClient client(espclient);

unsigned long lastSendTime = 0; 
const unsigned long sendInterval = 5000; 
RTC_DATA_ATTR int low_power_mode = 0;

// --- Hàm xử lý lệnh ---
void callback(char* topic, byte* payload, unsigned int length) {
    String message = "";
    for (int i = 0; i < length; i++) {
        message += (char)payload[i];
    }
    Serial.print("Nhan lenh: "); Serial.println(message);
    int command = message.toInt();
    
    if (command == 21) digitalWrite(LED_B, HIGH);
    else if (command == 20) digitalWrite(LED_B, LOW);
    else if (command == 31) digitalWrite(PUMP, HIGH);
    else if (command == 30) digitalWrite(PUMP, LOW);
    else if (command == 41) digitalWrite(HUMIDIFIER, HIGH);
    else if (command == 40) digitalWrite(HUMIDIFIER, LOW);
    else if (command == 51) digitalWrite(VENT, HIGH);
    else if (command == 50) digitalWrite(VENT, LOW);
    else if (command == 1) low_power_mode = 1;
    else if (command == 0) low_power_mode = 0;
}

void setup() {
    // --- CHỐNG RESET (DÒNG ĐẦU TIÊN) ---
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); 
    
    Serial.begin(115200);
    delay(1000); 

    Serial.println("\n--- HE THONG KHOI DONG ---");

    pinMode(LED_B, OUTPUT); digitalWrite(LED_B, LOW);
    pinMode(PUMP, OUTPUT); digitalWrite(PUMP, LOW);
    pinMode(HUMIDIFIER, OUTPUT); digitalWrite(HUMIDIFIER, LOW);
    pinMode(VENT, OUTPUT); digitalWrite(VENT, LOW);

    pinMode(SOL_H, INPUT);
    pinMode(PR, INPUT);
    dht.setup(pinDATA, DHTesp::DHT22);

    Serial.print("Ket noi WiFi: ");
    Serial.println(ssid);
    WiFi.begin(ssid, password);

    int retry = 0;
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
        retry++;
        if (retry > 20) { 
            Serial.println("\nWiFi Failed. Chay Offline."); 
            break; 
        }
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi OK!");
        client.setServer(mqtt_server, 1883);
        client.setCallback(callback);
    }
}

void reconnect() {
    if (WiFi.status() == WL_CONNECTED && !client.connected()) {
        if (client.connect(mqtt_id)) {
            client.subscribe("commandgh");
            client.publish("ESPstatus", "Ready");
        } else {
            delay(2000);
        }
    }
}

void loop() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!client.connected()) reconnect();
        client.loop();
    }

    if (millis() - lastSendTime >= sendInterval) {
        lastSendTime = millis();

        float t = dht.getTemperature();
        float h = dht.getHumidity();
        int rawSoil = analogRead(SOL_H);
        int soilPercent = map(rawSoil, 0, 4095, 100, 0); 
        int rawLight = analogRead(PR);

        Serial.print("T:"); Serial.print(t);
        Serial.print(" H:"); Serial.print(h);
        Serial.print(" Soil:"); Serial.print(soilPercent);
        Serial.print(" Light:"); Serial.println(rawLight);

        if (client.connected()) {
            if (!isnan(t)) client.publish("tempg", String(t).c_str());
            if (!isnan(h)) client.publish("humg", String(h).c_str());
            client.publish("shumg", String(soilPercent).c_str());
            client.publish("luxg", String(rawLight).c_str());
        }

        if (low_power_mode == 1) {
            Serial.println(">>> NGU DONG 1 PHUT <<<");
            esp_sleep_enable_timer_wakeup(60 * 1000000);
            esp_deep_sleep_start();
        }
    }
}