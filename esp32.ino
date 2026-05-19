#include <WiFi.h>
#include <PubSubClient.h>

// ================= WIFI CONFIG =================
const char* ssid = "CongKien";
const char* password = "12345678"; // Nhớ điền mật khẩu WiFi nếu có nhé!

// ================= MQTT BROKER CONFIG =================
// Đã set đúng IP 192.168.0.100 theo máy tính của bạn
//IPAddress mqtt_server(192, 168, 0, 110);
// 172.20.10.4
IPAddress mqtt_server(172,20,10,4);
const int mqtt_port = 1883;

// ================= MQTT TOPIC =================
const char* topic_direction = "robot/car1/direction";
const char* topic_status    = "robot/car1/status";
const char* topic_command = "robot/car1/command";

// ================= UART STM32 -> ESP32 =================
// STM32 TX USART6 (PC6/PA11) ---> ESP32 GPIO16
#define ESP32_RX_PIN 16
#define ESP32_TX_PIN 17








// UART frame từ STM32: AA [0/1/2] BB
#define FRAME_HEADER 0xAA
#define FRAME_FOOTER 0xBB

// UART1 của ESP32
HardwareSerial STM32Serial(1);

// ================= OBJECT =================
WiFiClient espClient;
PubSubClient client(espClient);

// ================= UART STATE =================
uint8_t uartState = 0;
uint8_t receivedAction = 0;

// ================= TIMER =================
unsigned long lastStatusTime = 0;
unsigned long lastMqttRetry = 0;

void mqtt_callback(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, topic_command) == 0) {
    char cmd = (char)payload[0];
    
    if (cmd == '1') {
      Serial.println("[MQTT] Nhan lenh DUNG (1)! Truyen xuong STM32...");
      STM32Serial.write('1'); // Bắn xuống STM32
    } 
    else if (cmd == '0') {
      Serial.println("[MQTT] Nhan lenh CHAY (0)! Truyen xuong STM32...");
      STM32Serial.write('0');
    }
  }
}
// ================= WIFI CONNECT =================
void setup_wifi() {
  Serial.println();
  Serial.println("===== WIFI CONNECT =====");
  Serial.print("SSID: ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  int retry = 0;

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    retry++;

    if (retry > 40) {
      Serial.println();
      Serial.println("[WIFI] Ket noi that bai, restart ESP32...");
      ESP.restart();
    }
  }

  Serial.println();
  Serial.println("[WIFI] Connected OK");
  Serial.print("[WIFI] ESP32 IP: ");
  Serial.println(WiFi.localIP());

  Serial.print("[WIFI] Gateway: ");
  Serial.println(WiFi.gatewayIP());

  Serial.print("[MQTT] Broker IP: ");
  Serial.println(mqtt_server);
}

// ================= MQTT CONNECT =================
void reconnect_mqtt() {
  if (client.connected()) return;
  if (millis() - lastMqttRetry < 2000) return;
  
  lastMqttRetry = millis();

  Serial.println();
  Serial.print("[MQTT] Connecting... ");

  String clientId = "ESP32_CAR_";
  clientId += String(random(0xffff), HEX);

  bool ok = client.connect(clientId.c_str());

  if (ok) {
    Serial.println("OK");
    client.publish(topic_status, "esp32 online");
    client.subscribe(topic_command);
    Serial.println("[MQTT] Published: esp32 online");
  } else {
    Serial.print("FAILED, state = ");
    Serial.println(client.state());
  }
}

// ================= MQTT PUBLISH DIRECTION =================
void publishDirection(uint8_t action) {
  if (!client.connected()) {
    Serial.println("[MQTT] Chua ket noi broker, bo qua publish");
    return;
  }

  // Cập nhật: Cho phép cả action = 0 (Đi thẳng)
  if (action > 2) {
    Serial.print("[MQTT] Action khong hop le: ");
    Serial.println(action);
    return;
  }

  char payload[2];
  payload[0] = action + '0';   // 0 -> '0', 1 -> '1', 2 -> '2'
  payload[1] = '\0';

  bool ok = client.publish(topic_direction, payload);

  if (ok) {
    Serial.print("[MQTT] Sent direction: ");
    Serial.println(payload);
  } else {
    Serial.println("[MQTT] Publish direction failed");
  }
}

// ================= STATUS LOOP =================
void publishStatusLoop() {
  if (!client.connected()) return;

  if (millis() - lastStatusTime >= 3000) {
    lastStatusTime = millis();
    client.publish(topic_status, "esp32 running");
    // Tạm thời tắt dòng print Status để Serial Monitor đỡ trôi nhanh khi debug UART
    // Serial.println("[MQTT] Status: esp32 running"); 
  }
}

// ================= READ UART FROM STM32 =================
void readSTM32() {
  while (STM32Serial.available()) {
    uint8_t b = STM32Serial.read();

    switch (uartState) {
      case 0:
        // Doi HEADER 0xAA
        if (b == FRAME_HEADER) {
          uartState = 1;
        }
        break;

      case 1:
        // Nhan DATA: 0, 1 hoac 2
        receivedAction = b;
        uartState = 2;
        break;

      case 2:
        // Doi FOOTER 0xBB
        if (b == FRAME_FOOTER) {
          if (receivedAction == 0) {
            Serial.println("[UART] STM32 gui: 0 - Di thang");
            publishDirection(0);
          } else if (receivedAction == 1) {
            Serial.println("[UART] STM32 gui: 1 - Re trai");
            publishDirection(1);
          } else if (receivedAction == 2) {
            Serial.println("[UART] STM32 gui: 2 - Re phai");
            publishDirection(2);
          } else {
            Serial.print("[UART] DATA rac: ");
            Serial.println(receivedAction);
          }
        } else {
          Serial.println("[UART] Frame loi: Khong thay FOOTER 0xBB");
        }
        uartState = 0;
        break;
    }
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(9600);
  delay(1500);

  Serial.println();
  Serial.println("=================================");
  Serial.println("ESP32 UART 9600 -> MQTT START");
  Serial.println("=================================");

  // Kéo lên để giảm nhiễu chân RX
  pinMode(ESP32_RX_PIN, INPUT_PULLUP);

  // UART nhận từ STM32 dùng baudrate 9600
  STM32Serial.begin(9600, SERIAL_8N1, ESP32_RX_PIN, ESP32_TX_PIN);

  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(mqtt_callback);
  Serial.println("[SYSTEM] Ready");
}

// ================= LOOP =================
void loop() {
  reconnect_mqtt();

  if (client.connected()) {
    client.loop();
  }

  readSTM32();
  publishStatusLoop();
}