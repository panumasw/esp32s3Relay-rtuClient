#include <WiFi.h>
#include <PubSubClient.h>
#include <HardwareSerial.h>

// ===== WiFi / MQTT =====
const char* ssid = "WIFI_SSID";
const char* password = "WIFI_KEY";
const char* mqtt_server = "MQTT_BROKER_IP";

// ===== UART/RS485 =====
#define TXD1 17
#define RXD1 18

// ใช้ RS485_EN ขาเดียว
#define USE_RS485_EN 1
#define RS485_EN_PIN 21
#define RS485_EN_ACTIVE_HIGH 1  // 1=EN HIGH ส่ง / 0=EN LOW ส่ง

// ===== Modbus Read Parameters =====
#define MB_SLAVE  0x01
#define MB_ADDR   0x0000   // Starting address
#define MB_QTY    0x0004   // จำนวนรีจิสเตอร์ (ต่อ 2 ไบต์)
#define POLL_MS   3000

// ===== MQTT Topics =====
const char* T_STATUS     = "esp32/modbus/status";
const char* T_TX_RAW     = "esp32/modbus/tx_raw";     // JSON byte array ที่ส่ง
const char* T_RX_RAW     = "esp32/modbus/rx_raw";     // JSON byte array ที่รับ
const char* T_RX_LEN     = "esp32/modbus/rx_len";
const char* T_RX_TOOK    = "esp32/modbus/rx_took_ms";
const char* T_DATA_BYTES = "esp32/modbus/data_bytes"; // JSON byte array เฉพาะ data bytes
const char* T_REGS_U16   = "esp32/modbus/regs_u16";   // JSON array ของค่ารีจิสเตอร์ (decimal)

WiFiClient espClient;
PubSubClient client(espClient);
HardwareSerial mySerial(1);

long lastPoll = 0;
const int ledPin = 47;

// ===== Helpers =====
#if USE_RS485_EN
void rs485SetTx(bool tx) {
  bool level = RS485_EN_ACTIVE_HIGH ? tx : !tx;
  digitalWrite(RS485_EN_PIN, level);
}
#else
void rs485SetTx(bool) {}
#endif

// CRC16 (Modbus)
uint16_t crc16_modbus(const uint8_t* data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else              crc >>= 1;
    }
  }
  return crc; // append Lo,Hi
}

// สร้าง JSON จาก byte array (เช่น [1,3,0,0,0,2,196,11])
String jsonFromBytes(const uint8_t* buf, size_t n) {
  String s; s.reserve(n * 4 + 2);
  s += '[';
  for (size_t i = 0; i < n; i++) {
    s += String((uint8_t)buf[i]);
    if (i + 1 < n) s += ',';
  }
  s += ']';
  return s;
}

// อ่าน UART ทั้งหมดภายใน timeout
uint16_t readAll(uint8_t* buf, uint16_t maxLen, uint16_t timeoutMs, uint32_t &tookMs) {
  uint16_t pos = 0;
  uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    while (mySerial.available()) {
      if (pos < maxLen) buf[pos++] = mySerial.read();
      else (void)mySerial.read(); // overflow ทิ้ง
    }
    delay(1);
  }
  tookMs = millis() - start;
  return pos;
}

// สร้างเฟรม Read Holding Registers (0x03)
void buildRead03(uint8_t slave, uint16_t addr, uint16_t qty, uint8_t out[8]) {
  out[0] = slave;
  out[1] = 0x03;
  out[2] = (uint8_t)(addr >> 8);
  out[3] = (uint8_t)(addr & 0xFF);
  out[4] = (uint8_t)(qty >> 8);
  out[5] = (uint8_t)(qty & 0xFF);
  uint16_t crc = crc16_modbus(out, 6);
  out[6] = (uint8_t)(crc & 0xFF);        // CRC Lo
  out[7] = (uint8_t)(crc >> 8);          // CRC Hi
}

// แยก data bytes และ regs เป็น u16 array (big-endian ต่อรีจิสเตอร์)
bool parseRead03(const uint8_t* rx, uint16_t rxLen, uint8_t slave,
                 String &dataBytesJson, String &regsU16Json) {
  if (rxLen < 5) return false;

  // ตรวจ CRC
  uint16_t crcCalc = crc16_modbus(rx, rxLen - 2);
  uint16_t crcRx   = (uint16_t)rx[rxLen - 2] | ((uint16_t)rx[rxLen - 1] << 8);
  if (crcCalc != crcRx) return false;

  if (rx[0] != slave) return false;
  if (rx[1] == (0x80 | 0x03)) return false; // exception
  if (rx[1] != 0x03) return false;

  uint8_t byteCount = rx[2];
  if (rxLen != (uint16_t)(3 + byteCount + 2)) return false; // ตรวจความยาวรวม

  // data bytes
  const uint8_t* data = rx + 3;
  dataBytesJson = jsonFromBytes(data, byteCount);

  // u16 registers
  uint16_t qty = byteCount / 2;
  String regs; regs.reserve(qty * 6 + 2);
  regs += '[';
  for (uint16_t i = 0; i < qty; i++) {
    uint16_t v = ((uint16_t)data[i*2] << 8) | (uint16_t)data[i*2 + 1];
    regs += String(v);
    if (i + 1 < qty) regs += ',';
  }
  regs += ']';
  regsU16Json = regs;
  return true;
}

// ===== WiFi/MQTT =====
void setup_wifi() {
  Serial.println(); Serial.print("Connecting to "); Serial.println(ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nWiFi connected");
  Serial.print("IP address: "); Serial.println(WiFi.localIP());
}

void reconnect() {
  while (!client.connected()) {
    String clientId = "ESP32Client-";
    clientId += String((uint32_t)ESP.getEfuseMac(), HEX);
    if (client.connect(clientId.c_str())) {
      client.publish(T_STATUS, "boot_ok", true);
    } else {
      delay(2000);
    }
  }
}

void setup() {
  Serial.begin(115200);

  // UART
  mySerial.begin(9600, SERIAL_8N1, RXD1, TXD1);
#if USE_RS485_EN
  pinMode(RS485_EN_PIN, OUTPUT);
  rs485SetTx(false); // รับก่อน
#else
  mySerial.setMode(UART_MODE_RS485_HALF_DUPLEX);
#endif

  // WiFi/MQTT
  setup_wifi();
  client.setServer(mqtt_server, 1883);

  pinMode(ledPin, OUTPUT);
}

void loop() {
  if (!client.connected()) reconnect();
  client.loop();

  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();

    // ล้างบัฟเฟอร์รับก่อน
    while (mySerial.available()) mySerial.read();

    // สร้างเฟรม & publish เฟรมที่ส่ง (JSON byte array)
    uint8_t tx[8];
    buildRead03(MB_SLAVE, MB_ADDR, MB_QTY, tx);
    String txJson = jsonFromBytes(tx, sizeof(tx));
    client.publish(T_TX_RAW, txJson.c_str(), true);

    // ส่ง
    rs485SetTx(true);
    delayMicroseconds(150);
    mySerial.write(tx, sizeof(tx));
    mySerial.flush();
    delayMicroseconds(150);
    rs485SetTx(false);

    // รับ
    static uint8_t rx[256];
    uint32_t took = 0;
    uint16_t rxLen = readAll(rx, sizeof(rx), 600, took);

    // สรุปดีบั๊ก
    char lenStr[16];  snprintf(lenStr, sizeof(lenStr), "%u", rxLen);
    char tookStr[16]; snprintf(tookStr, sizeof(tookStr), "%lu", (unsigned long)took);
    client.publish(T_RX_LEN, lenStr, true);
    client.publish(T_RX_TOOK, tookStr, true);

    if (rxLen == 0) {
      client.publish(T_STATUS, "no_data", true);
      return;
    }

    // publish เฟรมที่รับแบบ JSON byte array
    String rxJson = jsonFromBytes(rx, rxLen);
    client.publish(T_RX_RAW, rxJson.c_str(), true);

    // แยก/ตรวจ Modbus RTU เต็มรูปแบบ
    String dataBytesJson, regsU16Json;
    if (parseRead03(rx, rxLen, MB_SLAVE, dataBytesJson, regsU16Json)) {
      // ✅ ส่ง "ข้อมูลจริง" เป็น byte array (JSON)
      client.publish(T_DATA_BYTES, dataBytesJson.c_str(), true);

      // เสริม: ส่งค่ารีจิสเตอร์เป็นเลขฐานสิบ (JSON)
      client.publish(T_REGS_U16, regsU16Json.c_str(), true);

      client.publish(T_STATUS, "ok", true);
    } else {
      client.publish(T_STATUS, "bad_frame_or_crc", true);
    }
  }
}
