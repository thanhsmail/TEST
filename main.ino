#include <Arduino.h>
#include <HardwareSerial.h>
#include <time.h>

// ================= UART CONFIG =================
HardwareSerial EG800K(1);
#define EG800K_RX 20
#define EG800K_TX 21
#define EG800K_BAUD 115200
#define LED_PIN 8

// ================= GPIO CONFIG =================
#define GPIO_RUN 3  // chân đọc trạng thái ACC

// ================= SERVER CONFIG =================
const char *NASA_HOST = "tcp.rovigps.vn";
uint16_t NASA_PORT = 2593;

// ================= MODULE DATA =================
String imei = "";
String simImei = "";
String plate = "51A-12345";
String hwVer = "HW1.0";
String fwVer = "FW1.0";
String code = "CODE";
int reconnectFailCount = 0;
uint32_t seqLogin = 0;
uint32_t seqTracking = 0;

// ================= FLAGS =================
bool loggedIn = false;
uint32_t lastTracking = 0;
uint32_t lastReconnect = 0;

int currentSpeed = 0;                    // tốc độ cập nhật mỗi giây
unsigned long trackingInterval = 10000;  // mặc định 10s

// ================= AT HELPER =================
String sendAT(const String &cmd, uint32_t timeout = 1000) {
  String resp = "";
  if (cmd.length() > 0) {
    EG800K.flush();
    EG800K.println(cmd);
  }
  uint32_t t = millis();
  while (millis() - t < timeout) {
    while (EG800K.available()) {
      resp += (char)EG800K.read();
    }
    delay(1);
  }
  resp.trim();
  if (cmd.length() > 0) {
    Serial.println("[AT>>] " + cmd);
    Serial.println("[AT<<] " + resp);
  }
  return resp;
}

// ================= INFO FUNCTIONS =================
String getIMEI() {
  String resp = sendAT("AT+CGSN", 1000);
  resp.replace("\r", "\n");
  resp.trim();
  int start = 0;
  while (true) {
    int end = resp.indexOf('\n', start);
    String line = (end == -1) ? resp.substring(start) : resp.substring(start, end);
    line.trim();
    bool allDigits = true;
    for (int i = 0; i < line.length(); i++)
      if (!isDigit(line[i])) allDigits = false;
    if (allDigits && line.length() >= 14 && line.length() <= 17) return line;
    if (end == -1) break;
    start = end + 1;
  }
  return "";
}

String getICCID() {
  String resp = sendAT("AT+QCCID", 1000);
  int idx = resp.indexOf(":");
  if (idx != -1) resp = resp.substring(idx + 1);
  int okIdx = resp.indexOf("OK");
  if (okIdx != -1) resp.remove(okIdx);
  resp.trim();
  return resp;
}

int getCSQ() {
  String resp = sendAT("AT+CSQ", 1000);
  int idx = resp.indexOf(":");
  if (idx == -1) return -1;
  resp = resp.substring(idx + 1);
  resp.trim();
  int comma = resp.indexOf(",");
  if (comma != -1) resp = resp.substring(0, comma);
  return resp.toInt();
}

// ================= TIME =================
String convertToUTC7(const String &hhmmss_field, const String &ddmmyy_field) {
  int dotPos = hhmmss_field.indexOf('.');
  String hhmmss = (dotPos == -1) ? hhmmss_field : hhmmss_field.substring(0, dotPos);
  if (hhmmss.length() < 6 || ddmmyy_field.length() < 6) return "";
  int hour = hhmmss.substring(0, 2).toInt();
  int minute = hhmmss.substring(2, 4).toInt();
  int second = hhmmss.substring(4, 6).toInt();
  int day = ddmmyy_field.substring(0, 2).toInt();
  int month = ddmmyy_field.substring(2, 4).toInt();
  int year = 2000 + ddmmyy_field.substring(4, 6).toInt();

  struct tm t = { 0 };
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  time_t epoch = mktime(&t);
  if (epoch == -1) return "";
  epoch += 7 * 3600;
  struct tm *local = gmtime(&epoch);

  char buf[25];
  sprintf(buf, "%04d-%02d-%02d %02d:%02d:%02d",
          local->tm_year + 1900,
          local->tm_mon + 1,
          local->tm_mday,
          local->tm_hour,
          local->tm_min,
          local->tm_sec);
  return String(buf);
}

// ================= NETWORK TIME =================
String getNetTime() {
  String resp = sendAT("AT+CCLK?", 1000);
  int idx = resp.indexOf("\"");
  if (idx == -1) return "";
  int idx2 = resp.indexOf("\"", idx + 1);
  if (idx2 == -1) return "";
  String tstr = resp.substring(idx + 1, idx2);

  int yy = tstr.substring(0, 2).toInt();
  int MM = tstr.substring(3, 5).toInt();
  int dd = tstr.substring(6, 8).toInt();
  int hh = tstr.substring(9, 11).toInt();
  int mm = tstr.substring(12, 14).toInt();
  int ss = tstr.substring(15, 17).toInt();

  struct tm t = { 0 };
  t.tm_year = 2000 + yy - 1900;
  t.tm_mon = MM - 1;
  t.tm_mday = dd;
  t.tm_hour = hh;
  t.tm_min = mm;
  t.tm_sec = ss;

  time_t epoch = mktime(&t);
  if (epoch == -1) return "";

  epoch += 7 * 3600;  // cộng thêm 7h UTC+7
  struct tm *local = gmtime(&epoch);

  char buf[25];
  sprintf(buf, "%04d-%02d-%02d %02d:%02d:%02d",
          local->tm_year + 1900,
          local->tm_mon + 1,
          local->tm_mday,
          local->tm_hour,
          local->tm_min,
          local->tm_sec);
  return String(buf);
}

// ================= CHECKSUM =================
uint32_t GetChecksum(const String &data) {
  uint32_t checksum = 0;
  for (int i = 0; i < data.length(); i++) checksum += (uint8_t)data[i];
  return checksum;
}

// ================= GNSS =================
bool getGNSS(float &lat, float &lon, int &speed, String &timeStr, int &nsat) {
  String resp = sendAT("AT+QGPSLOC=2", 2000);
  if (resp.indexOf("+QGPSLOC:") == -1) return false;
  int idx = resp.indexOf(":");
  if (idx == -1) return false;
  String data = resp.substring(idx + 1);
  data.trim();

  String parts[20];
  int f = 0;
  while (data.length() > 0 && f < 20) {
    int c = data.indexOf(',');
    if (c == -1) {
      parts[f++] = data;
      break;
    }
    parts[f++] = data.substring(0, c);
    data = data.substring(c + 1);
  }
  if (f < 11) return false;

  String hhmmss = parts[0];
  lat = parts[1].toFloat();
  lon = parts[2].toFloat();
  speed = int(parts[7].toFloat());
  String ddmmyy = parts[9];
  nsat = parts[10].toInt();
  timeStr = convertToUTC7(hhmmss, ddmmyy);
  return true;
}

// ================= BUILD MESSAGES =================
String buildLoginMsg(const String &timeStr) {
  seqLogin++;
  String ts = (timeStr == "") ? "0000-00-00 00:00:00" : timeStr;
  String base = "!NASA,1," + String(seqLogin) + "," + ts + "," + imei + "," + simImei + "," + plate + "," + hwVer + "," + fwVer + "," + code + ",R-0.0";
  uint32_t cs = GetChecksum(base);
  return base + "*" + String(cs) + "\r\n";
}

String buildTrackingMsg(const String &timeStr, float lat, float lon, int speed, int acc, int csq, int nsat) {
  seqTracking++;
  String ts = (timeStr == "") ? "0000-00-00 00:00:00" : timeStr;
  String base = "!NASA,2," + String(seqTracking) + "," + ts + "," + String(lat, 6) + "," + String(lon, 6) + "," + String(speed) + "," + String(acc) + "," + String(csq) + "," + String(nsat) + ",826,147,14.60,0,0,0.00,";
  uint32_t cs = GetChecksum(base);
  return base + "*" + String(cs) + "\r\n";
}

// ================= TCP OVER 4G =================
bool openTCP() {
  sendAT("AT+QICLOSE=0", 1000);  // đóng socket trước
  sendAT("AT+CFUN=1", 2000);
  sendAT("AT+CGATT=1", 3000);
  sendAT("AT+CGDCONT=1,\"IP\",\"m3-world\"", 1000);

  String resp = sendAT("AT+QIACT=1", 8000);
  resp = sendAT("AT+QIACT?", 2000);
  if (resp.indexOf("\"") == -1) return false;

  String cmd = "AT+QIOPEN=1,0,\"TCP\",\"" + String(NASA_HOST) + "\"," + String(NASA_PORT) + ",0,0";
  resp = sendAT(cmd, 10000);
  if (resp.indexOf("+QIOPEN: 0,0") != -1) return true;
  return false;
}

bool sendTCP(const String &data) {
  int len = data.length();
  String cmd = "AT+QISEND=0," + String(len);
  String resp = sendAT(cmd, 2000);

  if (resp.indexOf(">") != -1) {
    EG800K.print(data);
    Serial.println("[SEND] " + data);

    uint32_t t = millis();
    String ack = "";
    while (millis() - t < 5000) {
      while (EG800K.available()) ack += (char)EG800K.read();
      delay(1);
    }
    if (ack.length() > 0) {
      Serial.println("[SERVER] " + ack);
      return true;
    }
  }
  return false;
}

// ================= LOGIN =================
bool sendLogin() {
  float lat = 0;
  float lon = 0;
  int speed = 0;
  int nsat = 0;
  String timeStr;
  if (getGNSS(lat, lon, speed, timeStr, nsat)) {
    Serial.println("[TIME] Using GPS");
  } else {
    timeStr = getNetTime();
    Serial.println("[TIME] Using NET");
  }
  String loginMsg = buildLoginMsg(timeStr);
  if (sendTCP(loginMsg)) {
    loggedIn = true;
    return true;
  }
  return false;
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  EG800K.begin(EG800K_BAUD, SERIAL_8N1, EG800K_RX, EG800K_TX);
  pinMode(GPIO_RUN, INPUT);

  Serial.println("Init EG800K...");
  sendAT("AT", 1000);

  // Chờ IMEI & ICCID
  while (imei == "" || simImei == "") {
    imei = getIMEI();
    simImei = getICCID();
    if (imei == "" || simImei == "") {
      Serial.println("[INIT] Waiting for IMEI/ICCID...");
      delay(2000);
    }
  }
  Serial.println("[INIT] IMEI : " + imei);
  Serial.println("[INIT] ICCID: " + simImei);

  sendAT("AT+QGPS=1", 1000);
  delay(2000);

  if (openTCP() && sendLogin()) {
    // ==== Gửi ngay bản tin số 2 sau login ====
    float lat = 0.0, lon = 0.0;
    int nsat = 0;
    String timeStr;
    int csq = getCSQ();
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    if (getGNSS(lat, lon, currentSpeed, timeStr, nsat)) {
      Serial.println("[TIME] Using GPS");
    } else {
      timeStr = getNetTime();
      Serial.println("[TIME] Using NET");
    }

    int acc = (digitalRead(GPIO_RUN) == HIGH) ? 28679 : 28707;
    String trackingMsg = buildTrackingMsg(timeStr, lat, lon, currentSpeed, acc, csq, nsat);

    if (sendTCP(trackingMsg)) {
      Serial.println("[INIT] First tracking sent OK");
    } else {
      Serial.println("[INIT] First tracking FAIL");
    }

    // ==== Xác định chu kỳ ban đầu sau khi đã gửi tracking ====
    bool accState = (digitalRead(GPIO_RUN) == HIGH);
    bool fastMode = (currentSpeed > 3 || accState);
    if (fastMode) {
      trackingInterval = 10000;
      Serial.println("[INIT] Start in FAST mode (10s)");
    } else {
      trackingInterval = 300000;
      Serial.println("[INIT] Start in SLOW mode (5min)");
    }

    lastTracking = millis();  // đánh dấu lần gửi gần nhất
  }
}

// ================= LOOP =================
void loop() {
  if (!loggedIn) {
    if (millis() - lastReconnect > 10000) {
      if (openTCP() && sendLogin()) {
        reconnectFailCount = 0;  // reset lại nếu thành công
      } else {
        reconnectFailCount++;
        Serial.println("[RECONNECT] Fail count = " + String(reconnectFailCount));
        if (reconnectFailCount >= 5) {
          Serial.println("[SYSTEM] Too many reconnect fails. Resetting module and ESP32...");
          sendAT("AT+CFUN=1,1", 2000);  // reset module 4G
          delay(5000);
          ESP.restart();  // reset ESP32
        }
      }
      lastReconnect = millis();
    }
    delay(50);
    return;
  }

  // ==== Cập nhật GPS mỗi giây để lấy tốc độ ====
  static unsigned long lastGPSUpdate = 0;
  if (millis() - lastGPSUpdate >= 1000) {
    float lat, lon;
    int nsat;
    String t;
    if (getGNSS(lat, lon, currentSpeed, t, nsat)) {
      // cập nhật currentSpeed liên tục
    }
    lastGPSUpdate = millis();
  }

  // ==== Kiểm tra trạng thái hiện tại (speed + ACC) ====
  static bool prevFastMode = false;
  bool accState = (digitalRead(GPIO_RUN) == HIGH);
  bool fastMode = (currentSpeed > 3 || accState);

  // Nếu trạng thái thay đổi → đổi chu kỳ ngay và ép gửi bản tin
  if (fastMode != prevFastMode) {
    if (fastMode) {
      trackingInterval = 10000;
      Serial.println("[CYCLE] Change to FAST (10s)");
    } else {
      trackingInterval = 600000;
      Serial.println("[CYCLE] Change to SLOW (10min)");
    }
    lastTracking = 0;  // ép gửi ngay
    prevFastMode = fastMode;
    Serial.print("tốc độ truyền:");
    Serial.println(trackingInterval);
  }


  // ==== Gửi tracking theo chu kỳ ====
  if (millis() - lastTracking >= trackingInterval) {
    float lat = 0.0, lon = 0.0;
    int nsat = 0;
    String timeStr;
    int csq = getCSQ();

    if (getGNSS(lat, lon, currentSpeed, timeStr, nsat)) {
      Serial.println("[TIME] Using GPS");
    } else {
      timeStr = getNetTime();
      Serial.println("[TIME] Using NET");
    }

    int acc = accState ? 28679 : 28707;
    String trackingMsg = buildTrackingMsg(timeStr, lat, lon, currentSpeed, acc, csq, nsat);

    if (!sendTCP(trackingMsg)) {
      Serial.println("[TRACKING] Send FAIL, reconnect...");
      loggedIn = false;
    } else {
      Serial.println("[TRACKING] Sent OK");
    }

    lastTracking = millis();
  }
  // ==== LED trạng thái kết nối ====
  static unsigned long lastBlink = 0;
  if (!loggedIn) {
    // Mất kết nối → LED sáng liên tục
    digitalWrite(LED_PIN, HIGH);
  } else {
    // Có kết nối → LED nhấp nháy mỗi 5 giây
    if (millis() - lastBlink >= 5000) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      lastBlink = millis();
    }
  }
  delay(10);
}
