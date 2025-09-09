#include <Arduino.h>
#include <HardwareSerial.h>
#include <time.h>
// ================= GNSS =================
enum GNSS_STATUS {
  GNSS_OK,
  GNSS_NO_FIX,
  GNSS_ERROR
};
// ================= UART CONFIG =================
HardwareSerial EG800K(1);
#define EG800K_RX   16
#define EG800K_TX   17
#define EG800K_BAUD 115200

// ================= SERVER CONFIG =================
const char* NASA_HOST = "tcp.rovigps.vn";
uint16_t    NASA_PORT = 2593;

// ================= MODULE DATA =================
String imei    = "";
String simImei = "";
String plate   = "51A-12345";   // Biển số
String hwVer   = "HW1.0";
String fwVer   = "FW1.0";
String code    = "CODE";

uint32_t seqLogin    = 0;
uint32_t seqTracking = 0;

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
    for (int i = 0; i < line.length(); i++) if (!isDigit(line[i])) allDigits = false;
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
// Chuẩn hóa lấy giờ GNSS định dạng yyyy-mm-dd hh:mm:ss, múi giờ UTC+7
String convertToLocalTime(const String &hhmmss_field, const String &ddmmyy_field, int tz_offset = 7) {
  int dotPos = hhmmss_field.indexOf('.');
  String hhmmss = (dotPos == -1) ? hhmmss_field : hhmmss_field.substring(0, dotPos);
  if (hhmmss.length() < 6 || ddmmyy_field.length() < 6) return "";
  int hour = hhmmss.substring(0, 2).toInt();
  int minute = hhmmss.substring(2, 4).toInt();
  int second = hhmmss.substring(4, 6).toInt();
  int day = ddmmyy_field.substring(0, 2).toInt();
  int month = ddmmyy_field.substring(2, 4).toInt();
  int year = 2000 + ddmmyy_field.substring(4, 6).toInt();

  struct tm t = {0};
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  time_t epoch = mktime(&t);
  if (epoch == -1) return "";
  epoch += tz_offset * 3600;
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

// Hàm lấy giờ mạng, luôn trả về giờ UTC+7
String getNetworkTimeUTC7() {
  String resp = sendAT("AT+QLTS", 2000);
  int idx = resp.indexOf(":");
  if (idx == -1) return "";
  resp = resp.substring(idx + 1);
  int okIdx = resp.indexOf("OK");
  if (okIdx != -1) resp.remove(okIdx);
  resp.trim();

  // Tìm phần chuỗi trong dấu "
  int quoteStart = resp.indexOf("\"");
  int quoteEnd   = resp.lastIndexOf("\"");
  if (quoteStart != -1 && quoteEnd != -1) {
    resp = resp.substring(quoteStart + 1, quoteEnd);
  }

  // Phân tách chuỗi
  int commaPos = resp.indexOf(",");
  if (commaPos == -1) return "";

  String date = resp.substring(0, commaPos); // YYYY/MM/DD
  String time_tz = resp.substring(commaPos + 1); // HH:MM:SS+TZ,0

  int plusPos = time_tz.indexOf("+");
  String time = (plusPos != -1) ? time_tz.substring(0, plusPos) : time_tz; // HH:MM:SS
  String tzStr = (plusPos != -1) ? time_tz.substring(plusPos + 1, time_tz.indexOf(",", plusPos)) : "00";

  int year = date.substring(0, 4).toInt();
  int month = date.substring(5, 7).toInt();
  int day = date.substring(8, 10).toInt();

  int hour = time.substring(0, 2).toInt();
  int minute = time.substring(3, 5).toInt();
  int second = time.substring(6, 8).toInt();

  // Tính offset giờ từ TZ (+00 = 0, +28 = 7 tiếng)
  int tz_offset = tzStr.toInt() * 15 / 60; // đơn vị giờ

  // Tạo epoch cho giờ gốc
  struct tm t = {0};
  t.tm_year = year - 1900;
  t.tm_mon  = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min  = minute;
  t.tm_sec  = second;
  time_t epoch = mktime(&t);
  if (epoch == -1) return "";

  // Đổi thành UTC+7
  epoch += (7 - tz_offset) * 3600;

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
GNSS_STATUS getGNSS(float &lat, float &lon, int &speed, String &timeStr, int &nsat) {
  static uint32_t lastErrorTime = 0;

  if (millis() - lastErrorTime < 10000) {
    return GNSS_NO_FIX;
  }

  String resp = sendAT("AT+QGPSLOC=2", 2000);

  if (resp.indexOf("+CME ERROR: 516") != -1) {
    lastErrorTime = millis();
    return GNSS_NO_FIX;
  }

  if (resp.indexOf("+QGPSLOC:") == -1) return GNSS_ERROR;

  int idx = resp.indexOf(":");
  if (idx == -1) return GNSS_ERROR;
  String data = resp.substring(idx + 1);
  data.trim();

  String parts[20];
  int f = 0;
  while (data.length() > 0 && f < 20) {
    int c = data.indexOf(',');
    if (c == -1) { parts[f++] = data; break; }
    parts[f++] = data.substring(0, c);
    data = data.substring(c + 1);
  }
  if (f < 11) return GNSS_ERROR;

  String hhmmss = parts[0];
  lat   = parts[1].toFloat();
  lon   = parts[2].toFloat();
  speed = int(parts[7].toFloat());
  String ddmmyy = parts[9];
  nsat  = parts[10].toInt();
  timeStr = convertToLocalTime(hhmmss, ddmmyy, 7); // UTC+7

  return GNSS_OK;
}

// ================= BUILD MESSAGES =================
String buildLoginMsg(const String &timeStr) {
  seqLogin++;
  String ts = (timeStr == "") ? "0000-00-00 00:00:00" : timeStr;
  String base = "!NASA,1," + String(seqLogin) + "," + ts + "," +
                imei + "," + simImei + "," + plate + "," +
                hwVer + "," + fwVer + "," + code + ",R-0.0";
  uint32_t cs = GetChecksum(base);
  return base + "*" + String(cs) + "\r\n";
}

String buildTrackingMsg(const String &timeStr, float lat, float lon, int speed, int csq, int nsat) {
  seqTracking++;
  String ts = (timeStr == "") ? "0000-00-00 00:00:00" : timeStr;
  String base = "!NASA,2," + String(seqTracking) + "," + ts + "," +
                String(lat, 6) + "," + String(lon, 6) + "," + String(speed) +
                ",1,20,10,100,90,12.5,3.5,50.0,30.0,36.5," +
                String(csq) + "," + String(nsat);
  uint32_t cs = GetChecksum(base);
  return base + "*" + String(cs) + "\r\n";
}

// ================= TCP =================
bool openTCP() {
  sendAT("AT+CFUN=1", 2000);
  sendAT("AT+CGATT=1", 3000);
  sendAT("AT+CGDCONT=1,\"IP\",\"m3-world\"", 1000);
  String resp = sendAT("AT+QIACT=1", 8000);
  resp = sendAT("AT+QIACT?", 2000);
  if (resp.indexOf("\"") == -1) {
    Serial.println("[TCP] PDP FAIL, no IP");
    return false;
  }
  String cmd = "AT+QIOPEN=1,0,\"TCP\",\"" + String(NASA_HOST) + "\"," + String(NASA_PORT) + ",0,0";
  resp = sendAT(cmd, 10000);
  if (resp.indexOf("+QIOPEN: 0,0") != -1) {
    Serial.println("[TCP] Socket open OK");
    return true;
  }
  Serial.println("[TCP] Socket open FAIL");
  return false;
}

// Gửi dữ liệu TCP với debug lý do lỗi
bool sendTCPdebug(const String &data) {
  int len = data.length();
  String cmd = "AT+QISEND=0," + String(len);
  String resp = sendAT(cmd, 2000);

  if (resp.indexOf(">") != -1) {
    EG800K.print(data);
    Serial.println("[TCP>>] " + data);
    uint32_t t = millis();
    String ack = "";
    while (millis() - t < 5000) {
      while (EG800K.available()) ack += (char)EG800K.read();
      if (ack.indexOf("SEND OK") != -1) {
        Serial.println("[TCP] SEND OK");
        return true;
      }
      if (ack.indexOf("SEND FAIL") != -1) {
        Serial.println("[TCP] SEND FAIL -> socket lost?");
        return false;
      }
    }
    Serial.println("[TCP] Timeout waiting SEND OK");
    return false;
  } else {
    Serial.println("[TCP] Did not receive '>' prompt");
    return false;
  }
}

// Kiểm tra trạng thái socket với debug chi tiết
int checkSocketDebug() {
  String resp = sendAT("AT+QISTATE=1,0", 2000);
  Serial.println("[DBG] QISTATE resp = " + resp);

  if (resp.indexOf("CONNECT") != -1) {
    Serial.println("[SOCKET] Still CONNECTED");
    return 1;
  } else if (resp.indexOf("CLOSED") != -1) {
    Serial.println("[SOCKET] CLOSED by server/network");
    return 0;
  } else if (resp.indexOf("ERROR") != -1) {
    Serial.println("[SOCKET] QISTATE ERROR -> PDP may lost");
    return -1;
  } else {
    Serial.println("[SOCKET] Unknown state");
    return -2;
  }
}

// ================= MODEM INIT =================
void printModuleConfig() {
  Serial.println("===== Module Configuration =====");
  Serial.println("IMEI      : " + imei);
  Serial.println("SIM ICCID : " + simImei);
  Serial.println("Plate     : " + plate);
  Serial.println("HW Ver    : " + hwVer);
  Serial.println("FW Ver    : " + fwVer);
  Serial.println("Code      : " + code);
  Serial.println("NASA HOST : " + String(NASA_HOST));
  Serial.println("NASA PORT : " + String(NASA_PORT));
  Serial.println("================================");
}

void printModuleInfo() {
  Serial.println("===== Thong tin module SIM =====");
  Serial.println("AT+CGMM (Model)      : " + sendAT("AT+CGMM", 1000));
  Serial.println("AT+CGMI (Manufacturer): " + sendAT("AT+CGMI", 1000));
  Serial.println("AT+CGMR (FW Version) : " + sendAT("AT+CGMR", 1000));
  Serial.println("AT+CGSN (IMEI)       : " + sendAT("AT+CGSN", 1000));
  Serial.println("ATI (Overview)       : " + sendAT("ATI", 1000));
  Serial.println("=================================");
}

void initModem() {
  Serial.println("[MODEM] Init EG800K...");
  sendAT("AT", 1000);
  printModuleInfo();
  imei    = getIMEI();
  simImei = getICCID();
  sendAT("AT+QGPS=1", 1000);
  delay(2000);
  openTCP();
  printModuleConfig();
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  EG800K.begin(EG800K_BAUD, SERIAL_8N1, EG800K_RX, EG800K_TX);
  initModem();
}

// ================= LOOP =================
void loop() {
  static bool loginSent = false;
  static uint32_t lastTracking = 0;

  // 1. Kiểm tra watchdog reset (RDY)
  if (EG800K.available()) {
    String buf = EG800K.readString();
    if (buf.indexOf("RDY") != -1) {
      Serial.println("[WATCHDOG] Module reset -> reinit");
      initModem();
      loginSent = false;
      return;
    }
  }

  // 2. Gửi login nếu chưa gửi
  if (!loginSent) {
    String timeStr = "";
    float lat=0, lon=0; int speed=0, nsat=0;
    GNSS_STATUS gpsStatus = getGNSS(lat, lon, speed, timeStr, nsat);
    if (gpsStatus != GNSS_OK) {
      timeStr = getNetworkTimeUTC7(); // fallback sang giờ mạng nếu không có fix, chuẩn hóa định dạng/múi giờ
    }
    String loginMsg = buildLoginMsg(timeStr);
    Serial.println(loginMsg);
    if (sendTCPdebug(loginMsg)) {
      loginSent = true;
    }
    // 🔒 Chỉ khi sendTCPdebug() xong mới tiếp tục chương trình
  }

  // 3. Định kỳ gửi tracking
  if (millis() - lastTracking >= 10000) {
    // Trước khi gửi -> đọc GPS
    float lat=0, lon=0; int speed=0, nsat=0; String timeStr;
    int csq = getCSQ();
    GNSS_STATUS gpsStatus = getGNSS(lat, lon, speed, timeStr, nsat);

    if (gpsStatus != GNSS_OK) {
      timeStr = getNetworkTimeUTC7(); // Fallback sang giờ mạng nếu GNSS chưa fix
    }

    String trackingMsg;
    if (gpsStatus == GNSS_OK) {
      trackingMsg = buildTrackingMsg(timeStr, lat, lon, speed, csq, nsat);
      Serial.println(trackingMsg);
    } else {
      trackingMsg = buildTrackingMsg(timeStr, 0.0, 0.0, 0, csq, 0);
    }

    // Gửi TCP -> block đến khi xong
    if (!sendTCPdebug(trackingMsg)) {
      Serial.println("[ERR] Tracking send fail -> reopen TCP");
      if (openTCP()) loginSent = false; // bắt buộc gửi lại login
    }
    lastTracking = millis();
  }

  // 4. Sau khi TCP xong thì mới check socket (tránh chồng AT)
  if (!checkSocketDebug()) {
    if (openTCP()) loginSent = false;
  }
}
