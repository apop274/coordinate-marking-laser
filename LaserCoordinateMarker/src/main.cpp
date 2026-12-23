// Laser Coordinate Marker: IMU + GPS + rangefinder
// IMU:   VCC->3V3, GND->GND, SDA->21, SCL->22, RST->13, AD0/PS0/PS1->GND
// GPS:   V->5V/VIN, G->GND, TX->GPIO26, RX->GPIO27   (UBX NAV-PVT, 115200)
// Laser: VCC->5V/VIN, GND->GND, TX->GPIO25, RX->GPIO33 (MAVLink DISTANCE_SENSOR, 115200)
// Button: GPIO 4 -> button -> GND (no resistor, no power wire; uses internal pull-up)
// Keys:  m = mark target, s = save IMU calibration
//        p <lat>,<lon> + Enter = use this position instead of GPS (e.g. from your phone)
//        p <lat>,<lon>,<alt> + Enter = same, plus your altitude in m above sea level
//        p + Enter              = go back to GPS

#include <Arduino.h>
#include <Wire.h>

// ---------- Settings ----------
const float DECLINATION_DEG    = -13.0;   // NYC: magnetic -> true north
const float HEADING_OFFSET_DEG = 0.0;     // set after outdoor landmark check
const float PITCH_SIGN         = -1.0;    // flipped: aiming up read negative in the Nov 23 test

// Stand-in position used when there's no GPS fix (indoors)
const bool   USE_SIM_GPS_WHEN_NO_FIX = true;
const double SIM_LAT = 40.8089012, SIM_LON = -73.9606212;
const float  SIM_ALT = 30.0;

// ---------- Pins ----------
const int PIN_SDA = 21, PIN_SCL = 22, PIN_RST = 13;
const int GPS_RX = 26, GPS_TX = 27;
const int LASER_RX = 25, LASER_TX = 33;
const uint8_t IMU_ADDR = 0x4A;
const int PIN_BUTTON = 4;          // mark button: GPIO 4 -> button -> GND (internal pull-up)

// =====================================================================
// GPS: UBX NAV-PVT parser
// =====================================================================
HardwareSerial GPSSerial(2);

struct GpsData {
  bool valid = false; uint32_t lastMs = 0;
  uint8_t fixType = 0; bool fixOk = false; uint8_t numSV = 0;
  double lat = 0, lon = 0; float altMSL = 0, hAcc = 0;
} gpsData;

uint32_t ubxGood = 0, ubxBad = 0;
uint8_t  ubxState = 0, ubxClass = 0, ubxId = 0, ubxCkA = 0, ubxCkB = 0;
uint16_t ubxLen = 0, ubxIdx = 0;
uint8_t  ubxBuf[256];

uint32_t u32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
int32_t  i32(const uint8_t* p) { return (int32_t)u32(p); }

void handleNavPvt(const uint8_t* p) {
  gpsData.valid = true; gpsData.lastMs = millis();
  gpsData.fixType = p[20]; gpsData.fixOk = p[21] & 0x01; gpsData.numSV = p[23];
  gpsData.lon = i32(&p[24]) * 1e-7; gpsData.lat = i32(&p[28]) * 1e-7;
  gpsData.altMSL = i32(&p[36]) / 1000.0; gpsData.hAcc = u32(&p[40]) / 1000.0;
}

void ubxFeed(uint8_t b) {
  switch (ubxState) {
    case 0: if (b == 0xB5) ubxState = 1; break;
    case 1: ubxState = (b == 0x62) ? 2 : 0; break;
    case 2: ubxClass = b; ubxCkA = b; ubxCkB = b; ubxState = 3; break;
    case 3: ubxId = b; ubxCkA += b; ubxCkB += ubxCkA; ubxState = 4; break;
    case 4: ubxLen = b; ubxCkA += b; ubxCkB += ubxCkA; ubxState = 5; break;
    case 5:
      ubxLen |= (b << 8); ubxCkA += b; ubxCkB += ubxCkA; ubxIdx = 0;
      if (ubxLen > sizeof(ubxBuf)) { ubxState = 0; ubxBad++; }
      else ubxState = (ubxLen == 0) ? 7 : 6;
      break;
    case 6:
      ubxBuf[ubxIdx++] = b; ubxCkA += b; ubxCkB += ubxCkA;
      if (ubxIdx >= ubxLen) ubxState = 7;
      break;
    case 7: if (b == ubxCkA) ubxState = 8; else { ubxState = 0; ubxBad++; } break;
    case 8:
      if (b == ubxCkB) {
        ubxGood++;
        if (ubxClass == 0x01 && ubxId == 0x07 && ubxLen >= 92) handleNavPvt(ubxBuf);
      } else ubxBad++;
      ubxState = 0;
      break;
  }
}

bool gpsHasFix() {
  return gpsData.valid && millis() - gpsData.lastMs < 2000 && gpsData.fixOk && gpsData.fixType >= 2;
}

// Manual position (set with the 'p' command), overrides GPS lat/lon when active
bool   manualPos = false;
double manLat = 0, manLon = 0;
bool   manAltSet = false;   // true if the 'p' command included an altitude
float  manAlt = 0;          // device altitude in m above sea level (ground elevation + hand height)

// =====================================================================
// Laser: MAVLink v1 DISTANCE_SENSOR (msg 132) parser
// =====================================================================
HardwareSerial LaserSerial(1);

float    laserDist = -1;
bool     laserInRange = false;
uint32_t laserLastMs = 0, laserGood = 0, laserBad = 0;

const uint8_t CRC_EXTRA_DISTANCE_SENSOR = 85;

uint8_t  mavState = 0, mavLen = 0, mavMsgId = 0, mavIdx = 0;
uint8_t  mavPayload[255];
uint16_t mavCrc = 0;
uint8_t  mavCrcLo = 0;

void crcAccumulate(uint8_t b, uint16_t& crc) {
  uint8_t tmp = b ^ (uint8_t)(crc & 0xFF);
  tmp ^= (tmp << 4);
  crc = (crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4);
}

void handleDistanceSensor(const uint8_t* p) {
  uint16_t minCm = p[4] | (p[5] << 8);
  uint16_t maxCm = p[6] | (p[7] << 8);
  uint16_t curCm = p[8] | (p[9] << 8);
  laserLastMs = millis();
  laserInRange = (curCm >= minCm && curCm < maxCm);
  laserDist = laserInRange ? curCm / 100.0 : -1;
}

void laserFeed(uint8_t b) {
  switch (mavState) {
    case 0: if (b == 0xFE) { mavState = 1; mavCrc = 0xFFFF; } break;
    case 1: mavLen = b; crcAccumulate(b, mavCrc); mavIdx = 0; mavState = 2; break;
    case 2: crcAccumulate(b, mavCrc); mavState = 3; break;
    case 3: crcAccumulate(b, mavCrc); mavState = 4; break;
    case 4: crcAccumulate(b, mavCrc); mavState = 5; break;
    case 5:
      mavMsgId = b; crcAccumulate(b, mavCrc);
      mavState = (mavLen == 0) ? 7 : 6;
      break;
    case 6:
      mavPayload[mavIdx++] = b; crcAccumulate(b, mavCrc);
      if (mavIdx >= mavLen) mavState = 7;
      break;
    case 7: mavCrcLo = b; mavState = 8; break;
    case 8: {
      uint16_t rx = mavCrcLo | (b << 8);
      if (mavMsgId == 132 && mavLen >= 14) {
        uint16_t crc = mavCrc;
        crcAccumulate(CRC_EXTRA_DISTANCE_SENSOR, crc);
        if (crc == rx) { laserGood++; handleDistanceSensor(mavPayload); }
        else laserBad++;
      }
      mavState = 0;
      break;
    }
  }
}

bool laserFresh() { return millis() - laserLastMs < 500; }

// =====================================================================
// IMU (direct SHTP driver) with bus recovery + auto-restart
// =====================================================================
uint8_t pkt[300];
uint16_t pktLen = 0;
uint8_t seqOut[6] = {0};
uint8_t cmdSeq = 0;
bool imuResetSeen = false;
float qi = 0, qj = 0, qk = 0, qr = 1;
uint8_t rvAcc = 0, magAcc = 0;
uint32_t imuLastDataMs = 0;
uint32_t imuRestarts = 0;

int16_t s16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

bool imuReadPacket() {
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)4) != 4) return false;
  uint8_t h[4];
  for (int i = 0; i < 4; i++) h[i] = Wire.read();
  uint16_t len = (h[0] | (h[1] << 8)) & 0x7FFF;
  if (len <= 4 || len == 0x7FFF) return false;
  if (len > sizeof(pkt)) len = sizeof(pkt);
  memcpy(pkt, h, 4);
  uint16_t dataLen = len - 4, got = 0;
  while (got < dataLen) {
    uint16_t want = dataLen - got + 4;
    if (want > 128) want = 128;
    uint8_t n = Wire.requestFrom(IMU_ADDR, (uint8_t)want);
    if (n <= 4) return false;
    for (int i = 0; i < 4; i++) Wire.read();
    for (int i = 4; i < n && got < dataLen; i++) pkt[4 + got++] = Wire.read();
  }
  pktLen = len;
  return true;
}

bool imuSend(uint8_t channel, const uint8_t* data, uint8_t len) {
  uint16_t total = len + 4;
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(total & 0xFF); Wire.write(total >> 8);
  Wire.write(channel); Wire.write(seqOut[channel]++);
  Wire.write(data, len);
  return Wire.endTransmission() == 0;
}

void imuEnableReport(uint8_t reportId, uint32_t us) {
  uint8_t c[17] = {0};
  c[0] = 0xFD; c[1] = reportId;
  c[5] = us & 0xFF; c[6] = (us >> 8) & 0xFF; c[7] = (us >> 16) & 0xFF; c[8] = (us >> 24) & 0xFF;
  imuSend(2, c, sizeof(c));
}

void imuCommand(uint8_t command, const uint8_t* params, uint8_t nParams) {
  uint8_t c[12] = {0};
  c[0] = 0xF2; c[1] = cmdSeq++; c[2] = command;
  for (int i = 0; i < nParams && i < 9; i++) c[3 + i] = params[i];
  imuSend(2, c, sizeof(c));
}

void imuEnableAll() {
  uint8_t p[4] = {1, 1, 1, 0x00};
  imuCommand(0x07, p, 4);
  delay(50);
  imuEnableReport(0x05, 50000);
  delay(10);
  imuEnableReport(0x03, 100000);
}

void imuHandlePacket() {
  uint8_t ch = pkt[2];
  if (ch == 1 && pktLen > 4 && pkt[4] == 0x01) imuResetSeen = true;
  if (ch == 2 && pktLen >= 10 && pkt[4] == 0xF1 && (pkt[6] & 0x7F) == 0x06) {
    Serial.printf(">> IMU SAVE CALIBRATION: %s\n", pkt[9] == 0 ? "OK" : "FAILED");
    return;
  }
  if (ch != 3) return;
  imuLastDataMs = millis();
  uint16_t i = 4;
  while (i < pktLen) {
    switch (pkt[i]) {
      case 0xFB: case 0xFA: i += 5; break;
      case 0x03: if (i + 10 > pktLen) return; magAcc = pkt[i + 2] & 3; i += 10; break;
      case 0x05:
        if (i + 14 > pktLen) return;
        qi = s16(&pkt[i + 4]) / 16384.0; qj = s16(&pkt[i + 6]) / 16384.0;
        qk = s16(&pkt[i + 8]) / 16384.0; qr = s16(&pkt[i + 10]) / 16384.0;
        rvAcc = pkt[i + 2] & 3; i += 14; break;
      default: return;
    }
  }
}

// Free a stuck I2C bus: clock SCL until the sensor lets go of SDA, then send STOP
void i2cBusRecover() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 18 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(10);
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
}

void imuStart() {
  Wire.end();

  // Hold the IMU in reset while freeing the bus
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW);
  i2cBusRecover();
  delay(50);
  digitalWrite(PIN_RST, HIGH);
  delay(500);                       // let the IMU boot

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  for (int i = 0; i < 6; i++) seqOut[i] = 0;
  qi = qj = qk = 0; qr = 1; rvAcc = magAcc = 0;

  uint32_t t0 = millis();
  while (millis() - t0 < 500) { if (imuReadPacket()) imuHandlePacket(); delay(5); }
  imuResetSeen = false;

  imuEnableAll();
  imuLastDataMs = millis();
}

void getOrientation(float& headingTrue, float& pitch, float& roll) {
  float sqr = qr * qr, sqi = qi * qi, sqj = qj * qj, sqk = qk * qk;
  float yaw = atan2(2.0 * (qi * qj + qk * qr), sqi - sqj - sqk + sqr) * RAD_TO_DEG;
  pitch = PITCH_SIGN * asin(constrain(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr), -1.0, 1.0)) * RAD_TO_DEG;
  roll  = atan2(2.0 * (qj * qk + qi * qr), -sqi - sqj + sqk + sqr) * RAD_TO_DEG;
  float h = 90.0 - yaw + DECLINATION_DEG + HEADING_OFFSET_DEG;
  while (h < 0)    h += 360;
  while (h >= 360) h -= 360;
  headingTrue = h;
}

bool imuFresh() { return millis() - imuLastDataMs < 500; }

// =====================================================================
// Mark: compute where the laser is pointing
// =====================================================================
void markTarget() {
  bool fix = gpsHasFix();
  if (!manualPos && !fix && !USE_SIM_GPS_WHEN_NO_FIX) { Serial.println(">> MARK: no GPS fix"); return; }
  if (!laserFresh() || laserDist <= 0) { Serial.println(">> MARK: no laser reading (out of range?)"); return; }
  if (!imuFresh()) { Serial.println(">> MARK: no IMU data"); return; }

  double lat = manualPos ? manLat : (fix ? gpsData.lat : SIM_LAT);
  double lon = manualPos ? manLon : (fix ? gpsData.lon : SIM_LON);
  float  alt = (manualPos && manAltSet) ? manAlt : (fix ? gpsData.altMSL : SIM_ALT);

  float heading, pitch, roll;
  getOrientation(heading, pitch, roll);

  const double R = 6371000.0;
  double horiz = laserDist * cos(pitch * DEG_TO_RAD);
  double north = horiz * cos(heading * DEG_TO_RAD);
  double east  = horiz * sin(heading * DEG_TO_RAD);

  double tLat = lat + (north / R) * RAD_TO_DEG;
  double tLon = lon + (east / (R * cos(lat * DEG_TO_RAD))) * RAD_TO_DEG;
  float  tAlt = alt + laserDist * sin(pitch * DEG_TO_RAD);

  Serial.printf("\n>> MARK%s\n", manualPos ? " (MANUAL position)" : (fix ? "" : " (SIM position, no GPS fix)"));
  if (manualPos || !fix)
    Serial.printf("   you:    %.7f, %.7f  alt %.1f m\n", lat, lon, alt);
  else
    Serial.printf("   you:    %.7f, %.7f  alt %.1f m  (sats %u, acc %.1f m)\n",
                  lat, lon, alt, gpsData.numSV, gpsData.hAcc);
  Serial.printf("   aim:    range %.2f m  heading %.1f  pitch %.1f  cal %u/%u\n",
                laserDist, heading, pitch, magAcc, rvAcc);
  Serial.printf("   TARGET: %.7f, %.7f  alt %.1f m\n", tLat, tLon, tAlt);
  Serial.printf("   map:    https://maps.google.com/?q=%.7f,%.7f\n\n", tLat, tLon);
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== Laser Coordinate Marker ===");

  imuStart();
  Serial.println("IMU started");

  GPSSerial.setRxBufferSize(1024);
  GPSSerial.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial.println("GPS started (UBX 115200)");

  LaserSerial.setRxBufferSize(1024);
  LaserSerial.begin(115200, SERIAL_8N1, LASER_RX, LASER_TX);
  Serial.println("Laser started (MAVLink 115200)");

  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Serial.println("Keys: m = mark, s = save IMU cal, p lat,lon[,alt] + Enter = manual position");
  Serial.println("Button on GPIO 4 = mark\n");
}

void loop() {
  // IMU
  while (imuReadPacket()) imuHandlePacket();
  if (imuResetSeen) { Serial.println("(IMU reset, re-enabling)"); imuResetSeen = false; imuEnableAll(); }

  // Auto-restart the IMU if it goes quiet
  if (millis() - imuLastDataMs > 2000) {
    imuRestarts++;
    Serial.printf("(IMU not responding, restarting it #%lu)\n", (unsigned long)imuRestarts);
    imuStart();
  }

  // GPS + laser
  while (GPSSerial.available())   ubxFeed(GPSSerial.read());
  while (LaserSerial.available()) laserFeed(LaserSerial.read());

  // Keys: 'm' and 's' act immediately; 'p' collects the rest of the line until Enter
  static bool   inCmd = false;
  static String cmdBuf;
  while (Serial.available()) {
    char c = Serial.read();
    if (inCmd) {
      if (c == '\n' || c == '\r') {
        inCmd = false;
        cmdBuf.trim();
        double a, b, h;
        int n = sscanf(cmdBuf.c_str(), "%lf , %lf , %lf", &a, &b, &h);
        if (cmdBuf.length() == 0) {
          manualPos = false; manAltSet = false;
          Serial.println(">> Manual position cleared, using GPS");
        } else if (n >= 2 && a > -90 && a < 90 && b > -180 && b < 180) {
          manualPos = true; manLat = a; manLon = b;
          manAltSet = (n == 3); if (manAltSet) manAlt = h;
          if (manAltSet)
            Serial.printf(">> Position set to %.7f, %.7f  alt %.1f m (manual, overrides GPS)\n", a, b, h);
          else
            Serial.printf(">> Position set to %.7f, %.7f (manual, altitude still from GPS)\n", a, b);
        } else {
          Serial.println(">> Couldn't read that. Format: p 40.8073830,-73.9596055  or  p 40.8073830,-73.9596055,45");
        }
        cmdBuf = "";
      } else if (cmdBuf.length() < 60) cmdBuf += c;
    }
    else if (c == 'p') { inCmd = true; cmdBuf = ""; }
    else if (c == 'm') markTarget();
    else if (c == 's') { Serial.println(">> Saving IMU calibration..."); imuCommand(0x06, nullptr, 0); }
  }

  // Button: mark on press (debounced)
  static bool     lastBtn = HIGH;
  static uint32_t lastBtnMs = 0;
  bool btn = digitalRead(PIN_BUTTON);
  if (btn != lastBtn && millis() - lastBtnMs > 50) {
    lastBtnMs = millis();
    lastBtn = btn;
    if (btn == LOW) markTarget();   // pressed
  }

  // Status line
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    float heading, pitch, roll;
    getOrientation(heading, pitch, roll);

    if (imuFresh()) Serial.printf("hdg %5.1f pitch %5.1f cal %u/%u | ", heading, pitch, magAcc, rvAcc);
    else            Serial.print("IMU: no data       | ");

    if (!laserFresh())          Serial.printf("laser: no data (ok %lu bad %lu) | ", (unsigned long)laserGood, (unsigned long)laserBad);
    else if (!laserInRange)     Serial.print("laser: out of range | ");
    else                        Serial.printf("laser %6.2f m | ", laserDist);

    if (manualPos)
      if (manAltSet)
        Serial.printf("POS (manual) %.7f, %.7f alt %.1f | GPS %s\n", manLat, manLon, manAlt, gpsHasFix() ? "fix" : "no fix");
      else
        Serial.printf("POS (manual) %.7f, %.7f | GPS %s\n", manLat, manLon, gpsHasFix() ? "fix" : "no fix");
    else if (gpsHasFix())
      Serial.printf("GPS %.7f, %.7f sats %u acc %.1f m\n",
                    gpsData.lat, gpsData.lon, gpsData.numSV, gpsData.hAcc);
    else
      Serial.printf("GPS no fix (ubx ok %lu)\n", (unsigned long)ubxGood);
  }
}