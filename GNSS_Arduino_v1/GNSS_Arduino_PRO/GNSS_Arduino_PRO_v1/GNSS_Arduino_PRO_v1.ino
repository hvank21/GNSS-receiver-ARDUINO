#include <U8g2lib.h>
#include <SPI.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// =====================================================
// OLED SPI 128x64
// Якщо не запрацює, спробуйте:
// U8G2_SSD1306_128X64_NONAME_F_4W_HW_SPI
// =====================================================
U8G2_SH1106_128X64_NONAME_F_4W_HW_SPI u8g2(
  U8G2_R0,
  10,   // CS
  9,    // DC
  8     // RESET
);

// =====================================================
// GPS
// =====================================================
TinyGPSPlus gps;

// =====================================================
// Кнопки
// D2 - перемикання вкладок
// D3 - зберегти ALT/LA/LO
// =====================================================
const int BTN_PAGE = 2;
const int BTN_SAVE = 3;

// =====================================================
// Параметри
// =====================================================
const uint32_t SAT_TIMEOUT_MS = 15000;
const uint32_t FIX_TIMEOUT_MS = 5000;
const int MAX_SATS = 32;

// =====================================================
// Дані супутників
// =====================================================
struct SatInfo {
  bool used;
  char sys;
  int prn;
  int elev;
  int az;
  int snr;
  uint32_t lastSeen;
};

SatInfo sats[MAX_SATS];

// =====================================================
// Буфер NMEA
// =====================================================
char nmeaLine[128];
int nmeaPos = 0;

// =====================================================
// Статус FIX з GSA
// 1 = NO FIX
// 2 = 2D FIX
// 3 = 3D FIX
// =====================================================
int fixMode = 1;
uint32_t lastFixModeUpdateMs = 0;

// =====================================================
// Збережені координати/висота
// =====================================================
bool savedPointValid = false;
double savedAlt = 0.0;
double savedLat = 0.0;
double savedLon = 0.0;
uint32_t lastSaveMs = 0;

// =====================================================
// Сторінки
// =====================================================
enum PageType {
  PAGE_STATUS = 0,
  PAGE_SPEED  = 1,
  PAGE_SKY    = 2,
  PAGE_SNR    = 3,
  PAGE_CHECK  = 4,
  PAGE_COUNT  = 5
};

int currentPage = PAGE_STATUS;

// =====================================================
// Debounce кнопок
// =====================================================
struct ButtonState {
  int pin;
  bool lastStable;
  bool lastRead;
  uint32_t lastChangeMs;
};

ButtonState btnPage = {BTN_PAGE, HIGH, HIGH, 0};
ButtonState btnSave = {BTN_SAVE, HIGH, HIGH, 0};

const uint32_t DEBOUNCE_MS = 35;

// =====================================================
// Допоміжні функції
// =====================================================
static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// Для LA / LO: порівняння до 3 знаків після коми
long round3(double x) {
  return lround(x * 1000.0);
}

bool equal3(double a, double b) {
  return round3(a) == round3(b);
}

// Для ALT: порівняння тільки цілої частини
long intPart(double x) {
  return (long)x;
}

bool equalAltInt(double a, double b) {
  return intPart(a) == intPart(b);
}

double getSpeedKmph() {
  if (gps.speed.isValid()) return gps.speed.kmph();
  return 0.0;
}

double getCourseDeg() {
  if (gps.course.isValid()) return gps.course.deg();
  return 0.0;
}

bool hasRecentFixMode() {
  return (millis() - lastFixModeUpdateMs) <= FIX_TIMEOUT_MS;
}

int getFixModeSafe() {
  if (hasRecentFixMode()) return fixMode;
  return 1;
}

const char* getFixText() {
  int fm = getFixModeSafe();
  if (fm == 3) return "3D FIX";
  if (fm == 2) return "2D FIX";
  return "NO FIX";
}

bool hasFix() {
  int fm = getFixModeSafe();
  return (fm == 2 || fm == 3);
}

bool hasCurrentNavForCompare() {
  return gps.location.isValid() && gps.altitude.isValid();
}

bool compareSavedToCurrent() {
  if (!savedPointValid) return false;
  if (!hasCurrentNavForCompare()) return false;

  bool altOk = equalAltInt(savedAlt, gps.altitude.meters());
  bool latOk = equal3(savedLat, gps.location.lat());
  bool lonOk = equal3(savedLon, gps.location.lng());

  return altOk && latOk && lonOk;
}

const char* courseToText(double deg) {
  if (deg >= 337.5 || deg < 22.5) return "N";
  if (deg < 67.5)   return "NE";
  if (deg < 112.5)  return "E";
  if (deg < 157.5)  return "SE";
  if (deg < 202.5)  return "S";
  if (deg < 247.5)  return "SW";
  if (deg < 292.5)  return "W";
  return "NW";
}

void clearSatTable() {
  for (int i = 0; i < MAX_SATS; i++) {
    sats[i].used = false;
    sats[i].sys = '?';
    sats[i].prn = 0;
    sats[i].elev = 0;
    sats[i].az = 0;
    sats[i].snr = 0;
    sats[i].lastSeen = 0;
  }
}

char detectSystemFromSentence(const char* s) {
  if (strncmp(s, "$GPGSV", 6) == 0) return 'G';
  if (strncmp(s, "$GLGSV", 6) == 0) return 'R';
  if (strncmp(s, "$GAGSV", 6) == 0) return 'E';
  if (strncmp(s, "$GBGSV", 6) == 0) return 'C';
  if (strncmp(s, "$BDGSV", 6) == 0) return 'C';
  if (strncmp(s, "$GNGSV", 6) == 0) return 'N';
  return '?';
}

int findSatIndex(char sys, int prn) {
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].used && sats[i].sys == sys && sats[i].prn == prn) {
      return i;
    }
  }
  return -1;
}

int findFreeSatIndex() {
  for (int i = 0; i < MAX_SATS; i++) {
    if (!sats[i].used) return i;
  }

  uint32_t oldest = 0xFFFFFFFFUL;
  int idx = 0;
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].lastSeen < oldest) {
      oldest = sats[i].lastSeen;
      idx = i;
    }
  }
  return idx;
}

void updateSat(char sys, int prn, int elev, int az, int snr) {
  if (prn <= 0) return;

  int idx = findSatIndex(sys, prn);
  if (idx < 0) idx = findFreeSatIndex();

  sats[idx].used = true;
  sats[idx].sys = sys;
  sats[idx].prn = prn;
  sats[idx].elev = clampInt(elev, 0, 90);
  sats[idx].az = ((az % 360) + 360) % 360;
  sats[idx].snr = clampInt(snr, 0, 99);
  sats[idx].lastSeen = millis();
}

void removeOldSats() {
  uint32_t now = millis();
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].used && (now - sats[i].lastSeen > SAT_TIMEOUT_MS)) {
      sats[i].used = false;
    }
  }
}

int countVisibleSats() {
  int n = 0;
  uint32_t now = millis();
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].used && (now - sats[i].lastSeen <= SAT_TIMEOUT_MS)) n++;
  }
  return n;
}

int getSortedSatIndices(int* outIdx, int maxOut) {
  int n = 0;
  uint32_t now = millis();

  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].used && (now - sats[i].lastSeen <= SAT_TIMEOUT_MS)) {
      if (n < maxOut) outIdx[n++] = i;
    }
  }

  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (sats[outIdx[j]].snr > sats[outIdx[i]].snr) {
        int t = outIdx[i];
        outIdx[i] = outIdx[j];
        outIdx[j] = t;
      }
    }
  }

  return n;
}

double averageSnrTop(int topN) {
  int idx[32];
  int n = getSortedSatIndices(idx, 32);
  if (n == 0) return 0.0;

  if (topN > n) topN = n;
  if (topN <= 0) return 0.0;

  long sum = 0;
  for (int i = 0; i < topN; i++) {
    sum += sats[idx[i]].snr;
  }
  return (double)sum / (double)topN;
}

// =====================================================
// Парсер GSV
// =====================================================
void parseGSVLine(const char* line) {
  if (!line || line[0] != '$') return;
  if (!strstr(line, "GSV")) return;

  char sys = detectSystemFromSentence(line);

  char buf[128];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* star = strchr(buf, '*');
  if (star) *star = '\0';

  char* fields[24];
  int nf = 0;

  char* saveptr = nullptr;
  char* tok = strtok_r(buf, ",", &saveptr);
  while (tok && nf < 24) {
    fields[nf++] = tok;
    tok = strtok_r(nullptr, ",", &saveptr);
  }

  if (nf < 8) return;

  for (int i = 4; i + 3 < nf; i += 4) {
    int prn  = atoi(fields[i]);
    int elev = atoi(fields[i + 1]);
    int az   = atoi(fields[i + 2]);
    int snr  = atoi(fields[i + 3]);

    if (prn > 0) {
      updateSat(sys, prn, elev, az, snr);
    }
  }
}

// =====================================================
// Парсер GSA
// =====================================================
void parseGSALine(const char* line) {
  if (!line || line[0] != '$') return;
  if (!strstr(line, "GSA")) return;

  char buf[128];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* star = strchr(buf, '*');
  if (star) *star = '\0';

  char* fields[24];
  int nf = 0;

  char* saveptr = nullptr;
  char* tok = strtok_r(buf, ",", &saveptr);
  while (tok && nf < 24) {
    fields[nf++] = tok;
    tok = strtok_r(nullptr, ",", &saveptr);
  }

  if (nf >= 3) {
    int mode = atoi(fields[2]);
    if (mode >= 1 && mode <= 3) {
      fixMode = mode;
      lastFixModeUpdateMs = millis();
    }
  }
}

// =====================================================
// GPS stream
// =====================================================
void readGpsStream() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();

    gps.encode(c);

    if (c == '\r') continue;

    if (c == '\n') {
      nmeaLine[nmeaPos] = '\0';

      if (nmeaPos > 6) {
        parseGSVLine(nmeaLine);
        parseGSALine(nmeaLine);
      }

      nmeaPos = 0;
    } else {
      if (nmeaPos < (int)sizeof(nmeaLine) - 1) {
        nmeaLine[nmeaPos++] = c;
      } else {
        nmeaPos = 0;
      }
    }
  }
}

// =====================================================
// Кнопки
// =====================================================
bool buttonPressed(ButtonState &b) {
  bool raw = digitalRead(b.pin);
  uint32_t now = millis();

  if (raw != b.lastRead) {
    b.lastRead = raw;
    b.lastChangeMs = now;
  }

  if ((now - b.lastChangeMs) > DEBOUNCE_MS) {
    if (b.lastStable != raw) {
      b.lastStable = raw;
      if (b.lastStable == LOW) {
        return true;
      }
    }
  }
  return false;
}

void saveCurrentPoint() {
  if (!gps.location.isValid() || !gps.altitude.isValid()) return;

  savedAlt = gps.altitude.meters();
  savedLat = gps.location.lat();
  savedLon = gps.location.lng();
  savedPointValid = true;
  lastSaveMs = millis();
}

void handleButtons() {
  if (buttonPressed(btnPage)) {
    currentPage++;
    if (currentPage >= PAGE_COUNT) currentPage = 0;
  }

  if (buttonPressed(btnSave)) {
    saveCurrentPoint();
    currentPage = PAGE_CHECK;
  }
}

// =====================================================
// Графіка
// =====================================================
void drawHeader(const char* title, int pageNum) {
  u8g2.setDrawColor(1);
  u8g2.drawBox(0, 0, 128, 10);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(2, 7, title);

  char buf[12];
  snprintf(buf, sizeof(buf), "%d/5", pageNum);
  u8g2.drawStr(108, 7, buf);

  u8g2.setDrawColor(1);
}

void drawFooterHint() {
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(76, 63, "D2:PAGE D3:SAVE");
}

void drawCompassMini(int cx, int cy, int r, double courseDeg) {
  u8g2.drawCircle(cx, cy, r);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(cx - 2, cy - r - 1, "N");
  u8g2.drawStr(cx - 2, cy + r + 6, "S");
  u8g2.drawStr(cx + r + 2, cy + 2, "E");
  u8g2.drawStr(cx - r - 6, cy + 2, "W");

  double ang = (courseDeg - 90.0) * 3.14159265358979323846 / 180.0;
  int x2 = cx + (int)((r - 3) * cos(ang));
  int y2 = cy + (int)((r - 3) * sin(ang));

  u8g2.drawLine(cx, cy, x2, y2);
  u8g2.drawDisc(x2, y2, 2);
}

void drawFixBadge(int x, int y, int mode) {
  const int w = 46;
  const int h = 12;

  if (mode == 3) {
    u8g2.drawFrame(x, y, w, h);
    u8g2.drawBox(x + 1, y + 1, w - 2, h - 2);
    u8g2.setDrawColor(0);
    u8g2.drawStr(x + 8, y + 9, "3D FIX");
    u8g2.setDrawColor(1);
  } else if (mode == 2) {
    u8g2.drawFrame(x, y, w, h);
    u8g2.drawFrame(x + 1, y + 1, w - 2, h - 2);
    u8g2.drawStr(x + 8, y + 9, "2D FIX");
  } else {
    u8g2.drawFrame(x, y, w, h);
    u8g2.drawStr(x + 6, y + 9, "NO FIX");
  }
}

void drawSpeedScale(int x, int y, int w, int h, int speedKmph) {
  u8g2.drawFrame(x, y, w, h);

  int vmax = 120;
  int fill = map(clampInt(speedKmph, 0, vmax), 0, vmax, 0, w - 2);
  if (fill > 0) {
    u8g2.drawBox(x + 1, y + 1, fill, h - 2);
  }

  for (int i = 0; i <= 6; i++) {
    int xx = x + (i * (w - 1)) / 6;
    u8g2.drawLine(xx, y + h, xx, y + h + 2);
  }

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(x - 1, y + h + 8, "0");
  u8g2.drawStr(x + w / 2 - 6, y + h + 8, "60");
  u8g2.drawStr(x + w - 12, y + h + 8, "120");
}

// =====================================================
// Page 1: STATUS
// =====================================================
void drawPageStatus() {
  drawHeader("GNSS PRO STATUS", 1);

  char buf[40];
  int fm = getFixModeSafe();

  u8g2.setFont(u8g2_font_5x8_tf);

  drawFixBadge(2, 13, fm);

  snprintf(buf, sizeof(buf), "USE:%02d", gps.satellites.isValid() ? gps.satellites.value() : 0);
  u8g2.drawStr(54, 16, buf);

  snprintf(buf, sizeof(buf), "VIEW:%02d", countVisibleSats());
  u8g2.drawStr(92, 16, buf);

  if (gps.time.isValid()) {
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d UTC",
             gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    snprintf(buf, sizeof(buf), "--:--:-- UTC");
  }
  u8g2.drawStr(2, 31, buf);

  if (gps.hdop.isValid()) {
    snprintf(buf, sizeof(buf), "HDOP:%3.1f", gps.hdop.hdop());
  } else {
    snprintf(buf, sizeof(buf), "HDOP:---");
  }
  u8g2.drawStr(2, 41, buf);

  if (gps.altitude.isValid()) {
    snprintf(buf, sizeof(buf), "ALT:%ldm", (long)gps.altitude.meters());
  } else {
    snprintf(buf, sizeof(buf), "ALT:---");
  }
  u8g2.drawStr(72, 41, buf);

  if (gps.location.isValid()) {
    char latBuf[20];
    char lonBuf[20];
    dtostrf(gps.location.lat(), 8, 4, latBuf);
    dtostrf(gps.location.lng(), 8, 4, lonBuf);

    snprintf(buf, sizeof(buf), "LA%s", latBuf);
    u8g2.drawStr(2, 52, buf);

    snprintf(buf, sizeof(buf), "LO%s", lonBuf);
    u8g2.drawStr(2, 61, buf);
  } else {
    u8g2.drawStr(2, 52, "LAT ---");
    u8g2.drawStr(2, 61, "LON ---");
  }
}

// =====================================================
// Page 2: SPEED + COMPASS
// =====================================================
void drawPageSpeed() {
  drawHeader("SPEED + COMPASS", 2);

  double spd = getSpeedKmph();
  double crs = getCourseDeg();
  const char* dir = courseToText(crs);

  char spdBuf[12];
  snprintf(spdBuf, sizeof(spdBuf), "%3d", (int)(spd + 0.5));

  u8g2.setFont(u8g2_font_logisoso24_tn);
  u8g2.drawStr(4, 38, spdBuf);

  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(64, 26, "km/h");

  drawCompassMini(104, 36, 18, crs);
  drawSpeedScale(4, 46, 120, 8, (int)(spd + 0.5));

  char buf[32];
  if (gps.course.isValid()) {
    snprintf(buf, sizeof(buf), "CRS %03d %s", (int)(crs + 0.5), dir);
  } else {
    snprintf(buf, sizeof(buf), "CRS ---");
  }

  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(4, 63, buf);
}

// =====================================================
// Page 3: SKY
// =====================================================
void drawSkyGrid(int cx, int cy, int r) {
  u8g2.drawCircle(cx, cy, r);
  u8g2.drawCircle(cx, cy, (r * 2) / 3);
  u8g2.drawCircle(cx, cy, r / 3);

  u8g2.drawLine(cx - r, cy, cx + r, cy);
  u8g2.drawLine(cx, cy - r, cx, cy + r);

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(cx - 2, cy - r - 1, "N");
  u8g2.drawStr(cx - 2, cy + r + 6, "S");
  u8g2.drawStr(cx + r + 2, cy + 2, "E");
  u8g2.drawStr(cx - r - 6, cy + 2, "W");
}

void drawSatOnSkyPlot(int cx, int cy, int r, const SatInfo& s) {
  float rr = r * (90.0f - s.elev) / 90.0f;
  float ang = (s.az - 90.0f) * 3.14159265358979323846f / 180.0f;

  int x = cx + (int)(rr * cos(ang));
  int y = cy + (int)(rr * sin(ang));

  int rad = 2;
  if (s.snr >= 35) rad = 3;

  u8g2.drawDisc(x, y, rad);

  char label[6];
  snprintf(label, sizeof(label), "%02d", s.prn);

  int tx = x + 4;
  int ty = y - 2;

  if (tx > 115) tx = x - 10;
  if (ty < 14) ty = y + 6;

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(tx, ty, label);
}

void drawPageSky() {
  drawHeader("SKY PLOT", 3);

  const int cx = 38;
  const int cy = 38;
  const int r  = 24;

  drawSkyGrid(cx, cy, r);

  int idx[32];
  int n = getSortedSatIndices(idx, 32);

  for (int i = 0; i < n; i++) {
    drawSatOnSkyPlot(cx, cy, r, sats[idx[i]]);
  }

  char buf[24];
  u8g2.setFont(u8g2_font_5x8_tf);

  snprintf(buf, sizeof(buf), "V%02d", n);
  u8g2.drawStr(78, 18, buf);

  double asnr = averageSnrTop(4);
  snprintf(buf, sizeof(buf), "A%02d", (int)(asnr + 0.5));
  u8g2.drawStr(102, 18, buf);

  int shown = (n > 4) ? 4 : n;
  for (int i = 0; i < shown; i++) {
    const SatInfo& s = sats[idx[i]];
    snprintf(buf, sizeof(buf), "%02d %03d/%02d", s.prn, s.az, s.elev);
    u8g2.drawStr(72, 29 + i * 9, buf);
  }
}

// =====================================================
// Page 4: SNR
// =====================================================
void drawSnrBar(int x, int y, int w, int h, int snr) {
  u8g2.drawFrame(x, y, w, h);
  int fill = map(clampInt(snr, 0, 50), 0, 50, 0, w - 2);
  if (fill > 0) {
    u8g2.drawBox(x + 1, y + 1, fill, h - 2);
  }
}

void drawPageSnr() {
  drawHeader("SNR / PRN", 4);

  int idx[32];
  int n = getSortedSatIndices(idx, 32);

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(2, 15, "P");
  u8g2.drawStr(14, 15, "BAR");
  u8g2.drawStr(98, 15, "SNR EL");
  u8g2.drawLine(0, 17, 127, 17);

  int rows = 6;
  for (int i = 0; i < rows; i++) {
    int y = 25 + i * 7;

    if (i < n) {
      const SatInfo& s = sats[idx[i]];

      char prnBuf[8];
      snprintf(prnBuf, sizeof(prnBuf), "%02d", s.prn);
      u8g2.drawStr(2, y, prnBuf);

      drawSnrBar(14, y - 5, 74, 5, s.snr);

      char rightBuf[20];
      snprintf(rightBuf, sizeof(rightBuf), "%02d %02d", s.snr, s.elev);
      u8g2.drawStr(95, y, rightBuf);
    } else {
      u8g2.drawStr(2, y, "--");
    }
  }
}

// =====================================================
// Page 5: CHECK SAVED ALT/LA/LO
// ALT -> тільки ціла частина
// LA/LO -> до 3 знаків після коми
// =====================================================
void drawStatusBoxCheck(int x, int y, bool ok) {
  if (ok) {
    u8g2.drawFrame(x, y, 28, 12);
    u8g2.drawBox(x + 1, y + 1, 26, 10);
    u8g2.setDrawColor(0);
    u8g2.drawStr(x + 7, y + 9, "OK");
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawFrame(x, y, 38, 12);
    u8g2.drawStr(x + 4, y + 9, "ERROR");
  }
}

void drawPageCheck() {
  drawHeader("SAVE / CHECK", 5);
  u8g2.setFont(u8g2_font_4x6_tf);

  if (!savedPointValid) {
    u8g2.drawStr(2, 20, "NO SAVED POINT");
    u8g2.drawStr(2, 31, "PRESS D3 TO SAVE");

    if (gps.location.isValid() && gps.altitude.isValid()) {
      char buf[32];
      snprintf(buf, sizeof(buf), "ALT %ld", (long)gps.altitude.meters());
      u8g2.drawStr(2, 45, buf);

      snprintf(buf, sizeof(buf), "LA %.3f", gps.location.lat());
      u8g2.drawStr(2, 54, buf);

      snprintf(buf, sizeof(buf), "LO %.3f", gps.location.lng());
      u8g2.drawStr(2, 63, buf);
    } else {
      u8g2.drawStr(2, 45, "CURRENT NAV INVALID");
    }
    return;
  }

  bool navValid = hasCurrentNavForCompare();
  bool altOk = false;
  bool latOk = false;
  bool lonOk = false;

  if (navValid) {
    altOk = equalAltInt(savedAlt, gps.altitude.meters());
    latOk = equal3(savedLat, gps.location.lat());
    lonOk = equal3(savedLon, gps.location.lng());
  }

  bool allOk = navValid && altOk && latOk && lonOk;

  drawStatusBoxCheck(88, 12, allOk);

  char buf[40];

  snprintf(buf, sizeof(buf), "S ALT %ld", intPart(savedAlt));
  u8g2.drawStr(2, 19, buf);

  snprintf(buf, sizeof(buf), "S LA  %.3f", savedLat);
  u8g2.drawStr(2, 28, buf);

  snprintf(buf, sizeof(buf), "S LO  %.3f", savedLon);
  u8g2.drawStr(2, 37, buf);

  if (navValid) {
    snprintf(buf, sizeof(buf), "C ALT %ld", intPart(gps.altitude.meters()));
    u8g2.drawStr(2, 46, buf);

    snprintf(buf, sizeof(buf), "C LA  %.3f", gps.location.lat());
    u8g2.drawStr(2, 55, buf);

    snprintf(buf, sizeof(buf), "C LO  %.3f", gps.location.lng());
    u8g2.drawStr(2, 64, buf);
  } else {
    u8g2.drawStr(2, 50, "CURRENT NAV INVALID");
    return;
  }

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(92, 28, altOk ? "A:OK"  : "A:ER");
  u8g2.drawStr(92, 37, latOk ? "LA:OK" : "LA:ER");
  u8g2.drawStr(92, 46, lonOk ? "LO:OK" : "LO:ER");
}

// =====================================================
// Dashboard
// =====================================================
void drawDashboard() {
  u8g2.clearBuffer();

  switch (currentPage) {
    case PAGE_STATUS:
      drawPageStatus();
      break;
    case PAGE_SPEED:
      drawPageSpeed();
      break;
    case PAGE_SKY:
      drawPageSky();
      break;
    case PAGE_SNR:
      drawPageSnr();
      break;
    case PAGE_CHECK:
      drawPageCheck();
      break;
  }

  drawFooterHint();
  u8g2.sendBuffer();
}

// =====================================================
// Setup
// =====================================================
void setup() {
  pinMode(BTN_PAGE, INPUT_PULLUP);
  pinMode(BTN_SAVE, INPUT_PULLUP);

  Serial.begin(115200);
  Serial1.begin(9600);

  clearSatTable();

  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(18, 20, "GNSS PRO");
  u8g2.drawStr(6, 36, "UNO R4 + NEO-6M");
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(14, 52, "SPI OLED 128x64");
  u8g2.sendBuffer();

  delay(1500);
}

// =====================================================
// Loop
// =====================================================
void loop() {
  readGpsStream();
  removeOldSats();
  handleButtons();
  drawDashboard();
  delay(80);
}
