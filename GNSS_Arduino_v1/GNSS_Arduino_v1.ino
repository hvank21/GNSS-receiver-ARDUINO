#include <U8g2lib.h>
#include <SPI.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// =====================================================
// OLED SPI 128x64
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
// Одна кнопка перемикання сторінок
// =====================================================
const int BTN_PAGE = 2;

// =====================================================
// Параметри
// =====================================================
const uint32_t SAT_TIMEOUT_MS = 15000;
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
// Сторінки
// =====================================================
enum PageType {
  PAGE_STATUS = 0,
  PAGE_SKYPLOT = 1,
  PAGE_SNR = 2,
  PAGE_COUNT = 3
};

int currentPage = PAGE_STATUS;

// =====================================================
// Debounce кнопки
// =====================================================
struct ButtonState {
  int pin;
  bool lastStable;
  bool lastRead;
  uint32_t lastChangeMs;
};

ButtonState btnPage = {BTN_PAGE, HIGH, HIGH, 0};
const uint32_t DEBOUNCE_MS = 35;

// =====================================================
// Допоміжні функції
// =====================================================
static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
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

// =====================================================
// NMEA GSV parser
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
// Кнопка з debounce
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

void handleButton() {
  if (buttonPressed(btnPage)) {
    currentPage++;
    if (currentPage >= PAGE_COUNT) currentPage = 0;
  }
}

// =====================================================
// Заголовок
// =====================================================
void drawHeader(const char* title, int pageNum) {
  u8g2.setDrawColor(1);
  u8g2.drawBox(0, 0, 128, 10);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(2, 7, title);

  char buf[12];
  snprintf(buf, sizeof(buf), "%d/3", pageNum);
  u8g2.drawStr(108, 7, buf);

  u8g2.setDrawColor(1);
}

// =====================================================
// Компас
// =====================================================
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

// =====================================================
// STATUS
// =====================================================
void drawPageStatus() {
  drawHeader("GNSS STATUS", 1);

  bool fix = gps.location.isValid() && gps.location.age() < 3000;

  u8g2.setFont(u8g2_font_5x8_tf);

  if (fix) {
    u8g2.drawFrame(2, 13, 38, 12);
    u8g2.drawBox(3, 14, 36, 10);
    u8g2.setDrawColor(0);
    u8g2.drawStr(12, 22, "FIX");
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawFrame(2, 13, 38, 12);
    u8g2.drawStr(8, 22, "NOFIX");
  }

  char buf[32];

  snprintf(buf, sizeof(buf), "USED:%02d", gps.satellites.isValid() ? gps.satellites.value() : 0);
  u8g2.drawStr(48, 16, buf);

  snprintf(buf, sizeof(buf), "VIEW:%02d", countVisibleSats());
  u8g2.drawStr(88, 16, buf);

  if (gps.time.isValid()) {
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d UTC",
             gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    snprintf(buf, sizeof(buf), "--:--:-- UTC");
  }
  u8g2.drawStr(2, 33, buf);

  if (gps.location.isValid()) {
    char latBuf[24];
    char lonBuf[24];
    dtostrf(gps.location.lat(), 9, 5, latBuf);
    dtostrf(gps.location.lng(), 9, 5, lonBuf);

    snprintf(buf, sizeof(buf), "LA%s", latBuf);
    u8g2.drawStr(2, 43, buf);

    snprintf(buf, sizeof(buf), "LO%s", lonBuf);
    u8g2.drawStr(2, 53, buf);
  } else {
    u8g2.drawStr(2, 43, "LAT ---");
    u8g2.drawStr(2, 53, "LON ---");
  }

  if (gps.speed.isValid()) {
    snprintf(buf, sizeof(buf), "%4.1fkm", gps.speed.kmph());
    u8g2.drawStr(2, 63, buf);
  } else {
    u8g2.drawStr(2, 63, "---km");
  }

  double crs = gps.course.isValid() ? gps.course.deg() : 0.0;
  drawCompassMini(104, 44, 16, crs);
}

// =====================================================
// SKY PLOT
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
  if (ty < 14)  ty = y + 6;

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(tx, ty, label);
}

void drawPageSkyPlot() {
  drawHeader("SKY PLOT", 2);

  const int cx = 42;
  const int cy = 38;
  const int r  = 24;

  drawSkyGrid(cx, cy, r);

  int idx[32];
  int n = getSortedSatIndices(idx, 32);

  for (int i = 0; i < n; i++) {
    drawSatOnSkyPlot(cx, cy, r, sats[idx[i]]);
  }

  u8g2.setFont(u8g2_font_5x8_tf);
  char buf[24];
  snprintf(buf, sizeof(buf), "VIEW %02d", n);
  u8g2.drawStr(80, 18, buf);

  int shown = (n > 4) ? 4 : n;
  for (int i = 0; i < shown; i++) {
    const SatInfo& s = sats[idx[i]];
    snprintf(buf, sizeof(buf), "%02d %03d/%02d", s.prn, s.az, s.elev);
    u8g2.drawStr(72, 29 + i * 9, buf);
  }
}

// =====================================================
// SNR / PRN
// =====================================================
void drawSnrBar(int x, int y, int w, int h, int snr) {
  u8g2.drawFrame(x, y, w, h);
  int fill = map(clampInt(snr, 0, 50), 0, 50, 0, w - 2);
  if (fill > 0) {
    u8g2.drawBox(x + 1, y + 1, fill, h - 2);
  }
}

void drawPageSnr() {
  drawHeader("SNR / PRN", 3);

  int idx[32];
  int n = getSortedSatIndices(idx, 32);

  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(2, 15, "PRN");
  u8g2.drawStr(20, 15, "BAR");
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

      drawSnrBar(18, y - 5, 70, 5, s.snr);

      char rightBuf[20];
      snprintf(rightBuf, sizeof(rightBuf), "%02d %02d", s.snr, s.elev);
      u8g2.drawStr(95, y, rightBuf);
    } else {
      u8g2.drawStr(2, y, "--");
    }
  }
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

    case PAGE_SKYPLOT:
      drawPageSkyPlot();
      break;

    case PAGE_SNR:
      drawPageSnr();
      break;
  }

  u8g2.sendBuffer();
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  pinMode(BTN_PAGE, INPUT_PULLUP);

  Serial.begin(115200);
  Serial1.begin(9600);

  clearSatTable();

  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(8, 22, "GNSS Dashboard");
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(16, 38, "UNO R4 + NEO-6M");
  u8g2.drawStr(12, 50, "SPI OLED 128x64");
  u8g2.sendBuffer();

  delay(1500);
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  readGpsStream();
  removeOldSats();
  handleButton();
  drawDashboard();
  delay(80);
}
