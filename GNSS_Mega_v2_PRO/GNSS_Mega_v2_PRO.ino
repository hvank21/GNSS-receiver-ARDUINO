#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

// ===================== COLORS =====================
#define ST77XX_DARKGREY 0x7BEF
#define ST77XX_MIDBLUE  0x0015
#define ST77XX_ORANGE   0xFD20
#define COL_GPS         ST77XX_GREEN
#define COL_GLO         ST77XX_CYAN
#define COL_BDS         ST77XX_YELLOW
#define COL_GAL         ST77XX_MAGENTA
#define COL_QZS         ST77XX_ORANGE
#define COL_GN          ST77XX_WHITE

// ===================== TFT =====================
#define TFT_CS   10
#define TFT_DC   9
#define TFT_RST  8
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// ===================== EC11 =====================
#define ENC_A    6
#define ENC_B    7
#define ENC_SW   5

// ===================== GPS =====================
TinyGPSPlus gps;

// ===================== PAGES =====================
enum Page {
  PAGE_NAV = 0,
  PAGE_SPEED,
  PAGE_SAT,
  PAGE_SNR,
  PAGE_EL,
  PAGE_INFO,
  PAGE_COUNT
};

int currentPage = 0;
int lastDrawnPage = -1;

// ===================== SNR MODE =====================
enum SnrMode {
  SNR_GSV_ORDER = 0,
  SNR_SORT_BY_SNR
};

int snrMode = SNR_GSV_ORDER;

// ===================== INPUT / TIMERS =====================
int lastA = HIGH;
int lastButtonReading = HIGH;
int stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;
unsigned long lastUiUpdate = 0;
unsigned long lastDebugPrint = 0;

// ===================== GSV =====================
struct SatInfo {
  int prn;
  int el;
  int az;
  int snr;
  char sys;
  bool valid;
};

const uint8_t MAX_SATS = 40;
SatInfo sats[MAX_SATS];
SatInfo satsSorted[MAX_SATS];

char nmeaLine[128];
uint8_t nmeaPos = 0;

// ===================== TEXT BUFFERS =====================
char buf1[24];
char buf2[24];
char buf3[24];
char buf4[24];

// ============================================================
// MATH
// ============================================================

double deg2rad(double deg) {
  return deg * 3.14159265358979323846 / 180.0;
}

// ============================================================
// FIX STATUS
// ============================================================

const char* fixText() {
  if (!gps.location.isValid()) return "NO FIX";
  if (gps.altitude.isValid()) return "3D FIX";
  if (gps.satellites.isValid() && gps.satellites.value() >= 4) return "2D FIX";
  return "NO FIX";
}

uint16_t fixColor() {
  if (!gps.location.isValid()) return ST77XX_RED;
  if (gps.altitude.isValid()) return ST77XX_GREEN;
  if (gps.satellites.isValid() && gps.satellites.value() >= 4) return ST77XX_YELLOW;
  return ST77XX_RED;
}

// ============================================================
// GPS -> TEXT
// ============================================================

void safeCopy(char* out, size_t n, const char* txt) {
  strncpy(out, txt, n);
  out[n - 1] = '\0';
}

void formatLat(char* out, size_t n) {
  if (gps.location.isValid()) dtostrf(gps.location.lat(), 0, 6, out);
  else safeCopy(out, n, "---");
}

void formatLon(char* out, size_t n) {
  if (gps.location.isValid()) dtostrf(gps.location.lng(), 0, 6, out);
  else safeCopy(out, n, "---");
}

void formatAlt(char* out, size_t n) {
  char tmp[16];
  if (gps.altitude.isValid()) {
    dtostrf(gps.altitude.meters(), 0, 1, tmp);
    snprintf(out, n, "%s m", tmp);
  } else safeCopy(out, n, "---");
}

void formatSpeed(char* out, size_t n) {
  if (gps.speed.isValid()) dtostrf(gps.speed.kmph(), 0, 1, out);
  else safeCopy(out, n, "---");
}

void formatCourse(char* out, size_t n) {
  if (gps.course.isValid()) dtostrf(gps.course.deg(), 0, 1, out);
  else safeCopy(out, n, "---");
}

void formatHdop(char* out, size_t n) {
  if (gps.hdop.isValid()) dtostrf(gps.hdop.hdop(), 0, 1, out);
  else safeCopy(out, n, "---");
}

void formatUsedSats(char* out, size_t n) {
  if (gps.satellites.isValid()) snprintf(out, n, "%lu", gps.satellites.value());
  else safeCopy(out, n, "---");
}

void formatDate(char* out, size_t n) {
  if (gps.date.isValid()) {
    snprintf(out, n, "%02d.%02d.%04d",
             gps.date.day(),
             gps.date.month(),
             gps.date.year());
  } else safeCopy(out, n, "--.--.----");
}

void formatTime(char* out, size_t n) {
  if (gps.time.isValid()) {
    snprintf(out, n, "%02d:%02d:%02d",
             gps.time.hour(),
             gps.time.minute(),
             gps.time.second());
  } else safeCopy(out, n, "--:--:--");
}

// ============================================================
// GSV TABLE
// ============================================================

void clearSatTable() {
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    sats[i].prn = 0;
    sats[i].el = 0;
    sats[i].az = 0;
    sats[i].snr = 0;
    sats[i].sys = '?';
    sats[i].valid = false;
  }
}

char detectSystemChar(const char* line) {
  if (strncmp(line, "$GPGSV", 6) == 0) return 'G';
  if (strncmp(line, "$GLGSV", 6) == 0) return 'R';
  if (strncmp(line, "$BDGSV", 6) == 0) return 'B';
  if (strncmp(line, "$GAGSV", 6) == 0) return 'A';
  if (strncmp(line, "$GQGSV", 6) == 0) return 'Q';
  if (strncmp(line, "$GNGSV", 6) == 0) return 'N';
  return '?';
}

int getFieldIndexStart(const char* s, int fieldIndex) {
  int idx = 0;
  int currentField = 0;
  if (fieldIndex == 0) return 0;

  while (s[idx] != '\0') {
    if (s[idx] == ',') {
      currentField++;
      if (currentField == fieldIndex) return idx + 1;
    }
    if (s[idx] == '*') break;
    idx++;
  }
  return -1;
}

void getField(const char* s, int fieldIndex, char* out, size_t n) {
  int start = getFieldIndexStart(s, fieldIndex);
  if (start < 0) {
    out[0] = 0;
    return;
  }

  size_t k = 0;
  int i = start;
  while (s[i] != '\0' && s[i] != ',' && s[i] != '*' && k < n - 1) {
    out[k++] = s[i++];
  }
  out[k] = 0;
}

int toIntSafe(const char* s) {
  if (s[0] == 0) return 0;
  return atoi(s);
}

void addOrUpdateSat(int prn, int el, int az, int snr, char sys) {
  if (prn <= 0) return;

  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid && sats[i].prn == prn && sats[i].sys == sys) {
      sats[i].el = el;
      sats[i].az = az;
      sats[i].snr = snr;
      return;
    }
  }

  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) {
      sats[i].prn = prn;
      sats[i].el = el;
      sats[i].az = az;
      sats[i].snr = snr;
      sats[i].sys = sys;
      sats[i].valid = true;
      return;
    }
  }
}

int visibleSatCount() {
  int c = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid) c++;
  }
  return c;
}

void copyVisibleSatsToSorted() {
  for (uint8_t i = 0; i < MAX_SATS; i++) satsSorted[i] = sats[i];
}

void sortSatsSortedBySnr() {
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    for (uint8_t j = i + 1; j < MAX_SATS; j++) {
      int si = satsSorted[i].valid ? satsSorted[i].snr : -1;
      int sj = satsSorted[j].valid ? satsSorted[j].snr : -1;
      if (sj > si) {
        SatInfo tmp = satsSorted[i];
        satsSorted[i] = satsSorted[j];
        satsSorted[j] = tmp;
      }
    }
  }
}

void parseGSVLine(const char* line) {
  char sys = detectSystemChar(line);
  if (sys == '?') return;

  char f[16];
  getField(line, 2, f, sizeof(f));
  int msgNum = toIntSafe(f);

  if ((sys == 'G' || sys == 'N') && msgNum == 1) {
    clearSatTable();
  }

  for (int block = 0; block < 4; block++) {
    int baseField = 4 + block * 4;

    char a[16], b[16], c[16], d[16];
    getField(line, baseField + 0, a, sizeof(a));
    getField(line, baseField + 1, b, sizeof(b));
    getField(line, baseField + 2, c, sizeof(c));
    getField(line, baseField + 3, d, sizeof(d));

    int prn = toIntSafe(a);
    int el  = toIntSafe(b);
    int az  = toIntSafe(c);
    int snr = toIntSafe(d);

    if (prn > 0) addOrUpdateSat(prn, el, az, snr, sys);
  }
}

void feedNmeaChar(char c) {
  if (c == '\r') return;

  if (c == '\n') {
    nmeaLine[nmeaPos] = '\0';
    if (nmeaPos > 6) parseGSVLine(nmeaLine);
    nmeaPos = 0;
    return;
  }

  if (nmeaPos < sizeof(nmeaLine) - 1) nmeaLine[nmeaPos++] = c;
  else nmeaPos = 0;
}

// ============================================================
// GPS READ
// ============================================================

void readGPS() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    gps.encode(c);
    feedNmeaChar(c);
  }
}

// ============================================================
// UI HELPERS
// ============================================================

const char* systemName(char sys) {
  if (sys == 'G') return "GPS";
  if (sys == 'R') return "GLO";
  if (sys == 'B') return "BDS";
  if (sys == 'A') return "GAL";
  if (sys == 'Q') return "QZS";
  if (sys == 'N') return "GN";
  return "?";
}

uint16_t systemColor(char sys) {
  if (sys == 'G') return COL_GPS;
  if (sys == 'R') return COL_GLO;
  if (sys == 'B') return COL_BDS;
  if (sys == 'A') return COL_GAL;
  if (sys == 'Q') return COL_QZS;
  return COL_GN;
}

void drawHeader(const char* title) {
  tft.fillRect(0, 0, 320, 26, ST77XX_BLUE);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setTextSize(2);
  tft.setCursor(8, 5);
  tft.print(title);
}

void drawFooter(const char* text) {
  tft.fillRect(0, 222, 320, 18, ST77XX_DARKGREY);
  tft.setTextColor(ST77XX_WHITE, ST77XX_DARKGREY);
  tft.setTextSize(1);
  tft.setCursor(5, 227);
  tft.print(text);
}

void drawCard(int x, int y, int w, int h, uint16_t color) {
  tft.drawRoundRect(x, y, w, h, 6, color);
}

void drawCompassRose(int cx, int cy, int r) {
  tft.drawCircle(cx, cy, r, ST77XX_WHITE);
  tft.drawCircle(cx, cy, r - 1, ST77XX_WHITE);
  tft.drawLine(cx, cy - r, cx, cy + r, ST77XX_DARKGREY);
  tft.drawLine(cx - r, cy, cx + r, cy, ST77XX_DARKGREY);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(cx - 3, cy - r - 10); tft.print("N");
  tft.setCursor(cx - 3, cy + r + 3);  tft.print("S");
  tft.setCursor(cx + r + 4, cy - 3);  tft.print("E");
  tft.setCursor(cx - r - 10, cy - 3); tft.print("W");
}

void drawArrowAngle(int cx, int cy, int len, double angleDeg, uint16_t color) {
  double a = deg2rad(angleDeg - 90.0);
  int x2 = cx + (int)(cos(a) * len);
  int y2 = cy + (int)(sin(a) * len);

  tft.drawLine(cx, cy, x2, y2, color);

  double a1 = deg2rad(angleDeg + 140.0 - 90.0);
  double a2 = deg2rad(angleDeg - 140.0 - 90.0);

  int hx1 = x2 + (int)(cos(a1) * 10);
  int hy1 = y2 + (int)(sin(a1) * 10);
  int hx2 = x2 + (int)(cos(a2) * 10);
  int hy2 = y2 + (int)(sin(a2) * 10);

  tft.drawLine(x2, y2, hx1, hy1, color);
  tft.drawLine(x2, y2, hx2, hy2, color);
}

void drawGpsCircle(int x, int y, uint16_t col) {
  tft.fillCircle(x, y, 3, col);
  tft.drawCircle(x, y, 3, ST77XX_WHITE);
}

void drawGloSquare(int x, int y, uint16_t col) {
  tft.fillRect(x - 3, y - 3, 7, 7, col);
  tft.drawRect(x - 3, y - 3, 7, 7, ST77XX_WHITE);
}

void drawBdsTriangle(int x, int y, uint16_t col) {
  tft.fillTriangle(x, y - 4, x - 4, y + 3, x + 4, y + 3, col);
  tft.drawTriangle(x, y - 4, x - 4, y + 3, x + 4, y + 3, ST77XX_WHITE);
}

void drawGalDiamond(int x, int y, uint16_t col) {
  tft.fillTriangle(x, y - 4, x - 4, y, x, y + 4, col);
  tft.fillTriangle(x, y - 4, x + 4, y, x, y + 4, col);
  tft.drawTriangle(x, y - 4, x - 4, y, x, y + 4, ST77XX_WHITE);
  tft.drawTriangle(x, y - 4, x + 4, y, x, y + 4, ST77XX_WHITE);
}

void drawQzsCross(int x, int y, uint16_t col) {
  tft.drawLine(x - 3, y - 3, x + 3, y + 3, col);
  tft.drawLine(x - 3, y + 3, x + 3, y - 3, col);
  tft.drawCircle(x, y, 1, ST77XX_WHITE);
}

void drawGenericDot(int x, int y, uint16_t col) {
  tft.fillCircle(x, y, 2, col);
  tft.drawCircle(x, y, 2, ST77XX_WHITE);
}

void drawSatSymbol(int x, int y, char sys) {
  uint16_t col = systemColor(sys);

  if (sys == 'G') drawGpsCircle(x, y, col);
  else if (sys == 'R') drawGloSquare(x, y, col);
  else if (sys == 'B') drawBdsTriangle(x, y, col);
  else if (sys == 'A') drawGalDiamond(x, y, col);
  else if (sys == 'Q') drawQzsCross(x, y, col);
  else drawGenericDot(x, y, col);
}

// ============================================================
// FRAMES
// ============================================================

void drawNavFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("NAV");

  drawCard(6, 34, 150, 74, ST77XX_CYAN);
  drawCard(164, 34, 150, 74, ST77XX_CYAN);
  drawCard(6, 114, 150, 74, ST77XX_WHITE);
  drawCard(164, 114, 150, 74, ST77XX_GREEN);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(14, 42);  tft.print("LAT");
  tft.setCursor(172, 42); tft.print("LON");
  tft.setCursor(14, 122); tft.print("ALT");
  tft.setCursor(172, 122); tft.print("FIX");

  drawFooter("EC11: page   K0: refresh");
}

void drawSpeedFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("SPEED");

  drawCard(6, 34, 145, 85, ST77XX_GREEN);
  drawCard(6, 126, 145, 60, ST77XX_YELLOW);
  drawCard(164, 34, 150, 152, ST77XX_WHITE);

  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(14, 42);  tft.print("SPD, km/h");
  tft.setCursor(14, 134); tft.print("COURSE, deg");
  tft.setCursor(214, 42); tft.print("COMPASS");

  drawFooter("EC11: page   K0: refresh");
}

void drawSatFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("SAT");

  drawCard(6, 30, 68, 30, ST77XX_GREEN);
  drawCard(80, 30, 68, 30, ST77XX_WHITE);
  drawCard(154, 30, 160, 30, ST77XX_GREEN);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(10, 34);  tft.print("USED");
  tft.setCursor(84, 34);  tft.print("HDOP");
  tft.setCursor(158, 34); tft.print("FIX");

  tft.fillRect(6, 68, 308, 18, ST77XX_MIDBLUE);
  tft.setTextColor(ST77XX_WHITE, ST77XX_MIDBLUE);
  tft.setCursor(10, 73);  tft.print("SYS");
  tft.setCursor(44, 73);  tft.print("PRN");
  tft.setCursor(88, 73);  tft.print("EL");
  tft.setCursor(132, 73); tft.print("AZ");
  tft.setCursor(186, 73); tft.print("SNR");
}

void drawSnrFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("SNR");

  const int chartX = 8;
  const int chartY = 38;
  const int chartW = 304;
  const int chartH = 162;
  const int baseY  = chartY + chartH;

  tft.drawRect(chartX, chartY, chartW, chartH + 1, ST77XX_WHITE);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(1);

  for (int g = 0; g <= 5; g++) {
    int y = baseY - g * (chartH / 5);
    tft.drawFastHLine(chartX + 1, y, chartW - 2, ST77XX_DARKGREY);
    tft.setCursor(0, y - 3);
    tft.print(g * 10);
  }
}

void drawElFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("EL POLAR");

  int cx = 160;
  int cy = 122;
  int r = 82;

  tft.drawCircle(cx, cy, r, ST77XX_WHITE);
  tft.drawCircle(cx, cy, r * 2 / 3, ST77XX_DARKGREY);
  tft.drawCircle(cx, cy, r / 3, ST77XX_DARKGREY);

  tft.drawLine(cx, cy - r, cx, cy + r, ST77XX_DARKGREY);
  tft.drawLine(cx - r, cy, cx + r, cy, ST77XX_DARKGREY);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(cx - 3, cy - r - 10); tft.print("N");
  tft.setCursor(cx - 3, cy + r + 3);  tft.print("S");
  tft.setCursor(cx + r + 5, cy - 3);  tft.print("E");
  tft.setCursor(cx - r - 10, cy - 3); tft.print("W");

  tft.setCursor(18, 38);  tft.print("90");
  tft.setCursor(18, 68);  tft.print("60");
  tft.setCursor(18, 96);  tft.print("30");
  tft.setCursor(18, 122); tft.print("0");
}

void drawInfoFrame() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("INFO");

  drawCard(6, 34, 308, 152, ST77XX_CYAN);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setCursor(12, 44);  tft.print("UTC:");
  tft.setCursor(12, 76);  tft.print("DATE:");
  tft.setCursor(12, 108); tft.print("USED:");
  tft.setCursor(12, 140); tft.print("FIX:");
  tft.setCursor(12, 172); tft.print("VIS:");
}

void drawPageFrame() {
  switch (currentPage) {
    case PAGE_NAV:   drawNavFrame();   break;
    case PAGE_SPEED: drawSpeedFrame(); break;
    case PAGE_SAT:   drawSatFrame();   break;
    case PAGE_SNR:   drawSnrFrame();   break;
    case PAGE_EL:    drawElFrame();    break;
    case PAGE_INFO:  drawInfoFrame();  break;
  }
}

// ============================================================
// DATA UPDATES
// ============================================================

void updateNavData() {
  formatLat(buf1, sizeof(buf1));
  formatLon(buf2, sizeof(buf2));
  formatAlt(buf3, sizeof(buf3));

  tft.fillRect(12, 66, 140, 18, ST77XX_BLACK);
  tft.fillRect(170, 66, 140, 18, ST77XX_BLACK);
  tft.fillRect(12, 146, 140, 18, ST77XX_BLACK);
  tft.fillRect(170, 146, 140, 18, ST77XX_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(12, 66);  tft.print(buf1);
  tft.setCursor(170, 66); tft.print(buf2);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(12, 146); tft.print(buf3);

  tft.setTextColor(fixColor(), ST77XX_BLACK);
  tft.setCursor(170, 146); tft.print(fixText());
}

void updateSpeedData() {
  formatSpeed(buf1, sizeof(buf1));
  formatCourse(buf2, sizeof(buf2));

  tft.fillRect(14, 66, 125, 32, ST77XX_BLACK);
  tft.fillRect(14, 152, 125, 24, ST77XX_BLACK);
  tft.fillRect(180, 55, 118, 122, ST77XX_BLACK);

  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setTextSize(4);
  tft.setCursor(14, 66);
  tft.print(buf1);

  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setTextSize(3);
  tft.setCursor(14, 152);
  tft.print(buf2);

  int cx = 239;
  int cy = 116;
  int r = 50;
  drawCompassRose(cx, cy, r);
  if (gps.course.isValid()) drawArrowAngle(cx, cy, r - 8, gps.course.deg(), ST77XX_RED);
}

void updateSatData() {
  formatUsedSats(buf1, sizeof(buf1));
  formatHdop(buf2, sizeof(buf2));

  tft.fillRect(10, 44, 50, 16, ST77XX_BLACK);
  tft.fillRect(84, 44, 60, 16, ST77XX_BLACK);
  tft.fillRect(158, 44, 148, 16, ST77XX_BLACK);
  tft.fillRect(8, 90, 304, 128, ST77XX_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(10, 44); tft.print(buf1);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(84, 44); tft.print(buf2);

  tft.setTextColor(fixColor(), ST77XX_BLACK);
  tft.setCursor(158, 44); tft.print(fixText());

  copyVisibleSatsToSorted();
  sortSatsSortedBySnr();

  int rowY = 90;
  int shown = 0;
  tft.setTextSize(1);
  for (uint8_t i = 0; i < MAX_SATS && shown < 6; i++) {
    if (!satsSorted[i].valid) continue;

    tft.drawFastHLine(8, rowY + 18, 304, ST77XX_DARKGREY);

    tft.setTextColor(systemColor(satsSorted[i].sys), ST77XX_BLACK);
    tft.setCursor(10, rowY);  tft.print(systemName(satsSorted[i].sys));

    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(44, rowY);  tft.print(satsSorted[i].prn);
    tft.setCursor(88, rowY);  tft.print(satsSorted[i].el);
    tft.setCursor(132, rowY); tft.print(satsSorted[i].az);
    tft.setCursor(186, rowY); tft.print(satsSorted[i].snr);

    rowY += 22;
    shown++;
  }

  snprintf(buf1, sizeof(buf1), "Visible by GSV: %d", visibleSatCount());
  drawFooter(buf1);
}

void updateSnrData() {
  // Очищаємо тільки внутрішню область графіка і область підписів по осі X
  tft.fillRect(9, 39, 302, 182, ST77XX_BLACK);

  const int chartX = 8;
  const int chartY = 38;
  const int chartW = 304;
  const int chartH = 162;
  const int baseY  = chartY + chartH;

  // Відновлюємо сітку
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setTextSize(1);
  for (int g = 0; g <= 5; g++) {
    int y = baseY - g * (chartH / 5);
    tft.drawFastHLine(chartX + 1, y, chartW - 2, ST77XX_DARKGREY);
    tft.setCursor(0, y - 3);
    tft.print(g * 10);
  }

  int total = visibleSatCount();
  if (total <= 0) {
    drawFooter("No visible satellites from GSV");
    return;
  }

  SatInfo* view = sats;
  if (snrMode == SNR_SORT_BY_SNR) {
    copyVisibleSatsToSorted();
    sortSatsSortedBySnr();
    view = satsSorted;
  }

  int step = chartW / total;
  if (step < 2) step = 2;

  int barW = step - 1;
  if (barW > 5) barW = 5;
  if (barW < 1) barW = 1;

  int startX = chartX + 2;
  int idx = 0;

  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!view[i].valid) continue;

    int h = view[i].snr * chartH / 50;
    if (h < 0) h = 0;
    if (h > chartH) h = chartH;

    int x = startX + idx * step;
    if (x > chartX + chartW - 2) break;

    int y = baseY - h;
    uint16_t col = systemColor(view[i].sys);

    tft.fillRect(x, y, barW, h > 0 ? h : 1, col);

    if (step >= 8) {
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft.setCursor(x - 1, baseY + 6);
      tft.print(view[i].prn);
    }

    idx++;
  }

  if (snrMode == SNR_GSV_ORDER) snprintf(buf1, sizeof(buf1), "Mode: GSV ORDER, vis=%d", total);
  else snprintf(buf1, sizeof(buf1), "Mode: SORT SNR, vis=%d", total);
  drawFooter(buf1);
}

void updateElData() {
  // Очищаємо тільки поле полярної карти
  tft.fillRect(40, 34, 240, 176, ST77XX_BLACK);

  int cx = 160;
  int cy = 122;
  int r = 82;

  // Відновлюємо полярну сітку
  tft.drawCircle(cx, cy, r, ST77XX_WHITE);
  tft.drawCircle(cx, cy, r * 2 / 3, ST77XX_DARKGREY);
  tft.drawCircle(cx, cy, r / 3, ST77XX_DARKGREY);
  tft.drawLine(cx, cy - r, cx, cy + r, ST77XX_DARKGREY);
  tft.drawLine(cx - r, cy, cx + r, cy, ST77XX_DARKGREY);

  int total = visibleSatCount();

  // БЕЗ сортування: напряму з sats[]
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) continue;

    double az = sats[i].az;
    double el = sats[i].el;
    if (el < 0) el = 0;
    if (el > 90) el = 90;

    double rr = r * (90.0 - el) / 90.0;
    double ang = deg2rad(az - 90.0);

    int x = cx + (int)(cos(ang) * rr);
    int y = cy + (int)(sin(ang) * rr);

    drawSatSymbol(x, y, sats[i].sys);

    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setTextSize(1);
    tft.setCursor(x + 4, y - 3);
    tft.print(sats[i].prn);
  }

  snprintf(buf1, sizeof(buf1), "EL no-sort, vis=%d", total);
  drawFooter(buf1);
}

void updateInfoData() {
  formatTime(buf1, sizeof(buf1));
  formatDate(buf2, sizeof(buf2));
  formatUsedSats(buf3, sizeof(buf3));

  tft.fillRect(140, 44, 160, 18, ST77XX_BLACK);
  tft.fillRect(140, 76, 160, 18, ST77XX_BLACK);
  tft.fillRect(140, 108, 160, 18, ST77XX_BLACK);
  tft.fillRect(140, 140, 160, 18, ST77XX_BLACK);
  tft.fillRect(140, 172, 160, 18, ST77XX_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(140, 44);  tft.print(buf1);
  tft.setCursor(140, 76);  tft.print(buf2);

  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(140, 108); tft.print(buf3);

  tft.setTextColor(fixColor(), ST77XX_BLACK);
  tft.setCursor(140, 140); tft.print(fixText());

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(140, 172); tft.print(visibleSatCount());

  drawFooter("USED=fix, VIS=all GSV sats");
}

void updatePageData() {
  switch (currentPage) {
    case PAGE_NAV:   updateNavData();   break;
    case PAGE_SPEED: updateSpeedData(); break;
    case PAGE_SAT:   updateSatData();   break;
    case PAGE_SNR:   updateSnrData();   break;
    case PAGE_EL:    updateElData();    break;
    case PAGE_INFO:  updateInfoData();  break;
  }
}

void drawCurrentPage() {
  if (lastDrawnPage != currentPage) {
    drawPageFrame();
    lastDrawnPage = currentPage;
  }
  updatePageData();
}

// ============================================================
// BUTTON / ENCODER
// ============================================================

void onShortPress() {
  if (currentPage == PAGE_SNR) {
    if (snrMode == SNR_GSV_ORDER) snrMode = SNR_SORT_BY_SNR;
    else snrMode = SNR_GSV_ORDER;
  }
  updatePageData();
}

void handleButton() {
  int reading = digitalRead(ENC_SW);

  if (reading != lastButtonReading) lastDebounceTime = millis();

  if ((millis() - lastDebounceTime) > 25) {
    if (reading != stableButtonState) {
      stableButtonState = reading;
      if (stableButtonState == LOW) onShortPress();
    }
  }

  lastButtonReading = reading;
}

void handleEncoder() {
  int a = digitalRead(ENC_A);
  int b = digitalRead(ENC_B);

  if (a != lastA) {
    if (a == LOW) {
      if (b == HIGH) currentPage++;
      else currentPage--;

      if (currentPage < 0) currentPage = PAGE_COUNT - 1;
      if (currentPage >= PAGE_COUNT) currentPage = 0;

      lastDrawnPage = -1;
      drawCurrentPage();
    }
    delay(1);
  }

  lastA = a;
}

// ============================================================
// DEBUG
// ============================================================

void printDebug() {
  formatUsedSats(buf1, sizeof(buf1));
  formatLat(buf2, sizeof(buf2));
  formatLon(buf3, sizeof(buf3));
  formatSpeed(buf4, sizeof(buf4));

  Serial.print("FIX=");
  Serial.print(fixText());
  Serial.print(" USED=");
  Serial.print(buf1);
  Serial.print(" VIS=");
  Serial.print(visibleSatCount());
  Serial.print(" LAT=");
  Serial.print(buf2);
  Serial.print(" LON=");
  Serial.print(buf3);
  Serial.print(" SPD=");
  Serial.println(buf4);
}

// ============================================================
// SETUP / LOOP
// ============================================================

void setup() {
  pinMode(53, OUTPUT);
  digitalWrite(53, HIGH);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  Serial.begin(115200);
  Serial1.begin(9600);

  tft.init(240, 320);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);
  delay(150);

  clearSatTable();

  lastDrawnPage = -1;
  drawCurrentPage();

  Serial.println("GNSS Mega lower-flicker optimized start");
}

void loop() {
  readGPS();
  handleEncoder();
  handleButton();

  if (millis() - lastUiUpdate >= 1500) {
    lastUiUpdate = millis();
    updatePageData();
  }

  if (millis() - lastDebugPrint >= 1500) {
    lastDebugPrint = millis();
    printDebug();
  }
}