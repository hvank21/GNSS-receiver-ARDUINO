#include <MCUFRIEND_kbv.h>
#include <Adafruit_GFX.h>
#include <TouchScreen.h>
#include <TinyGPSPlus.h>
#include <math.h>

MCUFRIEND_kbv tft;
TinyGPSPlus gps;

// ---------------- TFT / TOUCH ----------------
#define YP A3
#define XM A2
#define YM 9
#define XP 8

TouchScreen ts(XP, YP, XM, YM, 300);

// Калібрування touch з ваших вимірів
#define TS_LEFT  125
#define TS_RT    788
#define TS_TOP   202
#define TS_BOT   866

#define MINPRESSURE 200
#define MAXPRESSURE 1000

// ---------------- COLORS ----------------
#define COL_BG      0x0000
#define COL_FG      0xFFFF
#define COL_OK      0x07E0
#define COL_WARN    0xFFE0
#define COL_BAD     0xF800
#define COL_HDR     0x001F
#define COL_BOX     0x07FF
#define COL_TAB_ON  0x07E0
#define COL_TAB_OFF 0x4208

// ---------------- PAGES ----------------
enum PageType {
  PAGE_NAV = 0,
  PAGE_SKY = 1
};

PageType currentPage = PAGE_NAV;
unsigned long lastUpdate = 0;
unsigned long lastTouchCheck = 0;

// ---------------- GPS / SATS ----------------
char buf[12];

#define MAX_SATS 8

struct SatItem {
  uint8_t prn;
  uint8_t elev;
  uint8_t az;   // 0..255
  uint8_t snr;
};

SatItem sats[MAX_SATS];
uint8_t satCount = 0;

// GPGSV
TinyGPSCustom gsvSentenceNum(gps, "GPGSV", 2);

TinyGPSCustom gsv1_prn(gps, "GPGSV", 4);
TinyGPSCustom gsv1_el (gps, "GPGSV", 5);
TinyGPSCustom gsv1_az (gps, "GPGSV", 6);
TinyGPSCustom gsv1_snr(gps, "GPGSV", 7);

TinyGPSCustom gsv2_prn(gps, "GPGSV", 8);
TinyGPSCustom gsv2_el (gps, "GPGSV", 9);
TinyGPSCustom gsv2_az (gps, "GPGSV", 10);
TinyGPSCustom gsv2_snr(gps, "GPGSV", 11);

TinyGPSCustom gsv3_prn(gps, "GPGSV", 12);
TinyGPSCustom gsv3_el (gps, "GPGSV", 13);
TinyGPSCustom gsv3_az (gps, "GPGSV", 14);
TinyGPSCustom gsv3_snr(gps, "GPGSV", 15);

TinyGPSCustom gsv4_prn(gps, "GPGSV", 16);
TinyGPSCustom gsv4_el (gps, "GPGSV", 17);
TinyGPSCustom gsv4_az (gps, "GPGSV", 18);
TinyGPSCustom gsv4_snr(gps, "GPGSV", 19);

// GPGSA
TinyGPSCustom gsaFixType(gps, "GPGSA", 2);

// ---------------- HELPERS ----------------
void fmtFloat(char* b, double v, bool valid, uint8_t prec) {
  if (!valid) {
    strcpy(b, "--");
    return;
  }
  dtostrf(v, 0, prec, b);
}

void fmtInt(char* b, unsigned long v, bool valid) {
  if (!valid) {
    strcpy(b, "--");
    return;
  }
  ultoa(v, b, 10);
}

void fmtTime(char* b) {
  if (!gps.time.isValid()) {
    strcpy(b, "--:--:--");
    return;
  }
  sprintf(b, "%02d:%02d:%02d", gps.time.hour(), gps.time.minute(), gps.time.second());
}

int customToInt(TinyGPSCustom &f) {
  if (!f.isValid()) return -1;
  const char* s = f.value();
  if (s[0] == '\0') return -1;
  return atoi(s);
}

uint8_t clampByte(int v) {
  if (v < 0) return 0;
  if (v > 255) return 255;
  return (uint8_t)v;
}

// ---------------- FIX ----------------
int getFixType() {
  int ft = customToInt(gsaFixType);
  if (ft < 1 || ft > 3) {
    if (!gps.location.isValid()) return 1;
    return 3;
  }
  return ft;
}

const char* fixText() {
  int ft = getFixType();
  if (ft == 3) return "3D FIX";
  if (ft == 2) return "2D FIX";
  return "NO FIX";
}

uint16_t fixColor() {
  int ft = getFixType();
  if (ft == 3) return COL_OK;
  if (ft == 2) return COL_WARN;
  return COL_BAD;
}

uint16_t snrColor(uint8_t snr) {
  if (snr >= 35) return COL_OK;
  if (snr >= 20) return COL_WARN;
  return COL_BAD;
}

// ---------------- SAT STORAGE ----------------
void clearSatList() {
  satCount = 0;
}

void addOrUpdateSat(int prn, int elev, int azDeg, int snr) {
  if (prn <= 0) return;

  for (uint8_t i = 0; i < satCount; i++) {
    if (sats[i].prn == prn) {
      sats[i].elev = clampByte(elev);
      sats[i].az   = clampByte(map(azDeg < 0 ? 0 : azDeg, 0, 359, 0, 255));
      sats[i].snr  = clampByte(snr);
      return;
    }
  }

  if (satCount >= MAX_SATS) return;

  sats[satCount].prn  = (uint8_t)prn;
  sats[satCount].elev = clampByte(elev);
  sats[satCount].az   = clampByte(map(azDeg < 0 ? 0 : azDeg, 0, 359, 0, 255));
  sats[satCount].snr  = clampByte(snr);
  satCount++;
}

void updateGSV() {
  if (gsvSentenceNum.isUpdated()) {
    int sn = customToInt(gsvSentenceNum);
    if (sn == 1) clearSatList();

    addOrUpdateSat(customToInt(gsv1_prn), customToInt(gsv1_el), customToInt(gsv1_az), customToInt(gsv1_snr));
    addOrUpdateSat(customToInt(gsv2_prn), customToInt(gsv2_el), customToInt(gsv2_az), customToInt(gsv2_snr));
    addOrUpdateSat(customToInt(gsv3_prn), customToInt(gsv3_el), customToInt(gsv3_az), customToInt(gsv3_snr));
    addOrUpdateSat(customToInt(gsv4_prn), customToInt(gsv4_el), customToInt(gsv4_az), customToInt(gsv4_snr));
  }
}

// ---------------- TOUCH ----------------
bool readTouch(int &sx, int &sy) {
  TSPoint p = ts.getPoint();

  pinMode(XM, OUTPUT);
  pinMode(YP, OUTPUT);

  if (p.z < MINPRESSURE || p.z > MAXPRESSURE) return false;

  sx = map(p.y, TS_LEFT, TS_RT, 0, 320);
  sy = map(p.x, TS_TOP, TS_BOT, 0, 240);

  if (sx < 0) sx = 0;
  if (sx > 319) sx = 319;
  if (sy < 0) sy = 0;
  if (sy > 239) sy = 239;

  return true;
}

// ---------------- UI HELPERS ----------------
void clearVal(int x, int y, int w, int h) {
  tft.fillRect(x, y, w, h, COL_BG);
}

void print2(int x, int y, const char* s, uint16_t c) {
  tft.setTextColor(c, COL_BG);
  tft.setTextSize(2);
  tft.setCursor(x, y);
  tft.print(s);
}

void print1(int x, int y, const char* s, uint16_t c) {
  tft.setTextColor(c, COL_BG);
  tft.setTextSize(1);
  tft.setCursor(x, y);
  tft.print(s);
}

void box(int x, int y, int w, int h, const __FlashStringHelper* label) {
  tft.drawRect(x, y, w, h, COL_BOX);
  tft.setTextSize(1);
  tft.setTextColor(COL_WARN, COL_BG);
  tft.setCursor(x + 2, y + 2);
  tft.print(label);
}

void drawTabs() {
  tft.fillRect(0, 0, 320, 30, COL_HDR);

  uint16_t navCol = (currentPage == PAGE_NAV) ? COL_TAB_ON : COL_TAB_OFF;
  uint16_t skyCol = (currentPage == PAGE_SKY) ? COL_TAB_ON : COL_TAB_OFF;

  tft.fillRect(2, 2, 156, 26, navCol);
  tft.fillRect(162, 2, 156, 26, skyCol);

  tft.setTextColor(COL_FG, navCol);
  tft.setTextSize(2);
  tft.setCursor(55, 8);
  tft.print(F("NAV"));

  tft.setTextColor(COL_FG, skyCol);
  tft.setCursor(215, 8);
  tft.print(F("SKY"));
}

void drawNavStatic() {
  tft.fillScreen(COL_BG);
  drawTabs();

  box(5,   42, 150, 40, F("LAT"));
  box(165, 42, 150, 40, F("LON"));

  box(5,   84, 100, 32, F("ALT"));
  box(110, 84, 100, 32, F("SAT"));
  box(215, 84, 100, 32, F("HDOP"));

  box(5,   118, 150, 32, F("TIME"));
  box(165, 118, 150, 32, F("FIX"));

  box(5,   152, 310, 50, F("SNR"));
}

void updateNavPage() {
  fmtFloat(buf, gps.location.lat(), gps.location.isValid(), 5);
  clearVal(10, 56, 140, 18);
  print2(10, 56, buf, COL_FG);

  fmtFloat(buf, gps.location.lng(), gps.location.isValid(), 5);
  clearVal(170, 56, 140, 18);
  print2(170, 56, buf, COL_FG);

  fmtFloat(buf, gps.altitude.meters(), gps.altitude.isValid(), 1);
  clearVal(10, 98, 90, 16);
  print2(10, 98, buf, COL_FG);

  fmtInt(buf, gps.satellites.value(), gps.satellites.isValid());
  clearVal(120, 98, 80, 16);
  print2(120, 98, buf, COL_FG);

  if (gps.hdop.isValid()) dtostrf(gps.hdop.hdop(), 0, 1, buf);
  else strcpy(buf, "--");
  clearVal(225, 98, 80, 16);
  print2(225, 98, buf, COL_WARN);

  fmtTime(buf);
  clearVal(10, 130, 140, 16);
  print2(10, 130, buf, COL_OK);

  clearVal(170, 130, 140, 16);
  print2(170, 130, fixText(), fixColor());

  clearVal(10, 166, 300, 32);

  for (uint8_t i = 0; i < satCount && i < MAX_SATS; i++) {
    char s[10];
    sprintf(s, "%u:%u", sats[i].prn, sats[i].snr);
    uint16_t c = snrColor(sats[i].snr);

    if (i < 6) print1(10 + i * 48, 166, s, c);
    else       print1(10 + (i - 6) * 48, 180, s, c);
  }

  if (satCount == 0) {
    print1(10, 166, "--", COL_BAD);
  }
}

// ---------------- SKY PAGE ----------------
void drawSkyStatic() {
  tft.fillScreen(COL_BG);
  drawTabs();

  int cx = 160;
  int cy = 110;
  int R  = 87;

  tft.drawCircle(cx, cy, R, COL_FG);
  tft.drawCircle(cx, cy, R * 2 / 3, COL_TAB_OFF);
  tft.drawCircle(cx, cy, R / 3, COL_TAB_OFF);

  tft.drawLine(cx, cy - R, cx, cy + R, COL_TAB_OFF);
  tft.drawLine(cx - R, cy, cx + R, cy, COL_TAB_OFF);

  print1(cx - 3, cy - R - 10, "N", COL_FG);
  print1(cx + R + 4, cy - 3, "E", COL_FG);
  print1(cx - 3, cy + R + 4, "S", COL_FG);
  print1(cx - R - 10, cy - 3, "W", COL_FG);

  box(5, 206, 310, 28, F("SAT / FIX"));
}

void updateSkyPage() {
  int cx = 160;
  int cy = 110;
  int R  = 87;

  tft.fillCircle(cx, cy, R - 1, COL_BG);
  tft.drawCircle(cx, cy, R, COL_FG);
  tft.drawCircle(cx, cy, R * 2 / 3, COL_TAB_OFF);
  tft.drawCircle(cx, cy, R / 3, COL_TAB_OFF);
  tft.drawLine(cx, cy - R, cx, cy + R, COL_TAB_OFF);
  tft.drawLine(cx - R, cy, cx + R, cy, COL_TAB_OFF);

  print1(cx - 3, cy - R - 10, "N", COL_FG);
  print1(cx + R + 4, cy - 3, "E", COL_FG);
  print1(cx - 3, cy + R + 4, "S", COL_FG);
  print1(cx - R - 10, cy - 3, "W", COL_FG);

  for (uint8_t i = 0; i < satCount; i++) {
    uint8_t el = sats[i].elev;
    uint16_t az = map(sats[i].az, 0, 255, 0, 359);
    uint8_t snr = sats[i].snr;

    if (el > 90) el = 90;

    float rho = ((90.0 - el) / 90.0) * R;
    float ang = (az - 90) * 0.0174532925;

    int x = cx + (int)(rho * cos(ang));
    int y = cy + (int)(rho * sin(ang));

    tft.fillCircle(x, y, 3, snrColor(snr));
  }

  clearVal(10, 218, 300, 12);
  char s2[24];
  sprintf(s2, "SAT:%u  %s", gps.satellites.isValid() ? (unsigned)gps.satellites.value() : 0, fixText());
  print1(10, 218, s2, fixColor());
}

// ---------------- PAGE SWITCH ----------------
void switchPage(PageType p) {
  if (currentPage == p) return;

  currentPage = p;

  if (currentPage == PAGE_NAV) {
    drawNavStatic();
    updateNavPage();
  } else {
    drawSkyStatic();
    updateSkyPage();
  }
}

void checkTouchTabs() {
  static unsigned long lastTouchAction = 0;

  int tx, ty;
  if (!readTouch(tx, ty)) return;

  if (millis() - lastTouchAction < 350) return;
  if (ty > 32) return;

  if (tx < 150) {
    switchPage(PAGE_NAV);
    lastTouchAction = millis();
  } else if (tx > 170) {
    switchPage(PAGE_SKY);
    lastTouchAction = millis();
  }
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(9600);

  uint16_t id = tft.readID();
  tft.begin(id);
  tft.setRotation(1);

  clearSatList();
  drawNavStatic();
  updateNavPage();
}

void loop() {
  while (Serial.available()) {
    gps.encode(Serial.read());
  }

  updateGSV();

  if (millis() - lastTouchCheck > 220) {
    lastTouchCheck = millis();
    checkTouchTabs();
  }

  if (millis() - lastUpdate > 1000) {
    lastUpdate = millis();

    if (currentPage == PAGE_NAV) {
      updateNavPage();
    } else {
      updateSkyPage();
    }
  }
}