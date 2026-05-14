#include <MCUFRIEND_kbv.h>
#include <Adafruit_GFX.h>
#include <TinyGPSPlus.h>

MCUFRIEND_kbv tft;
TinyGPSPlus gps;

unsigned long lastUpdate = 0;

#define COL_BG   0x0000
#define COL_FG   0xFFFF
#define COL_OK   0x07E0
#define COL_WARN 0xFFE0
#define COL_BAD  0xF800
#define COL_HDR  0x001F
#define COL_BOX  0x07FF

char buf[16];

// ---------- SNR ----------
#define MAX_SATS 12

struct SatItem {
  uint8_t prn;
  uint8_t snr;
};

SatItem sats[MAX_SATS];
uint8_t satCount = 0;

TinyGPSCustom gsvSentenceNum(gps, "GPGSV", 2);

TinyGPSCustom gsv1_prn(gps, "GPGSV", 4);
TinyGPSCustom gsv1_snr(gps, "GPGSV", 7);

TinyGPSCustom gsv2_prn(gps, "GPGSV", 8);
TinyGPSCustom gsv2_snr(gps, "GPGSV", 11);

TinyGPSCustom gsv3_prn(gps, "GPGSV", 12);
TinyGPSCustom gsv3_snr(gps, "GPGSV", 15);

TinyGPSCustom gsv4_prn(gps, "GPGSV", 16);
TinyGPSCustom gsv4_snr(gps, "GPGSV", 19);

TinyGPSCustom gsaFixType(gps, "GPGSA", 2);

// ---------- helpers ----------
void fmtFloat(char* b, double v, bool valid, uint8_t prec) {
  if (!valid) { strcpy(b, "--"); return; }
  dtostrf(v, 0, prec, b);
}

void fmtInt(char* b, unsigned long v, bool valid) {
  if (!valid) { strcpy(b, "--"); return; }
  ultoa(v, b, 10);
}

void fmtTime(char* b) {
  if (!gps.time.isValid()) { strcpy(b, "--:--:--"); return; }
  sprintf(b, "%02d:%02d:%02d",
          gps.time.hour(),
          gps.time.minute(),
          gps.time.second());
}

int customToInt(TinyGPSCustom &f) {
  if (!f.isValid()) return -1;
  const char* s = f.value();
  if (s[0] == '\0') return -1;
  return atoi(s);
}

// ---------- FIX ----------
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

// ---------- SNR ----------
void clearSatList() {
  satCount = 0;
}

void addSat(int prn, int snr) {
  if (prn <= 0 || satCount >= MAX_SATS) return;
  sats[satCount].prn = prn;
  sats[satCount].snr = (snr < 0) ? 0 : snr;
  satCount++;
}

void updateGSV() {
  if (gsvSentenceNum.isUpdated()) {
    if (customToInt(gsvSentenceNum) == 1) clearSatList();

    addSat(customToInt(gsv1_prn), customToInt(gsv1_snr));
    addSat(customToInt(gsv2_prn), customToInt(gsv2_snr));
    addSat(customToInt(gsv3_prn), customToInt(gsv3_snr));
    addSat(customToInt(gsv4_prn), customToInt(gsv4_snr));
  }
}

// ---------- UI ----------
void header() {
  tft.fillRect(0, 0, 320, 20, COL_HDR);
  tft.setTextColor(COL_FG, COL_HDR);
  tft.setTextSize(2);
  tft.setCursor(5, 3);
  tft.print(F("GNSS"));
}

void box(int x, int y, int w, int h, const __FlashStringHelper* label) {
  tft.drawRect(x, y, w, h, COL_BOX);
  tft.setTextSize(1);
  tft.setTextColor(COL_WARN, COL_BG);
  tft.setCursor(x + 2, y + 2);
  tft.print(label);
}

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

// ---------- layout ----------
void drawUI() {
  tft.fillScreen(COL_BG);
  header();

  // компактні блоки
  box(5,  22, 150, 40, F("LAT"));
  box(165,22, 150, 40, F("LON"));

  box(5,  64, 100, 32, F("ALT"));
  box(110,64, 100, 32, F("SAT"));
  box(215,64, 100, 32, F("HDOP"));

  box(5,  98, 150, 32, F("TIME"));
  box(165,98, 150, 32, F("FIX"));

  box(5, 132, 310, 50, F("SNR"));
}

// ---------- update ----------
void updateMain() {
  fmtFloat(buf, gps.location.lat(), gps.location.isValid(), 5);
  clearVal(10, 36, 140, 18);
  print2(10, 36, buf, COL_FG);

  fmtFloat(buf, gps.location.lng(), gps.location.isValid(), 5);
  clearVal(170, 36, 140, 18);
  print2(170, 36, buf, COL_FG);

  fmtFloat(buf, gps.altitude.meters(), gps.altitude.isValid(), 1);
  clearVal(10, 78, 90, 16);
  print2(10, 78, buf, COL_FG);

  fmtInt(buf, gps.satellites.value(), gps.satellites.isValid());
  clearVal(120, 78, 80, 16);
  print2(120, 78, buf, COL_FG);

  if (gps.hdop.isValid()) dtostrf(gps.hdop.hdop(), 0, 1, buf);
  else strcpy(buf, "--");
  clearVal(225, 78, 80, 16);
  print2(225, 78, buf, COL_WARN);

  fmtTime(buf);
  clearVal(10, 110, 140, 16);
  print2(10, 110, buf, COL_OK);

  clearVal(170, 110, 140, 16);
  print2(170, 110, fixText(), fixColor());
}

// ---------- SNR 2 rows ----------
void updateSnr() {
  clearVal(10, 146, 300, 32);

  int x = 10;
  int y1 = 146;
  int y2 = 160;

  for (uint8_t i = 0; i < satCount && i < MAX_SATS; i++) {
    char s[10];
    sprintf(s, "%u:%u", sats[i].prn, sats[i].snr);

    uint16_t c = COL_FG;
    if (sats[i].snr >= 35) c = COL_OK;
    else if (sats[i].snr >= 20) c = COL_WARN;
    else c = COL_BAD;

    if (i < 6)
      print1(x + i * 48, y1, s, c);
    else
      print1(x + (i - 6) * 48, y2, s, c);
  }
}

// ---------- setup ----------
void setup() {
  Serial.begin(9600);

  uint16_t id = tft.readID();
  tft.begin(id);
  tft.setRotation(1);

  drawUI();
}

// ---------- loop ----------
void loop() {
  while (Serial.available()) {
    gps.encode(Serial.read());
  }

  updateGSV();

  if (millis() - lastUpdate > 1000) {
    lastUpdate = millis();
    updateMain();
    updateSnr();
  }
}