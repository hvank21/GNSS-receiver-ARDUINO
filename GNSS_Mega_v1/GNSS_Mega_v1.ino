/*
  Mega 2560 + GY-NEO6MV2 + ST7789 + EC11
  Повний GNSS dashboard

  ST7789:
    GND -> GND
    VCC -> 5V
    SCL -> D52
    SDA -> D51
    RES -> D8
    DC  -> D9
    CS  -> D10
    BL  -> 5V

  EC11:
    A   -> D6
    B   -> D7
    K0  -> D5
    PUSH -> не підключати

  GY-NEO6MV2:
    VCC -> 5V
    GND -> GND
    TX  -> D19 (RX1)
    RX  -> D18 (TX1)
*/

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <TinyGPSPlus.h>

#define ST77XX_DARKGREY 0x7BEF

// ---------------- TFT ----------------
#define TFT_CS   10
#define TFT_DC   9
#define TFT_RST  8

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// ---------------- Encoder ----------------
#define ENC_A    6
#define ENC_B    7
#define ENC_SW   5

// ---------------- GPS ----------------
TinyGPSPlus gps;

// ---------------- Pages ----------------
enum Page {
  PAGE_NAV = 0,
  PAGE_SPEED,
  PAGE_SAT,
  PAGE_TIME,
  PAGE_COUNT
};

int currentPage = 0;

// encoder/button state
int lastA = HIGH;
int lastButton = HIGH;
unsigned long lastButtonChange = 0;
unsigned long lastScreenUpdate = 0;

// UI state
bool footerAltMode = false;

// ---------------- Helpers ----------------
String fmtDouble(double v, uint8_t digits) {
  return String(v, digits);
}

String fixText() {
  if (!gps.location.isValid()) return "NO FIX";
  if (gps.satellites.isValid() && gps.satellites.value() >= 4) return "GPS FIX";
  return "SEARCH";
}

uint16_t fixColor() {
  if (!gps.location.isValid()) return ST77XX_RED;
  if (gps.satellites.isValid() && gps.satellites.value() >= 4) return ST77XX_GREEN;
  return ST77XX_YELLOW;
}

void drawHeader(const char* title) {
  tft.fillRect(0, 0, 320, 30, ST77XX_BLUE);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setTextSize(2);
  tft.setCursor(10, 7);
  tft.print(title);
}

void drawFooter(const char* text) {
  uint16_t bg = footerAltMode ? ST77XX_BLUE : ST77XX_DARKGREY;
  tft.fillRect(0, 220, 320, 20, bg);
  tft.setTextColor(ST77XX_WHITE, bg);
  tft.setTextSize(1);
  tft.setCursor(8, 226);
  tft.print(text);
}

void clearBody() {
  tft.fillRect(0, 30, 320, 190, ST77XX_BLACK);
}

void drawValueLine(int y, const char* label, const String& value, uint16_t valueColor) {
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(10, y);
  tft.print(label);

  tft.setTextColor(valueColor, ST77XX_BLACK);
  tft.setCursor(10, y + 24);
  tft.print(value);
}

String satellitesText() {
  if (gps.satellites.isValid()) return String(gps.satellites.value());
  return "---";
}

String hdopText() {
  if (gps.hdop.isValid()) return String(gps.hdop.hdop(), 1);
  return "---";
}

String latText() {
  if (gps.location.isValid()) return String(gps.location.lat(), 6);
  return "---";
}

String lonText() {
  if (gps.location.isValid()) return String(gps.location.lng(), 6);
  return "---";
}

String altText() {
  if (gps.altitude.isValid()) return String(gps.altitude.meters(), 1) + " m";
  return "---";
}

String speedText() {
  if (gps.speed.isValid()) return String(gps.speed.kmph(), 1) + " km/h";
  return "---";
}

String courseText() {
  if (gps.course.isValid()) return String(gps.course.deg(), 1) + " deg";
  return "---";
}

String dateText() {
  if (!gps.date.isValid()) return "--.--.----";
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d.%02d.%04d",
           gps.date.day(),
           gps.date.month(),
           gps.date.year());
  return String(buf);
}

String timeText() {
  if (!gps.time.isValid()) return "--:--:--";
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
           gps.time.hour(),
           gps.time.minute(),
           gps.time.second());
  return String(buf);
}

// ---------------- Draw pages ----------------
void drawNavPage() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("NAV");

  drawValueLine(45,  "LAT:", latText(), ST77XX_GREEN);
  drawValueLine(105, "LON:", lonText(), ST77XX_GREEN);
  drawValueLine(165, "ALT:", altText(), ST77XX_WHITE);

  drawFooter("EC11: page   BTN: refresh");
}

void drawSpeedPage() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("SPEED");

  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setCursor(10, 45);
  tft.print("SPEED:");

  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setTextSize(4);
  tft.setCursor(10, 80);
  tft.print(speedText());

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(10, 155);
  tft.print("COURSE:");

  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(10, 182);
  tft.print(courseText());

  drawFooter("EC11: page   BTN: refresh");
}

void drawSatPage() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("SAT");

  uint16_t satColor = ST77XX_RED;
  if (gps.satellites.isValid()) {
    if (gps.satellites.value() >= 8) satColor = ST77XX_GREEN;
    else if (gps.satellites.value() >= 4) satColor = ST77XX_YELLOW;
  }

  drawValueLine(45,  "SATS:", satellitesText(), satColor);
  drawValueLine(105, "HDOP:", hdopText(), ST77XX_WHITE);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(10, 165);
  tft.print("STATUS:");

  tft.setTextColor(fixColor(), ST77XX_BLACK);
  tft.setCursor(10, 190);
  tft.print(fixText());

  drawFooter("EC11: page   BTN: refresh");
}

void drawTimePage() {
  tft.fillScreen(ST77XX_BLACK);
  drawHeader("TIME");

  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setCursor(10, 45);
  tft.print("UTC TIME:");

  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setTextSize(4);
  tft.setCursor(10, 80);
  tft.print(timeText());

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(10, 155);
  tft.print("DATE:");

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(10, 185);
  tft.print(dateText());

  drawFooter("EC11: page   BTN: refresh");
}

void drawCurrentPage() {
  switch (currentPage) {
    case PAGE_NAV:
      drawNavPage();
      break;
    case PAGE_SPEED:
      drawSpeedPage();
      break;
    case PAGE_SAT:
      drawSatPage();
      break;
    case PAGE_TIME:
      drawTimePage();
      break;
  }
}

// ---------------- Input ----------------
void handleEncoder() {
  int a = digitalRead(ENC_A);
  int b = digitalRead(ENC_B);

  if (a != lastA) {
    if (a == LOW) {
      if (b == HIGH) {
        currentPage++;
      } else {
        currentPage--;
      }

      if (currentPage < 0) currentPage = PAGE_COUNT - 1;
      if (currentPage >= PAGE_COUNT) currentPage = 0;

      drawCurrentPage();
    }
    delay(1);
  }

  lastA = a;
}

void handleButton() {
  int btn = digitalRead(ENC_SW);

  if (btn != lastButton) {
    lastButtonChange = millis();
  }

  if ((millis() - lastButtonChange) > 30) {
    static int stableBtn = HIGH;

    if (btn != stableBtn) {
      stableBtn = btn;

      if (stableBtn == LOW) {
        footerAltMode = !footerAltMode;
        drawCurrentPage();
      }
    }
  }

  lastButton = btn;
}

// ---------------- GPS ----------------
void readGPS() {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }
}

void printGPSDebug() {
  Serial.print("SATS=");
  Serial.print(satellitesText());
  Serial.print(" LAT=");
  Serial.print(latText());
  Serial.print(" LON=");
  Serial.print(lonText());
  Serial.print(" SPD=");
  Serial.print(speedText());
  Serial.print(" HDOP=");
  Serial.print(hdopText());
  Serial.print(" FIX=");
  Serial.println(fixText());
}

// ---------------- Setup/Loop ----------------
void setup() {
  pinMode(53, OUTPUT);   // важливо для SPI на Mega
  digitalWrite(53, HIGH);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  Serial.begin(115200);
  Serial1.begin(9600);   // GY-NEO6MV2

  tft.init(240, 320);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);

  drawCurrentPage();

  Serial.println("GNSS Mega dashboard start");
}

void loop() {
  readGPS();
  handleEncoder();
  handleButton();

  if (millis() - lastScreenUpdate >= 1000) {
    lastScreenUpdate = millis();
    drawCurrentPage();
    printGPSDebug();
  }
}