#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "DHT.h"
#include <math.h>

// ---------------- Hardware Pinout ----------------
#define DHTPIN 4
#define DHTTYPE DHT11
#define AQ_PIN 34          // ADC1 input (keep <= 3.3V)
#define SDA_PIN 21
#define SCL_PIN 22

// ---------------- OLED Config ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDR 0x3C

// ---------------- Timing & DSP Config ----------------
const unsigned long SAMPLE_INTERVAL_MS = 2000;
const unsigned long PAGE_INTERVAL_MS   = 6000;
const int WINDOW_SIZE                  = 5;
const int AQ_OVERSAMPLE_COUNT          = 16;
const float TEMP_EMA_ALPHA             = 0.30f;
const float AQ_EMA_ALPHA               = 0.25f;

// Air-quality calibration (can be updated live via Serial "CAL_AQ")
float aqBaselineRaw = 0.0f;
float aqSpanRaw     = 4095.0f;

// ---------------- Objects & State ----------------
DHT dht(DHTPIN, DHTTYPE);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

float tempBuffer[WINDOW_SIZE] = {0};
int bufIndex = 0;
bool bufFilled = false;

bool hasTempStats = false;
float minTempC = 999.0f;
float maxTempC = -999.0f;
float emaTempC = 0.0f;

bool hasAqEma = false;
float emaAqRaw = 0.0f;

unsigned long lastSample = 0;
unsigned long lastPageSwitch = 0;
uint8_t oledPage = 0; // 0 = Summary + Bar, 1 = Min/Max/EMA + Health

unsigned long totalReads = 0;
unsigned long failedReads = 0;
unsigned long consecutiveFails = 0;
unsigned long oledFrames = 0;
bool oledReady = false;

String serialCmdBuffer = "";

// ---------------- Helper Functions ----------------
float cToF(float c) {
  return (c * 9.0f / 5.0f) + 32.0f;
}

float computeHeatIndexC(float tC, float h) {
  if (tC < 26.7f || h < 40.0f) return tC;
  float tF = cToF(tC);
  float hiF = -42.379f + 2.04901523f * tF + 10.14333127f * h
              - 0.22475541f * tF * h - 0.00683783f * tF * tF
              - 0.05481717f * h * h + 0.00122874f * tF * tF * h
              + 0.00085282f * tF * h * h - 0.00000199f * tF * tF * h * h;
  return (hiF - 32.0f) * 5.0f / 9.0f;
}

int readOversampledAqRaw() {
  long sum = 0;
  for (int i = 0; i < AQ_OVERSAMPLE_COUNT; i++) {
    sum += analogRead(AQ_PIN);
  }
  return (int)(sum / AQ_OVERSAMPLE_COUNT);
}

float aqRawToGoodPct(float aqRaw, float &badPctOut) {
  float span = (aqSpanRaw < 50.0f) ? 50.0f : aqSpanRaw;
  float badPct = ((aqRaw - aqBaselineRaw) / span) * 100.0f;
  if (badPct < 0.0f) badPct = 0.0f;
  if (badPct > 100.0f) badPct = 100.0f;
  badPctOut = badPct;
  return 100.0f - badPct;
}

const char* classifyAirGoodness(float goodPct, const char*& shortLabel) {
  if (goodPct >= 75.0f) {
    shortLabel = "good";
    return "GOOD";
  }
  if (goodPct >= 45.0f) {
    shortLabel = "mod";
    return "MODERATE";
  }
  if (goodPct >= 20.0f) {
    shortLabel = "poor";
    return "POOR";
  }
  shortLabel = "bad";
  return "BAD";
}

void resetStats() {
  bufIndex = 0;
  bufFilled = false;
  hasTempStats = false;
  minTempC = 999.0f;
  maxTempC = -999.0f;
  totalReads = 0;
  failedReads = 0;
  consecutiveFails = 0;
  Serial.println("# Stats reset");
}

void calibrateAqBaseline() {
  long acc = 0;
  const int bursts = 20;
  for (int i = 0; i < bursts; i++) {
    acc += readOversampledAqRaw();
    delay(25);
  }
  aqBaselineRaw = (float)acc / bursts;
  emaAqRaw = aqBaselineRaw;
  hasAqEma = true;
  Serial.printf("# AQ baseline calibrated to %.1f\n", aqBaselineRaw);
}

void initOled() {
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("# OLED not found at 0x3C");
    oledReady = false;
    return;
  }
  oledReady = true;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("ESP32 Env Node v2");
  display.println("DHT11 + AQ + Stats");
  display.display();
}

void drawSummaryPage(float h, float tC, float avgC, float failRate, float goodPct, const char* aqShort) {
  float tF = cToF(tC);
  unsigned long upSec = millis() / 1000;

  display.setCursor(0, 0);
  display.printf("H:%.0f%% T:%.1fC [1/2]", h, tC);

  display.setCursor(0, 12);
  display.printf("F:%.1fF Avg:%.1fC", tF, avgC);

  display.setCursor(0, 24);
  display.printf("AQ:%.1f%%(%s)", goodPct, aqShort);

  // Visual bar for air goodness (0..124 px)
  int barW = (int)roundf((goodPct / 100.0f) * 124.0f);
  display.drawRect(0, 36, 128, 9, SSD1306_WHITE);
  if (barW > 0) display.fillRect(2, 38, barW - 2 > 0 ? barW - 2 : 1, 5, SSD1306_WHITE);

  display.setCursor(0, 52);
  display.printf("Err:%.1f%% Up:%lus", failRate, upSec);
}

void drawStatsPage(float feelsC, float failRate, float aqRaw) {
  display.setCursor(0, 0);
  display.printf("EMA:%.1fC HI:%.1fC [2/2]", emaTempC, feelsC);

  display.setCursor(0, 14);
  display.printf("Min:%.1fC Max:%.1fC", minTempC, maxTempC);

  display.setCursor(0, 28);
  display.printf("RawAQ:%.0f Base:%.0f", aqRaw, aqBaselineRaw);

  display.setCursor(0, 42);
  display.printf("OK:%lu Fail:%lu", totalReads - failedReads, failedReads);

  display.setCursor(0, 54);
  display.printf("Err:%.1f%% Frm:%lu", failRate, oledFrames);
}

void drawOledSummary(float h, float tC, float avgC, float feelsC, float failRate, float aqRaw, float goodPct, const char* aqShort) {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  if (oledPage == 0) {
    drawSummaryPage(h, tC, avgC, failRate, goodPct, aqShort);
  } else {
    drawStatsPage(feelsC, failRate, aqRaw);
  }
  display.display();
  oledFrames++;
}

void drawOledError(float failRate, float goodPct, const char* aqShort) {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("DHT11 Read Error");
  display.printf("Streak:%lu Err:%.1f%%\n", consecutiveFails, failRate);
  display.printf("AQ:%.1f%%(%s)\n", goodPct, aqShort);
  display.printf("Up:%lus\n", millis() / 1000);
  display.display();
  oledFrames++;
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      serialCmdBuffer.trim();
      serialCmdBuffer.toUpperCase();
      if (serialCmdBuffer == "PAGE") {
        oledPage = (oledPage + 1) % 2;
        lastPageSwitch = millis();
        Serial.printf("# Switched OLED page to %u\n", oledPage + 1);
      } else if (serialCmdBuffer == "RESET_STATS") {
        resetStats();
      } else if (serialCmdBuffer == "CAL_AQ") {
        calibrateAqBaseline();
      } else if (serialCmdBuffer == "STATUS") {
        float err = totalReads ? (100.0f * failedReads) / totalReads : 0.0f;
        Serial.printf("# up_s=%lu reads=%lu fails=%lu err=%.2f%% base=%.1f span=%.1f\n",
                      millis() / 1000, totalReads, failedReads, err, aqBaselineRaw, aqSpanRaw);
      } else if (serialCmdBuffer.length() > 0) {
        Serial.println("# Commands: PAGE | RESET_STATS | CAL_AQ | STATUS");
      }
      serialCmdBuffer = "";
    } else {
      serialCmdBuffer += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  analogReadResolution(12);
  pinMode(AQ_PIN, INPUT);
  dht.begin();
  initOled();

  Serial.println("time_ms,humidity_pct,temp_c,avg_temp_c,ema_temp_c,feels_c,fail_rate_pct,streak_fail,aq_raw,aq_ema,aq_bad_pct,aq_good_pct,aq_status");
}

void loop() {
  handleSerialCommands();

  unsigned long now = millis();
  if (now - lastPageSwitch >= PAGE_INTERVAL_MS) {
    lastPageSwitch = now;
    oledPage = (oledPage + 1) % 2;
  }

  if (now - lastSample < SAMPLE_INTERVAL_MS) return;
  lastSample = now;
  totalReads++;

  int aqRaw = readOversampledAqRaw();
  if (!hasAqEma) {
    emaAqRaw = (float)aqRaw;
    hasAqEma = true;
  } else {
    emaAqRaw = (AQ_EMA_ALPHA * aqRaw) + ((1.0f - AQ_EMA_ALPHA) * emaAqRaw);
  }

  float aqBadPct = 0.0f;
  float aqGoodPct = aqRawToGoodPct(emaAqRaw, aqBadPct);
  const char* aqShort = "good";
  const char* aqStatus = classifyAirGoodness(aqGoodPct, aqShort);

  float humidity = dht.readHumidity();
  float tempC = dht.readTemperature();

  if (isnan(humidity) || isnan(tempC)) {
    failedReads++;
    consecutiveFails++;
    float failRate = (100.0f * failedReads) / totalReads;

    Serial.printf("ERR,NAN,NAN,NAN,NAN,NAN,%.2f,%lu,%d,%.1f,%.1f,%.1f,%s\n",
                  failRate, consecutiveFails, aqRaw, emaAqRaw, aqBadPct, aqGoodPct, aqStatus);
    drawOledError(failRate, aqGoodPct, aqShort);
    return;
  }

  consecutiveFails = 0;

  tempBuffer[bufIndex] = tempC;
  bufIndex = (bufIndex + 1) % WINDOW_SIZE;
  if (bufIndex == 0) bufFilled = true;

  int count = bufFilled ? WINDOW_SIZE : bufIndex;
  float sum = 0.0f;
  for (int i = 0; i < count; i++) sum += tempBuffer[i];
  float avgTempC = sum / count;

  if (!hasTempStats) {
    emaTempC = tempC;
    minTempC = tempC;
    maxTempC = tempC;
    hasTempStats = true;
  } else {
    emaTempC = (TEMP_EMA_ALPHA * tempC) + ((1.0f - TEMP_EMA_ALPHA) * emaTempC);
    if (tempC < minTempC) minTempC = tempC;
    if (tempC > maxTempC) maxTempC = tempC;
  }

  float feelsC = computeHeatIndexC(tempC, humidity);
  float failRate = (100.0f * failedReads) / totalReads;

  Serial.printf("%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%lu,%d,%.1f,%.1f,%.1f,%s\n",
                now, humidity, tempC, avgTempC, emaTempC, feelsC, failRate,
                consecutiveFails, aqRaw, emaAqRaw, aqBadPct, aqGoodPct, aqStatus);

  drawOledSummary(humidity, tempC, avgTempC, feelsC, failRate, emaAqRaw, aqGoodPct, aqShort);
}
