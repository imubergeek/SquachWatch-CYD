// GPS bench test for the Freenove ESP32-S3 2.8". See platformio.ini.
//
// Reads the GPS on GPIO44 and, once a second, prints one line: fix or not,
// satellites used, satellites in view and their signal strengths (SNR,
// dB-Hz). Under open sky a healthy NEO-6M reads 35-45; below about 28 it
// hears satellites but cannot decode them, and never fixes.
//
// The same readings are drawn on the screen, so it can run off a power bank.
//
// Console keys (type, then Enter):  r  raw NMEA on/off
#include <Arduino.h>
#include <TFT_eSPI.h>

static const int GPS_RX = 44;          // the UART port's RXD
static const uint32_t BAUDS[] = { 9600, 38400, 115200 };
static TFT_eSPI tft;

static uint8_t  s_baudIdx = 0;
static uint32_t s_baudAt = 0, s_good = 0, s_bad = 0;
static bool     s_raw = false;
static bool     s_hammer = false;      // 's': redraw the screen flat out

static int      s_quality = 0, s_used = 0;
static uint8_t  s_snr[40], s_snrN = 0;       // the last complete GSV cycle
static uint8_t  s_snrNow[40], s_snrNowN = 0; // the cycle being read
static int      s_view = 0;
static char     s_utc[12] = "";
static uint32_t s_firstFixMs = 0;

static char    s_line[120];
static uint8_t s_len = 0;

static void openGps() {
    Serial1.end();
    Serial1.setRxBufferSize(1024);
    Serial1.begin(BAUDS[s_baudIdx], SERIAL_8N1, GPS_RX, -1);
    s_baudAt = millis();
    Serial.printf("[test] listening on GPIO%d at %lu baud\n", GPS_RX, (unsigned long)BAUDS[s_baudIdx]);
}

static int hexv(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Splits in place on commas; returns the field count.
static int split(char* s, char** f, int max) {
    int n = 0;
    f[n++] = s;
    for (char* p = s; *p && n < max; p++)
        if (*p == ',') { *p = 0; f[n++] = p + 1; }
    return n;
}

static void onLine(char* s) {
    if (s_raw) Serial.println(s);
    if (s[0] != '$') return;
    char* star = strrchr(s, '*');
    if (!star || hexv(star[1]) < 0 || hexv(star[2]) < 0) { s_bad++; return; }
    uint8_t sum = 0;
    for (char* p = s + 1; p < star; p++) sum ^= (uint8_t)*p;
    if (sum != hexv(star[1]) * 16 + hexv(star[2])) { s_bad++; return; }
    s_good++;
    *star = 0;
    char* f[24];
    const int n = split(s + 1, f, 24);
    if (strlen(f[0]) != 5) return;
    const char* type = f[0] + 2;
    if (!strcmp(type, "GGA") && n >= 8) {
        s_quality = atoi(f[6]);
        s_used = atoi(f[7]);
        strncpy(s_utc, f[1], 6); s_utc[6] = 0;
        if (s_quality > 0 && !s_firstFixMs) s_firstFixMs = millis();
    } else if (!strcmp(type, "GSV") && n >= 4) {
        const int total = atoi(f[1]), num = atoi(f[2]);
        if (num == 1) s_snrNowN = 0;
        for (int k = 4; k + 3 < n; k += 4)
            if (f[k][0] && s_snrNowN < sizeof s_snrNow) s_snrNow[s_snrNowN++] = (uint8_t)atoi(f[k + 3]);
        if (num == total) {
            memcpy(s_snr, s_snrNow, s_snrNowN);
            s_snrN = s_snrNowN;
            s_view = atoi(f[3]);
        }
    }
}

static void summary() {
    const uint32_t up = millis() / 1000;
    int heard = 0, strong = 0, best = 0, sum = 0;
    for (int i = 0; i < s_snrN; i++) {
        const int v = s_snr[i];
        if (v > 0) { heard++; sum += v; }
        if (v >= 30) strong++;
        if (v > best) best = v;
    }
    Serial.printf("%3lu:%02lu  %s  used %2d  view %2d  heard %2d  >=30dB %2d  best %2d  avg %2d  |",
                  (unsigned long)(up / 60), (unsigned long)(up % 60),
                  s_quality > 0 ? "FIX   " : "no fix", s_used, s_view, heard, strong, best,
                  heard ? sum / heard : 0);
    for (int i = 0; i < s_snrN; i++) Serial.printf(" %d", s_snr[i]);
    if (s_firstFixMs) Serial.printf("  | first fix at %lu s", (unsigned long)(s_firstFixMs / 1000));
    Serial.printf("  | %lu ok %lu bad\n", (unsigned long)s_good, (unsigned long)s_bad);
}

// One line of text, padded to the screen's width so it overwrites the last.
static void row(int y, int font, uint16_t col, const char* fmt, ...) {
    char buf[48];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    tft.setTextColor(col, TFT_BLACK);
    tft.setTextPadding(tft.width());
    tft.drawString(buf, 6, y, font);
}

static void drawScreen() {
    const uint32_t up = millis() / 1000;
    int heard = 0, strong = 0, best = 0, sum = 0;
    for (int i = 0; i < s_snrN; i++) {
        const int v = s_snr[i];
        if (v > 0) { heard++; sum += v; }
        if (v >= 30) strong++;
        if (v > best) best = v;
    }
    row(4, 2, TFT_LIGHTGREY, "GPS TEST  radios off   %lu:%02lu", (unsigned long)(up / 60), (unsigned long)(up % 60));
    if (!s_good) {
        row(26, 4, TFT_ORANGE, "NO GPS DATA");
        row(56, 2, TFT_LIGHTGREY, "trying %lu baud on GPIO%d", (unsigned long)BAUDS[s_baudIdx], GPS_RX);
        return;
    }
    if (s_quality > 0) row(26, 4, TFT_GREEN, "FIX  %d SATS", s_used);
    else               row(26, 4, TFT_RED, "NO FIX");
    row(56, 2, TFT_WHITE, "used %d   in view %d   heard %d", s_used, s_view, heard);
    row(74, 2, strong >= 4 ? TFT_GREEN : TFT_YELLOW, "strong (30+) %d   best %d   avg %d", strong, best, heard ? sum / heard : 0);
    if (s_firstFixMs) row(92, 2, TFT_GREEN, "first fix after %lu s", (unsigned long)(s_firstFixMs / 1000));
    else              row(92, 2, TFT_DARKGREY, "need 30+ on 4 sats to fix");

    // One bar per satellite, 0..50 dB-Hz across the screen; the line at 30.
    const int top = 114, x0 = 6, w = tft.width() - 12, bh = 12, gap = 2;
    const int maxBars = (tft.height() - top) / (bh + gap);
    tft.fillRect(0, top, tft.width(), tft.height() - top, TFT_BLACK);
    for (int i = 0; i < s_snrN && i < maxBars; i++) {
        const int v = s_snr[i] > 50 ? 50 : s_snr[i];
        const int y = top + i * (bh + gap);
        const uint16_t col = v >= 30 ? TFT_GREEN : v >= 25 ? TFT_YELLOW : TFT_RED;
        tft.fillRect(x0, y, w * v / 50, bh, col);
        tft.setTextColor(TFT_BLACK);
        tft.setTextPadding(0);
        if (v >= 4) tft.drawNumber(v, x0 + 2, y + 2, 1);
    }
    const int x30 = x0 + w * 30 / 50;
    tft.drawFastVLine(x30, top, tft.height() - top, TFT_WHITE);
}

void setup() {
    Serial.begin(115200);
    tft.init();
    tft.setRotation(0);
    tft.fillScreen(TFT_BLACK);
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, TFT_BACKLIGHT_ON);
    delay(1500);
    Serial.println("\n[test] GPS bench test: no WiFi, no Bluetooth. 'r' + Enter toggles raw NMEA.");
    openGps();
}

void loop() {
    while (Serial1.available()) {
        const char c = (char)Serial1.read();
        if (c == '\r' || c == '\n') {
            if (s_len) { s_line[s_len] = 0; onLine(s_line); }
            s_len = 0;
        } else if (s_len < sizeof s_line - 1) {
            s_line[s_len++] = c;
        } else {
            s_len = 0;
        }
    }
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == 'r' || c == 'R') { s_raw = !s_raw; Serial.printf("[test] raw %s\n", s_raw ? "on" : "off"); }
        if (c == 's' || c == 'S') { s_hammer = !s_hammer; Serial.printf("[test] screen hammer %s\n", s_hammer ? "ON" : "off"); }
    }
    // 's': the whole screen redrawn as fast as the bus goes, as SquachWatch
    // does -- to see whether the panel's SPI traffic deafens the GPS.
    if (s_hammer) {
        static uint16_t col = 0;
        tft.fillRect(0, 114, tft.width(), tft.height() - 114, col += 0x0841);
    }
    // Nothing valid yet: the next speed.
    if (!s_good && millis() - s_baudAt > 4000) {
        s_baudIdx = (s_baudIdx + 1) % 3;
        openGps();
    }
    static uint32_t lastSum = 0;
    if (millis() - lastSum >= 1000) {
        lastSum = millis();
        if (s_good && !s_raw) summary();
        if (!s_hammer) drawScreen();
    }
    if (!s_hammer) delay(2);
}
