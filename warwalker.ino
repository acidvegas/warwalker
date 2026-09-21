/*
 * XiaoWardrive - WiFi (2.4 + 5 GHz) + BLE survey logger with GPS
 *
 * Board: Seeed XIAO ESP32-C5   (dual-band WiFi 6 + BLE via NimBLE)
 *
 * DESIGN: bounded-cache dedup. A fixed-size table, direct-mapped on the MAC
 * hash, holds recently-seen networks - constant RAM and constant lookup cost
 * regardless of how many are around. A network is logged the first time it's
 * seen and again only when seen RELOG_DELTA dB STRONGER (closer -> a better GPS
 * point). Repeat sightings at similar/weaker signal are skipped, so downtown
 * doesn't flood the log. Crucially, a cache MISS always logs - so a network can
 * NEVER be skipped; the worst case, two MACs colliding into the same bucket, is
 * one harmless extra row that offline dedup removes. Unique
 * totals and transmitter-position solving happen offline from the CSV (see
 * tools/solve_positions.py); each row carries lat/lon/rssi for triangulation.
 *
 * ---- One-button UI (D2) ---------------------------------------------------
 *   SHORT press : next screen (ring):
 *       Overview -> Open -> 2.4 -> 5G -> BLE -> Channels -> GPS -> Fox
 *       -> System -> Wipe -> (back to Overview)
 *   LONG press (~1s) : current screen's action:
 *       Fox    -> cycle hunt target
 *       System -> buzzer self-test (5 s)
 *       Wipe   -> hold 4 s to erase all logs (release cancels)
 *
 * On-screen counters show the LAST SCAN's count per band (live density). The
 * cumulative total of rows logged is on the System page. True unique totals
 * come from the CSV offline.
 *
 * ---- Wiring ---------------------------------------------------------------
 *   OLED VCC 3V3  GND GND  SDA D4  SCL D5
 *   GPS  VCC 3V3  GND GND  TX D7 (listen)  RX D6 (talk)  PPS -
 *   SD   3V3 3V3  GND GND  CS D3  MOSI D10  CLK D8  MISO D9
 *   Buzzer + D0 (passive, tone())   - GND
 *   Button D2 -> GND (internal pull-up)
 *
 * Scanning is passive. The open-network connect step is active access - only
 * aim it at networks you are authorized to use.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <sys/time.h>

static const char *SW_VERSION = "3.1";

// ============================================================== config =====

U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

static const uint8_t PIN_SDA = D4;
static const uint8_t PIN_SCL = D5;
static const uint8_t PIN_GPS_RX = D7;
static const uint8_t PIN_GPS_TX = D6;
static const uint8_t PIN_SD_CS = D3;
static const uint8_t PIN_SD_SCK = D8;
static const uint8_t PIN_SD_MISO = D9;
static const uint8_t PIN_SD_MOSI = D10;
static const uint8_t PIN_BUZZER = D0;
static const uint8_t PIN_BUTTON = D2;

static const bool BUTTON_ACTIVE_LOW = true;
static const uint16_t BEEP_FREQ = 2700;

// GPS
static const uint32_t BAUD_CANDIDATES[] = {9600, 38400, 57600, 115200, 4800};
static const uint8_t NUM_BAUDS = sizeof(BAUD_CANDIDATES) / sizeof(BAUD_CANDIDATES[0]);
static const uint32_t BAUD_TRY_MS = 3000;
static const uint32_t FIX_STALE_MS = 5000;

// scanning
static const uint32_t WIFI_MS_PER_CHAN = 150;
static const uint32_t BLE_SCAN_SECS = 4;
static const uint32_t REDRAW_MS = 200;

// on-screen recent lists (bounded, fixed RAM - browse + fox only)
static const uint8_t DISP_LIST_MAX = 48;
static const uint32_t LIST_SCROLL_MS = 900;

// recent-sighting dedup cache (bounded -> constant RAM). Miss = always log, so
// a network can never be skipped; re-log only when RELOG_DELTA dB stronger.
// Bucket counts, must be powers of two (the hash masks with cap-1).
static const uint16_t WIFI_SEEN_MAX = 1024;  // ~7.2 KB
static const uint16_t BLE_SEEN_MAX = 512;    // ~3.6 KB
static const int RELOG_DELTA = 6;            // dB improvement that re-logs

// open-network connect
static const uint32_t CONNECT_TIMEOUT_MS = 6000;
static const uint8_t MAX_OPENS_PER_SCAN = 6;
static const uint16_t TRIED_OPEN_MAX = 256;   // per-BSSID, tried-once
static const uint16_t TRIED_SSID_MAX = 64;    // per-SSID skip (dense captive venues)

// SD
static const uint32_t SD_POLL_MS = 5000;
static const uint8_t SD_ALERT_PCT = 90;
static const uint32_t SD_ALERT_REPEAT_MS = 300000;
static const uint32_t LOG_FLUSH_MS = 2000;
static const uint32_t SD_REMOUNT_MS = 10000;

// button
static const uint32_t BTN_DEBOUNCE_MS = 30;
static const uint32_t BTN_LONG_MS = 900;
static const uint32_t BUZZER_TEST_MS = 5000;
static const uint32_t WIPE_HOLD_MS = 4000;

// fox hunt
static const uint32_t FOX_STALE_MS = 4000;

// battery. The XIAO C5 has a built-in 1:2 divider (two 100K) on BAT_VOLT_PIN,
// gated by BAT_VOLT_PIN_EN so it only draws while we are actually sampling.
// Voltage is reported raw rather than as a percentage: the discharge curve of
// a LiPo is nonlinear and a linear 3.0-4.2V map would just be a nicer-looking
// lie. Below BAT_PRESENT_V we assume there is no pack and we are on USB.
static const float BAT_LOW_V = 3.40f;
static const float BAT_PRESENT_V = 2.50f;
static const uint32_t BAT_ALERT_REPEAT_MS = 300000;

// pages
enum {
  PAGE_OVERVIEW = 0, PAGE_OPEN, PAGE_24, PAGE_5, PAGE_BLE,
  PAGE_CHAN, PAGE_GPS, PAGE_FOX, PAGE_SYS, PAGE_WIPE, PAGE_COUNT
};

// ============================================================== state ======

TinyGPSPlus gps;

uint8_t baudIndex = 0;
uint32_t baudSwitchedAt = 0;
bool baudLocked = false;
bool rtcSynced = false;

bool sdOk = false;
uint32_t sdRemountAt = 0;
File wifiFile, bleFile;
int sessionId = 0;
uint8_t sdPct = 0;
bool sdAlerted = false;
uint32_t sdLastAlert = 0;

float batVolts = 0;
bool batAlerted = false;
uint32_t batLastAlert = 0;

// last-scan counts (live density shown on Overview)
uint32_t cnt24 = 0, cnt5 = 0, cntBle = 0;
// cumulative rows written this session (never resets except wipe)
uint32_t rowsLogged = 0;

const char *scanTag = "[boot]";
uint8_t currentPage = PAGE_OVERVIEW;

// button
bool btnPressed = false;
uint32_t btnDownAt = 0;
bool btnLongFired = false;

// ---- recent-sighting lists for browse screens (bounded) ----
struct NetInfo {
  uint8_t mac[6];
  char ssid[33];
  int8_t rssi;
  int16_t channel;
};
NetInfo list24[DISP_LIST_MAX];  uint8_t list24Count = 0;
NetInfo list5[DISP_LIST_MAX];   uint8_t list5Count = 0;
NetInfo listOpen[DISP_LIST_MAX]; uint8_t listOpenCount = 0;

struct BleInfo {
  uint8_t mac[6];
  char name[24];
  int8_t rssi;
};
BleInfo listBle[DISP_LIST_MAX]; uint8_t listBleCount = 0;

// channel histogram for the current cycle (reset each cycle)
uint16_t chanCount[201];

// recent-sighting dedup cache, direct-mapped on the MAC hash.
// `used` is not optional: a zeroed slot would otherwise compare equal to a
// real 00:00:00:00:00:00 MAC and skip that device forever.
struct SeenCache { uint8_t mac[6]; int8_t bestRssi; bool used; };
SeenCache wifiSeen[WIFI_SEEN_MAX];
SeenCache bleSeen[BLE_SEEN_MAX];

// Open networks already attempted - a ring of the most recent ones. When it
// fills, the oldest is pushed off rather than new ones being dropped, so the
// list always reflects where we are now. A network that ages out can be tried
// again, which is the point: by then we have walked somewhere else.
uint8_t triedOpen[TRIED_OPEN_MAX][6];
uint16_t triedOpenCount = 0;       // entries filled, caps at TRIED_OPEN_MAX
uint16_t triedOpenNext = 0;        // next slot to write, wraps
// SSIDs we've already tested once - skip every other AP with the same name so
// a captive system on dozens of APs doesn't eat the whole survey. Same ring.
char triedSsid[TRIED_SSID_MAX][33];
uint16_t triedSsidCount = 0;
uint16_t triedSsidNext = 0;

// fox hunt
bool foxHasTarget = false;
uint8_t foxMac[6];
char foxSsid[33] = "";
int16_t foxChan = 0;
int8_t foxRssi = -127;
uint32_t foxSeenAt = 0;
uint16_t foxSel = 0;
uint32_t foxNextClick = 0;

// Result of the connectivity probes run on an associated open network.
// Defined up here because the .ino preprocessor emits function prototypes
// above the first function, which would otherwise not know this type yet.
struct NetCheck {
  int code;             // probe-1 HTTP status, -1 = unreachable
  bool internet;        // probe 1 clean and probe 2 did not contradict it
  bool confirmed;       // probe 2 actually answered
  char publicIp[46];    // from probe 1, empty if we could not read it
};

// SD log buffers (batched block writes)
struct LogBuf { char data[1024]; uint16_t len; };
LogBuf wifiBuf = {{0}, 0};
LogBuf bleBuf = {{0}, 0};
uint32_t lastFlush = 0;

// ---- BLE async hand-off ----
struct BleHit { uint8_t mac[6]; int8_t rssi; char name[24]; };
static const uint8_t BLE_Q = 96;
volatile BleHit bleQ[BLE_Q];
volatile uint8_t bleQHead = 0, bleQTail = 0;
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool bleScanDone = false;
BLEScan *pBLEScan = nullptr;
bool bleEnabled = false;
uint32_t bleThisScan = 0;
// Advertisements lost to a full bleQ. Only ever incremented inside bleMux, and
// a 32-bit aligned load is atomic, so the display can read it unsynchronised.
uint32_t bleDropped = 0;

// ============================================================== helpers =====

static void feedGps() {
  while (Serial1.available()) gps.encode(Serial1.read());
}
static bool gpsFix() {
  return gps.location.isValid() && gps.location.age() < FIX_STALE_MS;
}
static int gpsSats() {
  return gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
}

static void maintainBaud() {
  if (baudLocked) return;
  if (gps.sentencesWithFix() > 0 || gps.passedChecksum() > 0) {
    baudLocked = true;
    Serial.printf("GPS locked at %lu baud\n", (unsigned long)BAUD_CANDIDATES[baudIndex]);
  } else if (millis() - baudSwitchedAt > BAUD_TRY_MS) {
    baudIndex = (baudIndex + 1) % NUM_BAUDS;
    Serial1.end();
    Serial1.begin(BAUD_CANDIDATES[baudIndex], SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    baudSwitchedAt = millis();
  }
}

static time_t toEpochUTC(int y, int mo, int d, int h, int mi, int s) {
  static const int cum[] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
  long days = (y - 1970) * 365 + (y - 1969) / 4 - (y - 1901) / 100 + (y - 1601) / 400;
  days += cum[mo - 1] + (d - 1);
  if (mo > 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) days += 1;
  return (time_t)days * 86400 + h * 3600 + mi * 60 + s;
}

static void maybeSyncRtc() {
  if (rtcSynced) return;
  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() > 2000) {
    struct timeval tv;
    tv.tv_sec = toEpochUTC(gps.date.year(), gps.date.month(), gps.date.day(),
                           gps.time.hour(), gps.time.minute(), gps.time.second());
    tv.tv_usec = 0;
    settimeofday(&tv, nullptr);
    rtcSynced = true;
    Serial.println("RTC synced from GPS");
  }
}

static void serviceButton();

static void waitPump(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { feedGps(); serviceButton(); delay(2); }
}

// ---- buzzer (passive) ----
static void buzzOn() { tone(PIN_BUZZER, BEEP_FREQ); }
static void buzzOff() { noTone(PIN_BUZZER); digitalWrite(PIN_BUZZER, LOW); }
static void beep(uint32_t onMs, uint32_t offMs, uint8_t count) {
  for (uint8_t i = 0; i < count; i++) {
    buzzOn(); waitPump(onMs); buzzOff();
    if (i + 1 < count) waitPump(offMs);
  }
}

// ---- MAC ----
static bool macEq(const uint8_t *a, const uint8_t *b) {
  for (uint8_t i = 0; i < 6; i++) if (a[i] != b[i]) return false;
  return true;
}
static const char *macStr(const uint8_t *m) {
  static char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
           m[0], m[1], m[2], m[3], m[4], m[5]);
  return b;
}

// ---- browse lists (bounded, move-to-front, newest at index 0) ----
static void netUpsert(NetInfo *L, uint8_t &count, const uint8_t *mac,
                      const char *ssid, int8_t rssi, int16_t ch) {
  int idx = -1;
  for (uint8_t i = 0; i < count; i++) if (macEq(L[i].mac, mac)) { idx = i; break; }
  if (idx >= 0) { for (int j = idx; j > 0; j--) L[j] = L[j - 1]; }
  else { if (count < DISP_LIST_MAX) count++; for (int j = count - 1; j > 0; j--) L[j] = L[j - 1]; }
  memcpy(L[0].mac, mac, 6);
  strncpy(L[0].ssid, ssid, sizeof(L[0].ssid) - 1);
  L[0].ssid[sizeof(L[0].ssid) - 1] = 0;
  L[0].rssi = rssi; L[0].channel = ch;
}
static void bleUpsert(const uint8_t *mac, const char *name, int8_t rssi) {
  int idx = -1;
  for (uint8_t i = 0; i < listBleCount; i++) if (macEq(listBle[i].mac, mac)) { idx = i; break; }
  if (idx >= 0) { for (int j = idx; j > 0; j--) listBle[j] = listBle[j - 1]; }
  else { if (listBleCount < DISP_LIST_MAX) listBleCount++; for (int j = listBleCount - 1; j > 0; j--) listBle[j] = listBle[j - 1]; }
  memcpy(listBle[0].mac, mac, 6);
  strncpy(listBle[0].name, name, sizeof(listBle[0].name) - 1);
  listBle[0].name[sizeof(listBle[0].name) - 1] = 0;
  listBle[0].rssi = rssi;
}

// FNV-1a over the 6 MAC bytes, folded into a bucket index.
static uint16_t macHash(const uint8_t *m, uint16_t mask) {
  uint32_t h = 2166136261u;
  for (uint8_t i = 0; i < 6; i++) { h ^= m[i]; h *= 16777619u; }
  return (uint16_t)((h ^ (h >> 16)) & mask);
}

// Bounded dedup cache, direct-mapped on the MAC hash: one probe, no scanning
// and no shifting, so cost per sighting is constant no matter how full it is.
// Returns 0 = skip (seen, not stronger), 1 = new (log), 2 = stronger (log).
//
// A MAC always lands in the same bucket. Whatever was there is overwritten,
// which is the eviction policy - a collision costs one extra row, never a
// missed network, exactly as with the old LRU. Anything that is not an exact
// MAC match returns 1 and logs, so nothing can ever be silently dropped.
static uint8_t seenClassify(SeenCache *C, uint16_t cap,
                            const uint8_t *mac, int8_t rssi) {
  SeenCache &e = C[macHash(mac, cap - 1)];
  if (e.used && macEq(e.mac, mac)) {
    if (rssi >= e.bestRssi + RELOG_DELTA) { e.bestRssi = rssi; return 2; }
    return 0;
  }
  memcpy(e.mac, mac, 6);        // empty slot or a colliding MAC - take it
  e.bestRssi = rssi;
  e.used = true;
  return 1;
}

static bool alreadyTriedOpen(const uint8_t *mac) {
  for (uint16_t i = 0; i < triedOpenCount; i++) if (macEq(triedOpen[i], mac)) return true;
  return false;
}
static void markTriedOpen(const uint8_t *mac) {
  memcpy(triedOpen[triedOpenNext], mac, 6);
  triedOpenNext = (triedOpenNext + 1) % TRIED_OPEN_MAX;
  if (triedOpenCount < TRIED_OPEN_MAX) triedOpenCount++;
}
static bool isTriedSsid(const char *s) {
  for (uint16_t i = 0; i < triedSsidCount; i++)
    if (strcmp(triedSsid[i], s) == 0) return true;
  return false;
}
static void addTriedSsid(const char *s) {
  strncpy(triedSsid[triedSsidNext], s, 32);
  triedSsid[triedSsidNext][32] = 0;
  triedSsidNext = (triedSsidNext + 1) % TRIED_SSID_MAX;
  if (triedSsidCount < TRIED_SSID_MAX) triedSsidCount++;
}

static const char *authStr(wifi_auth_mode_t m) {
  switch (m) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA_PSK";
    case WIFI_AUTH_WPA2_PSK: return "WPA2_PSK";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA_WPA2_PSK";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2_ENT";
    case WIFI_AUTH_WPA3_PSK: return "WPA3_PSK";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2_WPA3_PSK";
    case WIFI_AUTH_WAPI_PSK: return "WAPI_PSK";
    case WIFI_AUTH_OWE: return "OWE";
    default: return "UNKNOWN";
  }
}

// ============================================================== SD / CSV ====

static const char *CSV_HEADER =
    "timestamp_utc,type,bssid,ssid,band,channel,rssi,auth,hidden,"
    "lat,lon,alt_m,sats,hdop,reason,local_ip,public_ip";

static void bufFlush(File &f, LogBuf &b) {
  if (!sdOk || !f || b.len == 0) return;
  size_t w = f.write((const uint8_t *)b.data, b.len);
  f.flush();
  if (w != b.len || f.getWriteError()) {
    Serial.printf("SD write error - dropping %u buffered bytes (%u written), will remount\n",
                  (unsigned)(b.len - w), (unsigned)w);
    sdOk = false;
  }
  b.len = 0;
}
static void bufAppendLine(File &f, LogBuf &b, const String &line) {
  if (b.len + line.length() + 1 >= sizeof(b.data)) bufFlush(f, b);
  memcpy(b.data + b.len, line.c_str(), line.length());
  b.len += line.length();
  b.data[b.len++] = '\n';
}

static void nowTimestamp(char *out, size_t n) {
  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() > 2000) {
    snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             gps.date.year(), gps.date.month(), gps.date.day(),
             gps.time.hour(), gps.time.minute(), gps.time.second());
  } else if (rtcSynced) {
    time_t t = time(nullptr);
    struct tm *g = gmtime(&t);
    strftime(out, n, "%Y-%m-%dT%H:%M:%SZ", g);
  } else {
    out[0] = 0;
  }
}

// Log one row. Called for EVERY sighting - no dedup here by design.
// localIp/publicIp are only set for open-network connect rows; every other
// sighting leaves them blank.
static void logRow(File &f, LogBuf &buf, const char *type, const String &mac,
                   const String &ssidRaw, const char *band, int channel,
                   int rssi, const char *auth, int hidden, const char *reason,
                   const char *localIp = nullptr, const char *publicIp = nullptr) {
  if (!sdOk || !f) return;
  char ts[32];
  nowTimestamp(ts, sizeof(ts));

  String q = "\"";
  for (size_t i = 0; i < ssidRaw.length(); i++) {
    char c = ssidRaw[i];
    if (c == '"') q += "\"\"";
    else if (c == '\n' || c == '\r') q += ' ';
    else q += c;
  }
  q += "\"";

  String line;
  line.reserve(224);
  // One field per statement, each followed by its own separator. The optional
  // fields write nothing when absent, but the comma is always emitted - the row
  // must keep all 17 columns of CSV_HEADER.
  line += ts;
  line += ',';
  line += type;
  line += ',';
  line += mac;
  line += ',';
  line += q;
  line += ',';
  line += band;
  line += ',';
  if (channel >= 0) line += channel;
  line += ',';
  line += rssi;
  line += ',';
  if (auth) line += auth;
  line += ',';
  if (hidden >= 0) line += hidden;
  line += ',';
  if (gpsFix()) {
    line += String(gps.location.lat(), 6);
    line += ',';
    line += String(gps.location.lng(), 6);
    line += ',';
    if (gps.altitude.isValid()) line += String(gps.altitude.meters(), 1);
    line += ',';
    line += gpsSats();
    line += ',';
    if (gps.hdop.isValid()) line += String(gps.hdop.hdop(), 1);
    line += ',';
  } else {
    line += ",,,,,";        // lat, lon, alt_m, sats, hdop all empty
  }
  line += reason;
  line += ',';
  if (localIp) line += localIp;
  line += ',';
  if (publicIp) line += publicIp;

  bufAppendLine(f, buf, line);
  rowsLogged++;
}

// ============================================================== controls ====

static void buzzerTest() {
  Serial.println("Buzzer self-test (5s)");
  display.clearBuffer();
  display.setFont(u8g2_font_7x13B_tf);
  display.drawStr(0, 22, "BUZZER TEST");
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 42, "5 second tone");
  display.sendBuffer();
  buzzOn(); waitPump(BUZZER_TEST_MS); buzzOff();
}

static void resetAllState() {
  memset(chanCount, 0, sizeof(chanCount));
  list24Count = list5Count = listOpenCount = listBleCount = 0;
  memset(wifiSeen, 0, sizeof(wifiSeen));
  memset(bleSeen, 0, sizeof(bleSeen));
  triedOpenCount = 0; triedOpenNext = 0;
  triedSsidCount = 0; triedSsidNext = 0;
  cnt24 = cnt5 = cntBle = 0;
  rowsLogged = 0;
  bleDropped = 0;
  foxHasTarget = false; foxSel = 0;
}

static int nextSessionId();
static void openLogs();
static void writeSessionMeta();

// Collect the names first, then remove - deleting mid-iteration can make the
// directory walk skip entries and leave files behind.
static void removeDirFiles(const char *dir) {
  uint8_t n;
  uint8_t pass = 0;                     // cap passes: a file that refuses to
  do {                                  // delete must not spin us forever
    String hits[32];
    n = 0;
    File d = SD.open(dir);
    if (!d) return;
    if (!d.isDirectory()) { d.close(); return; }
    File f;
    while (n < 32 && (f = d.openNextFile())) {
      String name = f.name();
      f.close();
      hits[n++] = name.startsWith("/") ? name : (String(dir) + "/" + name);
    }
    d.close();
    for (uint8_t i = 0; i < n; i++) SD.remove(hits[i].c_str());
  } while (n == 32 && ++pass < 64);
}

// Per-session metadata lives at the card root as /session_NNNN.json.
static void removeSessionMeta() {
  uint16_t total = 0;
  uint8_t n;
  uint8_t pass = 0;
  do {
    String hits[32];
    n = 0;
    File d = SD.open("/");
    if (!d) break;
    File f;
    while (n < 32 && (f = d.openNextFile())) {
      String name = f.name();
      bool isDir = f.isDirectory();
      f.close();
      if (isDir) continue;
      int slash = name.lastIndexOf('/');
      String base = slash >= 0 ? name.substring(slash + 1) : name;
      if (base.startsWith("session_") && base.endsWith(".json"))
        hits[n++] = name.startsWith("/") ? name : ("/" + base);
    }
    d.close();
    for (uint8_t i = 0; i < n; i++) SD.remove(hits[i].c_str());
    total += n;
  } while (n == 32 && ++pass < 64);
  Serial.printf("wipe: removed %u session_*.json\n", total);
}

static void wipeSD() {
  Serial.println("WIPE: erasing all logs");
  display.clearBuffer();
  display.setFont(u8g2_font_7x13B_tf);
  display.drawStr(0, 30, "WIPING...");
  display.sendBuffer();

  bufFlush(wifiFile, wifiBuf);
  bufFlush(bleFile, bleBuf);
  if (wifiFile) wifiFile.close();
  if (bleFile) bleFile.close();

  if (sdOk) {
    removeDirFiles("/wifi_logs");
    removeDirFiles("/ble_logs");
    removeSessionMeta();
    SD.remove("/session.txt");
  }
  resetAllState();

  if (sdOk) {
    sessionId = nextSessionId();
    openLogs();
    writeSessionMeta();
  }

  display.clearBuffer();
  display.setFont(u8g2_font_7x13B_tf);
  display.drawStr(0, 30, "WIPED. FRESH.");
  display.sendBuffer();
  beep(120, 120, 2);
  waitPump(700);
  currentPage = PAGE_OVERVIEW;
}

static void foxCycleTarget();

static void pageLongAction() {
  switch (currentPage) {
    case PAGE_FOX: foxCycleTarget(); break;
    case PAGE_SYS: buzzerTest(); break;
    default: break;
  }
}

static void serviceButton() {
  // waitPump() services the button, and the long-press actions below call
  // waitPump() - guard against re-entering ourselves from inside an action.
  static bool inService = false;
  if (inService) return;
  inService = true;

  bool down = (digitalRead(PIN_BUTTON) == (BUTTON_ACTIVE_LOW ? LOW : HIGH));
  uint32_t now = millis();
  if (down && !btnPressed) {
    btnPressed = true; btnDownAt = now; btnLongFired = false;
  } else if (down && btnPressed) {
    if (currentPage == PAGE_WIPE) {
      if (!btnLongFired && now - btnDownAt >= WIPE_HOLD_MS) { btnLongFired = true; wipeSD(); }
    } else if (!btnLongFired && now - btnDownAt >= BTN_LONG_MS) {
      btnLongFired = true; pageLongAction();
    }
  } else if (!down && btnPressed) {
    uint32_t held = now - btnDownAt;
    btnPressed = false;
    if (!btnLongFired && held >= BTN_DEBOUNCE_MS && held < BTN_LONG_MS)
      currentPage = (currentPage + 1) % PAGE_COUNT;
  }

  inService = false;
}

static void serviceSerial();

static void pump() { feedGps(); serviceButton(); serviceSerial(); }

// Averaged over 16 samples to smooth ADC noise; analogReadMilliVolts applies
// the chip's factory calibration so no manual correction is needed.
static void readBattery() {
  digitalWrite(BAT_VOLT_PIN_EN, HIGH);
  delay(2);                                  // let the divider settle
  uint32_t mv = 0;
  for (uint8_t i = 0; i < 16; i++) mv += analogReadMilliVolts(BAT_VOLT_PIN);
  digitalWrite(BAT_VOLT_PIN_EN, LOW);        // stop it draining the pack
  batVolts = (mv / 16.0f) * 2.0f / 1000.0f;  // 1:2 divider
}

static void updateStatus() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (last != 0 && now - last < SD_POLL_MS) return;
  last = now;

  readBattery();
  if (batVolts >= BAT_PRESENT_V && batVolts < BAT_LOW_V) {
    if (!batAlerted || now - batLastAlert >= BAT_ALERT_REPEAT_MS) {
      batAlerted = true; batLastAlert = now;
      Serial.printf("battery low: %.2fV\n", batVolts);
      beep(400, 150, 2);                     // two long beeps = low battery
    }
  } else if (batVolts >= BAT_LOW_V + 0.05f) {
    batAlerted = false;
  }

  if (!sdOk) { sdPct = 0; return; }
  uint64_t total = SD.totalBytes(), used = SD.usedBytes();
  sdPct = total ? (uint8_t)((used * 100ULL) / total) : 0;
  if (sdPct >= SD_ALERT_PCT) {
    if (!sdAlerted || now - sdLastAlert >= SD_ALERT_REPEAT_MS) {
      sdAlerted = true; sdLastAlert = now;
      Serial.printf("SD %u%% full - alert\n", sdPct);
      beep(120, 120, 3); waitPump(400); beep(120, 120, 3);
    }
  } else if (sdPct < SD_ALERT_PCT - 2) {
    sdAlerted = false;
  }
}

// ============================================================== display =====

static void fmtBig(uint32_t v, char *b, size_t n) {
  if (v < 10000) snprintf(b, n, "%lu", (unsigned long)v);
  else if (v < 1000000) snprintf(b, n, "%lu.%luk", (unsigned long)(v / 1000), (unsigned long)((v % 1000) / 100));
  else snprintf(b, n, "%lu.%luM", (unsigned long)(v / 1000000), (unsigned long)((v % 1000000) / 100000));
}

static void drawGpsIcon(int x, int y, bool fix) {
  int cx = x + 3, cy = y + 4;
  if (fix) display.drawDisc(cx, cy, 3);
  else { display.drawCircle(cx, cy, 3); display.drawLine(cx - 3, cy - 3, cx + 3, cy + 3); }
}

static const char *pageTitle(uint8_t p) {
  static char b[16];
  switch (p) {
    case PAGE_OVERVIEW: return scanTag;
    case PAGE_OPEN: snprintf(b, sizeof(b), "OPEN n=%u", listOpenCount); return b;
    case PAGE_24: snprintf(b, sizeof(b), "2.4 last=%lu", (unsigned long)cnt24); return b;
    case PAGE_5: snprintf(b, sizeof(b), "5G last=%lu", (unsigned long)cnt5); return b;
    case PAGE_BLE: snprintf(b, sizeof(b), "BLE last=%lu", (unsigned long)cntBle); return b;
    case PAGE_CHAN: return "CHANNELS";
    case PAGE_GPS: return "GPS";
    case PAGE_FOX: return "FOX HUNT";
    case PAGE_SYS: return "SYSTEM";
    case PAGE_WIPE: return "WIPE SD";
    default: return "?";
  }
}

static void drawHeader() {
  display.setFont(u8g2_font_6x12_tr);
  display.drawStr(0, 10, pageTitle(currentPage));
  int iconX = 119;
  drawGpsIcon(iconX, 1, gpsFix());
  display.setFont(u8g2_font_5x7_tf);
  if (sdOk) {
    char s[8]; snprintf(s, sizeof(s), "%u%%", sdPct);
    int w = display.getStrWidth(s);
    display.drawStr(iconX - 3 - w, 9, s);
  } else {
    display.drawStr(iconX - 3 - 20, 9, "NOSD");
  }
  display.drawHLine(0, 13, 128);
}

static void drawTile(int x, int yLabel, int yNum, const char *label, uint32_t v) {
  display.setFont(u8g2_font_5x7_tf);
  display.drawStr(x, yLabel, label);
  char b[12];
  if (v < 10000) {
    snprintf(b, sizeof(b), "%lu", (unsigned long)v);
    display.setFont(u8g2_font_logisoso16_tn);
    display.drawStr(x, yNum, b);
  } else {
    fmtBig(v, b, sizeof(b));
    display.setFont(u8g2_font_7x13B_tf);
    display.drawStr(x, yNum - 2, b);
  }
}

static void drawOverviewBody() {
  // Band tiles = count seen in the LAST scan (live density).
  drawTile(2, 22, 40, "2.4 now", cnt24);
  drawTile(66, 22, 40, "5G now", cnt5);
  drawTile(2, 46, 63, "BLE now", cntBle);
  drawTile(66, 46, 63, "SATS", (uint32_t)gpsSats());
}

static void drawNetList(NetInfo *L, uint8_t count) {
  display.setFont(u8g2_font_5x7_tf);
  const int rows = 5, y0 = 22, dy = 10;
  if (count == 0) { display.drawStr(0, 32, "(none seen yet)"); return; }
  uint8_t start = (count > rows) ? (millis() / LIST_SCROLL_MS) % count : 0;
  for (int r = 0; r < rows; r++) {
    uint8_t idx;
    if (count <= rows) { if (r >= count) break; idx = r; }
    else idx = (start + r) % count;
    NetInfo &e = L[idx];
    const char *ss = e.ssid[0] ? e.ssid : "<hidden>";
    char line[40];
    snprintf(line, sizeof(line), "%-13.13s %4d c%d", ss, e.rssi, e.channel);
    display.drawStr(0, y0 + r * dy, line);
  }
}

static void drawBleList() {
  display.setFont(u8g2_font_5x7_tf);
  const int rows = 5, y0 = 22, dy = 10;
  if (listBleCount == 0) { display.drawStr(0, 32, "(none seen yet)"); return; }
  uint8_t start = (listBleCount > rows) ? (millis() / LIST_SCROLL_MS) % listBleCount : 0;
  for (int r = 0; r < rows; r++) {
    uint8_t idx;
    if (listBleCount <= rows) { if (r >= listBleCount) break; idx = r; }
    else idx = (start + r) % listBleCount;
    BleInfo &e = listBle[idx];
    char nm[18];
    if (e.name[0]) snprintf(nm, sizeof(nm), "%s", e.name);
    else snprintf(nm, sizeof(nm), "%02X:%02X:%02X", e.mac[3], e.mac[4], e.mac[5]);
    char line[40];
    snprintf(line, sizeof(line), "%-15.15s %4d", nm, e.rssi);
    display.drawStr(0, y0 + r * dy, line);
  }
}

static void drawChanBody() {
  int active[64]; uint16_t val[64]; int m = 0; uint16_t mx = 1;
  for (int ch = 1; ch <= 200 && m < 64; ch++) {
    if (chanCount[ch]) {
      active[m] = ch; val[m] = chanCount[ch];
      if (val[m] > mx) mx = val[m];
      m++;
    }
  }
  display.setFont(u8g2_font_5x7_tf);
  if (m == 0) { display.drawStr(0, 32, "(no APs this cycle)"); return; }
  // Fractional x-step so every active channel stays on the 128 px screen, no
  // matter how many there are. Bars are >=1 px; labels thin out as it gets busy.
  int bw = 128 / m; if (bw > 14) bw = 14;
  int barW = bw > 1 ? bw - 1 : 1;
  int baseY = 54;
  for (int i = 0; i < m; i++) {
    int h = (int)((uint32_t)val[i] * 34 / mx);
    int x = (int)((uint32_t)i * (128 - barW) / (m > 1 ? m - 1 : 1));
    display.drawBox(x, baseY - h, barW, h);
  }
  int step = (m + 7) / 8;                  // at most 8 labels, evenly spread
  for (int i = 0; i < m; i += step) {
    char c[5]; snprintf(c, sizeof(c), "%d", active[i]);
    int x = (int)((uint32_t)i * (128 - barW) / (m > 1 ? m - 1 : 1));
    if (x + display.getStrWidth(c) > 128) x = 128 - display.getStrWidth(c);
    display.drawStr(x, 63, c);
  }
}

static void drawGpsBody() {
  display.setFont(u8g2_font_6x10_tf);
  char b[40];
  if (gpsFix()) {
    snprintf(b, sizeof(b), "FIX   sats %d", gpsSats()); display.drawStr(0, 24, b);
    snprintf(b, sizeof(b), "LAT %.6f", gps.location.lat()); display.drawStr(0, 35, b);
    snprintf(b, sizeof(b), "LON %.6f", gps.location.lng()); display.drawStr(0, 46, b);
    String extra;
    if (gps.altitude.isValid()) extra += String((int)gps.altitude.meters()) + "m ";
    if (gps.hdop.isValid()) extra += "h" + String(gps.hdop.hdop(), 1) + " ";
    if (gps.time.isValid()) {
      char t[16];
      snprintf(t, sizeof(t), "%02d:%02d:%02dZ", gps.time.hour(), gps.time.minute(), gps.time.second());
      extra += t;
    }
    display.drawStr(0, 57, extra.c_str());
  } else {
    display.drawStr(0, 28, gps.charsProcessed() > 10 ? "Searching for sky..." : "No GPS data (wiring?)");
    snprintf(b, sizeof(b), "sats in view: %d", gpsSats()); display.drawStr(0, 44, b);
  }
}

static void drawFoxBody() {
  display.setFont(u8g2_font_6x10_tf);
  if (!foxHasTarget) {
    display.drawStr(0, 30, "No target.");
    display.drawStr(0, 44, "Hold btn: pick one");
    return;
  }
  const char *ss = foxSsid[0] ? foxSsid : "<hidden>";
  char t[22]; snprintf(t, sizeof(t), "%.20s", ss);
  display.drawStr(0, 24, t);
  bool stale = (millis() - foxSeenAt) > FOX_STALE_MS || foxSeenAt == 0;
  char b[28];
  if (stale) snprintf(b, sizeof(b), "searching  c%d", foxChan);
  else snprintf(b, sizeof(b), "%d dBm  c%d", foxRssi, foxChan);
  display.setFont(u8g2_font_7x13B_tf);
  display.drawStr(0, 40, b);
  int pct = stale ? 0 : (int)constrain(map(foxRssi, -95, -35, 0, 100), 0, 100);
  display.drawFrame(0, 45, 100, 8);
  display.drawBox(0, 45, pct, 8);
  display.setFont(u8g2_font_5x7_tf);
  display.drawStr(0, 63, "hold btn: next target");
}

static void drawSysBody() {
  display.setFont(u8g2_font_5x7_tf);
  char b[40];
  uint32_t s = millis() / 1000;
  snprintf(b, sizeof(b), "up %luh%02lum%02lus  v%s",
           (unsigned long)(s / 3600), (unsigned long)((s % 3600) / 60),
           (unsigned long)(s % 60), SW_VERSION);
  display.drawStr(0, 21, b);
  snprintf(b, sizeof(b), "last 2.4:%lu 5:%lu BLE:%lu",
           (unsigned long)cnt24, (unsigned long)cnt5, (unsigned long)cntBle);
  display.drawStr(0, 31, b);
  snprintf(b, sizeof(b), "rows:%lu  bledrop:%lu",
           (unsigned long)rowsLogged, (unsigned long)bleDropped);
  display.drawStr(0, 41, b);
  char bat[12];
  if (batVolts >= BAT_PRESENT_V) snprintf(bat, sizeof(bat), "%.2fV", batVolts);
  else snprintf(bat, sizeof(bat), "USB");
  if (sdOk) snprintf(b, sizeof(b), "SD %u%% bat %s h%luk", sdPct, bat, (unsigned long)(ESP.getFreeHeap() / 1024));
  else snprintf(b, sizeof(b), "SD -- bat %s h%luk", bat, (unsigned long)(ESP.getFreeHeap() / 1024));
  display.drawStr(0, 51, b);
  display.drawStr(0, 62, "hold btn: buzzer test");
}

static void drawWipeBody() {
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 26, "Erase ALL logs?");
  if (btnPressed && currentPage == PAGE_WIPE) {
    uint32_t held = millis() - btnDownAt;
    int pct = (int)constrain((long)(held * 100 / WIPE_HOLD_MS), 0L, 100L);
    display.drawFrame(0, 34, 100, 10);
    display.drawBox(0, 34, pct, 10);
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(0, 55, "keep holding to WIPE");
    display.drawStr(0, 63, "release = cancel");
  } else {
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(0, 45, "Hold btn 4s to erase.");
    display.drawStr(0, 55, "Short press = leave.");
  }
}

static void drawScreen() {
  display.clearBuffer();
  drawHeader();
  switch (currentPage) {
    case PAGE_OPEN: drawNetList(listOpen, listOpenCount); break;
    case PAGE_24: drawNetList(list24, list24Count); break;
    case PAGE_5: drawNetList(list5, list5Count); break;
    case PAGE_BLE: drawBleList(); break;
    case PAGE_CHAN: drawChanBody(); break;
    case PAGE_GPS: drawGpsBody(); break;
    case PAGE_FOX: drawFoxBody(); break;
    case PAGE_SYS: drawSysBody(); break;
    case PAGE_WIPE: drawWipeBody(); break;
    default: drawOverviewBody(); break;
  }
  display.sendBuffer();
}

static void drawConnecting(const String &ssid, const char *state) {
  display.clearBuffer();
  display.setFont(u8g2_font_6x12_tr);
  display.drawStr(0, 12, "OPEN NETWORK");
  display.drawHLine(0, 15, 128);
  display.setFont(u8g2_font_6x10_tf);
  String s = ssid.length() ? ssid : String("<hidden>");
  if (s.length() > 20) s = s.substring(0, 20);
  display.drawStr(0, 30, s.c_str());
  // An IPv4 address needs the narrow font to fit 128 px; short status words
  // like INTERNET / CAPTIVE get the bold one.
  display.setFont(strlen(state) > 12 ? u8g2_font_6x10_tf : u8g2_font_7x13B_tf);
  display.drawStr(0, 52, state);
  display.sendBuffer();
}

static void maybeDraw() {
  static uint32_t last = 0;
  if (millis() - last >= REDRAW_MS) {
    last = millis();
    updateStatus();
    drawScreen();
  }
}

// ============================================================== fox hunt ====

static void foxCycleTarget() {
  uint16_t total = (uint16_t)list24Count + list5Count;
  if (total == 0) { foxHasTarget = false; return; }
  foxSel = (foxSel + 1) % total;
  NetInfo *e;
  if (foxSel < list24Count) e = &list24[foxSel];
  else e = &list5[foxSel - list24Count];
  memcpy(foxMac, e->mac, 6);
  strncpy(foxSsid, e->ssid, sizeof(foxSsid) - 1);
  foxSsid[sizeof(foxSsid) - 1] = 0;
  foxChan = e->channel;
  foxRssi = e->rssi;
  foxSeenAt = 0;
  foxHasTarget = true;
  Serial.printf("FOX target -> %s (%s) c%d\n", macStr(foxMac), foxSsid, foxChan);
}

static void foxBuzzer() {
  if (currentPage != PAGE_FOX || !foxHasTarget) { buzzOff(); return; }
  uint32_t now = millis();
  bool stale = (now - foxSeenAt) > FOX_STALE_MS || foxSeenAt == 0;
  if (stale) {
    if ((int32_t)(now - foxNextClick) >= 0) { tone(PIN_BUZZER, 1200, 30); foxNextClick = now + 1000; }
    return;
  }
  int r = constrain(foxRssi, -95, -35);
  uint16_t freq = (uint16_t)map(r, -95, -35, 1500, 4200);
  uint32_t interval = (uint32_t)map(r, -95, -35, 600, 80);
  if ((int32_t)(now - foxNextClick) >= 0) { tone(PIN_BUZZER, freq, 35); foxNextClick = now + interval; }
}

static void foxTick() {
  if (list24Count + list5Count == 0) foxHasTarget = false;
  if (!foxHasTarget) foxCycleTarget();
  if (!foxHasTarget) { maybeDraw(); pump(); foxBuzzer(); delay(50); return; }
  bool is5 = foxChan >= 32;
  WiFi.setBandMode(is5 ? WIFI_BAND_MODE_5G_ONLY : WIFI_BAND_MODE_2G_ONLY);
  int n = WiFi.scanNetworks(false, true, false, WIFI_MS_PER_CHAN,
                            foxChan > 0 ? (uint8_t)foxChan : 0);
  for (int i = 0; i < n; i++) {
    uint8_t *b = WiFi.BSSID(i);
    if (b && macEq(b, foxMac)) { foxRssi = (int8_t)WiFi.RSSI(i); foxSeenAt = millis(); }
  }
  WiFi.scanDelete();
  foxBuzzer(); pump(); maybeDraw();
}

// ============================================================== WiFi ========

struct OpenCand {
  char ssid[33];
  uint8_t mac[6];
  int channel;
  int rssi;
};

// ---- connectivity / captive-portal probing -------------------------------
// Both probes go to a HARDCODED IP with a manual Host: header, so no DNS
// lookup ever runs. That matters: the resolve happens inside connect(), BEFORE
// the socket timeout applies, so an AP that black-holes DNS would stall us far
// past our own timeout. Update these if the anycast addresses ever move.
//
// Probe 1 (Cloudflare) returns a plain-text key=value block that includes the
// PUBLIC IP as seen from the internet - one request gives us both the captive
// check and the WAN address.
// Probe 2 (Apple) is a deliberately unrelated network. Some portals whitelist
// one vendor's check endpoint so phones think they are online, so a single
// probe can report "internet" on a portal that blocks everything else.
// We only write "internet" when both agree.
static const char *PROBE1_IP = "1.1.1.1";
static const char *PROBE1_HOST = "cp.cloudflare.com";
static const char *PROBE1_PATH = "/cdn-cgi/trace";
static const char *PROBE2_IP = "17.253.125.201";
static const char *PROBE2_HOST = "captive.apple.com";
static const char *PROBE2_PATH = "/hotspot-detect.html";
static const uint32_t PROBE_MS = 4000;

// One plain HTTP GET. Returns the HTTP status, or -1 if unreachable. Up to
// bodyN-1 bytes of the response body land in body.
static int httpGet(const char *ip, const char *host, const char *path,
                   char *body, size_t bodyN) {
  static char raw[1600];        // static: keeps this off the loop task stack
  body[0] = 0;

  WiFiClient client;
  client.setConnectionTimeout(PROBE_MS);   // bounds connect() itself
  client.setTimeout(PROBE_MS);             // bounds the reads below
  if (!client.connect(ip, 80)) return -1;
  client.printf("GET %s HTTP/1.1\r\nHost: %s\r\n"
                "User-Agent: warwalker\r\nConnection: close\r\n\r\n", path, host);

  size_t len = 0;
  uint32_t t0 = millis();
  while (len < sizeof(raw) - 1 && millis() - t0 < PROBE_MS) {
    if (client.available()) {
      int c = client.read();
      if (c < 0) break;
      raw[len++] = (char)c;
    } else if (!client.connected()) {
      break;
    } else {
      feedGps(); serviceButton(); delay(5);
    }
  }
  client.stop();
  raw[len] = 0;
  if (len == 0) return -1;

  int code = -1;
  const char *sp = strchr(raw, ' ');          // "HTTP/1.1 200 OK"
  if (sp) code = atoi(sp + 1);
  const char *b = strstr(raw, "\r\n\r\n");
  if (b) { strncpy(body, b + 4, bodyN - 1); body[bodyN - 1] = 0; }
  return code;
}

static void checkConnectivity(NetCheck &r) {
  static char body[512];
  r.code = -1; r.internet = false; r.confirmed = false; r.publicIp[0] = 0;

  r.code = httpGet(PROBE1_IP, PROBE1_HOST, PROBE1_PATH, body, sizeof(body));
  if (r.code < 0) return;          // could not reach it at all -> no usable net
  if (r.code != 200) return;       // intercepted -> captive portal

  // Body is "key=value" lines; pull the ip= one.
  const char *p = nullptr;
  if (strncmp(body, "ip=", 3) == 0) p = body + 3;
  else { const char *q = strstr(body, "\nip="); if (q) p = q + 4; }
  if (p) {
    size_t i = 0;
    while (p[i] && p[i] != '\n' && p[i] != '\r' && i < sizeof(r.publicIp) - 1) {
      r.publicIp[i] = p[i]; i++;
    }
    r.publicIp[i] = 0;
  }

  int c2 = httpGet(PROBE2_IP, PROBE2_HOST, PROBE2_PATH, body, sizeof(body));
  if (c2 < 0) {                    // second opinion unavailable, do not downgrade
    r.internet = true; r.confirmed = false;
    return;
  }
  r.confirmed = true;
  r.internet = (c2 == 200 && strstr(body, "Success") != nullptr);
}

static void connectOpen(const struct OpenCand &c, const char *band) {
  String ssid = c.ssid;
  String mac = macStr(c.mac);
  Serial.printf("OPEN net '%s' - beep + connect\n", ssid.c_str());
  drawConnecting(ssid, "found...");
  beep(600, 0, 1);

  WiFi.setBandMode(WIFI_BAND_MODE_AUTO);
  drawConnecting(ssid, "connecting");
  WiFi.begin(ssid.c_str());
  uint32_t t0 = millis();
  while (millis() - t0 < CONNECT_TIMEOUT_MS) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED || st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) break;
    feedGps();
    serviceButton();
    if ((millis() - t0) % 500 < 20) {
      char msg[24];
      snprintf(msg, sizeof(msg), "connecting %lus", (unsigned long)((millis() - t0) / 1000));
      drawConnecting(ssid, msg);
    }
    delay(10);
  }

  if (WiFi.status() == WL_CONNECTED) {
    String lip = WiFi.localIP().toString();
    Serial.printf("  associated, local IP %s - probing internet\n", lip.c_str());
    drawConnecting(ssid, "checking net");

    NetCheck nc;
    checkConnectivity(nc);
    const char *pub = nc.publicIp[0] ? nc.publicIp : nullptr;

    if (nc.code < 0) {
      Serial.println("  -> associated but no internet");
      drawConnecting(ssid, "NO NET");
      logRow(wifiFile, wifiBuf, "wifi", mac, ssid, band, c.channel, c.rssi, "OPEN", 0,
             "no_internet", lip.c_str(), pub);
      beep(150, 150, 3);
    } else if (!nc.internet) {
      Serial.printf("  -> captive portal (HTTP %d)\n", nc.code);
      drawConnecting(ssid, "CAPTIVE");
      logRow(wifiFile, wifiBuf, "wifi", mac, ssid, band, c.channel, c.rssi, "OPEN", 0,
             "captive", lip.c_str(), pub);
      beep(150, 150, 3);           // 3 beeps = captive / no usable net
    } else {
      const char *why = nc.confirmed ? "internet" : "internet_unconfirmed";
      Serial.printf("  -> real internet (%s), public IP %s\n",
                    nc.confirmed ? "both probes" : "probe 2 unreachable",
                    nc.publicIp[0] ? nc.publicIp : "?");
      drawConnecting(ssid, nc.publicIp[0] ? nc.publicIp : "INTERNET");
      logRow(wifiFile, wifiBuf, "wifi", mac, ssid, band, c.channel, c.rssi, "OPEN", 0,
             why, lip.c_str(), pub);
      beep(150, 150, 2);           // 2 beeps = usable open network
    }
    waitPump(1200);                // long enough to read the IP off the screen
  } else {
    Serial.println("  connect failed");
    drawConnecting(ssid, "FAILED");
    logRow(wifiFile, wifiBuf, "wifi", mac, ssid, band, c.channel, c.rssi, "OPEN", 0, "connect_fail");
    beep(150, 150, 4);             // 4 beeps = couldn't associate
  }

  // Stop the background reconnect loop: erase the stored AP so the ESP32 does
  // not keep silently re-associating to this open SSID between scans.
  WiFi.disconnect(false, true);
  waitPump(200);
}

// Scan one band. Every network goes to the display lists and the histogram;
// what reaches the CSV is filtered by the dedup cache. Constant RAM.
static void wifiScanBand(wifi_band_mode_t band, const char *bandName,
                         uint32_t &lastCount, NetInfo *dispList, uint8_t &dispCount) {
  WiFi.setBandMode(band);
  feedGps();
  WiFi.scanNetworks(true, true, false, WIFI_MS_PER_CHAN);
  while (true) {
    pump();
    maybeDraw();
    if (WiFi.scanComplete() != WIFI_SCAN_RUNNING) break;
    delay(5);
  }
  int16_t n = WiFi.scanComplete();
  lastCount = (n > 0) ? (uint32_t)n : 0;

  OpenCand opens[MAX_OPENS_PER_SCAN];
  uint8_t nOpen = 0;

  for (int16_t i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i);
    int32_t rssi = WiFi.RSSI(i);
    int32_t chan = WiFi.channel(i);
    wifi_auth_mode_t auth = WiFi.encryptionType(i);
    uint8_t *bssid = WiFi.BSSID(i);
    if (!bssid) continue;
    uint8_t mac[6]; memcpy(mac, bssid, 6);

    netUpsert(dispList, dispCount, mac, ssid.c_str(), (int8_t)rssi, (int16_t)chan);
    if (auth == WIFI_AUTH_OPEN) netUpsert(listOpen, listOpenCount, mac, ssid.c_str(), (int8_t)rssi, (int16_t)chan);
    if (chan >= 1 && chan <= 200) chanCount[chan]++;
    if (foxHasTarget && macEq(mac, foxMac)) { foxRssi = (int8_t)rssi; foxSeenAt = millis(); }

    uint8_t cls = seenClassify(wifiSeen, WIFI_SEEN_MAX, mac, (int8_t)rssi);
    if (cls) {
      int hidden = (ssid.length() == 0) ? 1 : 0;
      logRow(wifiFile, wifiBuf, "wifi", String(macStr(mac)), ssid, bandName,
             (int)chan, (int)rssi, authStr(auth), hidden, cls == 1 ? "new" : "stronger");
    }

    // ssid.length() is required: a hidden AP scans with an empty SSID, and you
    // cannot associate to one by empty name - attempting it just burns the
    // whole connect timeout and logs a bogus connect_fail.
    if (auth == WIFI_AUTH_OPEN && ssid.length() && currentPage != PAGE_FOX &&
        nOpen < MAX_OPENS_PER_SCAN &&
        !alreadyTriedOpen(mac) && !isTriedSsid(ssid.c_str())) {
      OpenCand &oc = opens[nOpen++];
      strncpy(oc.ssid, ssid.c_str(), sizeof(oc.ssid) - 1);
      oc.ssid[sizeof(oc.ssid) - 1] = 0;
      memcpy(oc.mac, mac, 6);
      oc.channel = (int)chan; oc.rssi = (int)rssi;
      markTriedOpen(mac);
      addTriedSsid(ssid.c_str());          // one attempt per SSID name
    }
    pump();
  }
  WiFi.scanDelete();
  for (uint8_t i = 0; i < nOpen; i++) connectOpen(opens[i], bandName);
}

// ============================================================== BLE =========

class AdvCallback : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    BleHit h;
    uint8_t *n = dev.getAddress().getNative();
    for (uint8_t i = 0; i < 6; i++) h.mac[i] = n[i];
    h.rssi = (int8_t)dev.getRSSI();
    String name = dev.haveName() ? dev.getName() : String("");
    strncpy(h.name, name.c_str(), sizeof(h.name) - 1);
    h.name[sizeof(h.name) - 1] = 0;
    portENTER_CRITICAL(&bleMux);
    uint8_t next = (bleQHead + 1) % BLE_Q;
    if (next != bleQTail) { (BleHit &)bleQ[bleQHead] = h; bleQHead = next; }
    else bleDropped++;                // queue full - this advertisement is lost
    portEXIT_CRITICAL(&bleMux);
  }
};

static void bleScanCompleteCB(BLEScanResults results) { bleScanDone = true; }

// Log every BLE hit that comes off the queue. With duplicate filtering on
// (set in setup), NimBLE gives ~one hit per device per scan pass.
static bool drainBleHit() {
  BleHit h; bool got = false;
  portENTER_CRITICAL(&bleMux);
  if (bleQTail != bleQHead) { h = (BleHit &)bleQ[bleQTail]; bleQTail = (bleQTail + 1) % BLE_Q; got = true; }
  portEXIT_CRITICAL(&bleMux);
  if (!got) return false;
  bleUpsert(h.mac, h.name, h.rssi);
  uint8_t cls = seenClassify(bleSeen, BLE_SEEN_MAX, h.mac, h.rssi);
  if (cls)
    logRow(bleFile, bleBuf, "ble", String(macStr(h.mac)), String(h.name), "ble",
           -1, h.rssi, nullptr, -1, cls == 1 ? "new" : "stronger");
  bleThisScan++;
  return true;
}

static void bleScanPass() {
  if (!bleEnabled || !pBLEScan) { waitPump(200); return; }
  bleScanDone = false;
  bleThisScan = 0;
  bleQHead = 0;
  bleQTail = 0;
  if (!pBLEScan->start(BLE_SCAN_SECS, bleScanCompleteCB, false)) {
    Serial.println("BLE scan failed to start - skipping this pass");
    cntBle = 0;
    waitPump(200);
    return;
  }
  // Bounded wait: if the completion callback never fires (stack hiccup) this
  // would otherwise spin forever and take WiFi scanning down with it.
  const uint32_t deadline = millis() + BLE_SCAN_SECS * 1000 + 2000;
  while (!bleScanDone) {
    if ((int32_t)(millis() - deadline) >= 0) {
      Serial.println("BLE scan did not complete in time - stopping it");
      pBLEScan->stop();
      break;
    }
    pump();
    while (drainBleHit()) feedGps();
    maybeDraw();
    delay(5);
  }
  while (drainBleHit()) feedGps();
  pBLEScan->clearResults();
  cntBle = bleThisScan;
}

// ============================================================== SD setup ====

static int nextSessionId() {
  int id = 1;
  File f = SD.open("/session.txt", FILE_READ);
  if (f) { id = f.parseInt() + 1; f.close(); if (id < 1) id = 1; }
  File w = SD.open("/session.txt", FILE_WRITE);
  if (w) { w.print(id); w.close(); }
  return id;
}

static File openOne(const char *dir, const char *prefix, int id) {
  SD.mkdir(dir);
  char path[48];
  snprintf(path, sizeof(path), "%s/%s_%04d.csv", dir, prefix, id);
  bool fresh = !SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (f && fresh) { f.println(CSV_HEADER); f.flush(); }
  Serial.printf("log: %s (%s)\n", path, f ? "ok" : "FAILED");
  return f;
}

static void openLogs() {
  wifiFile = openOne("/wifi_logs", "wifi", sessionId);
  bleFile = openOne("/ble_logs", "ble", sessionId);
}

static void writeSessionMeta() {
  char path[48];
  snprintf(path, sizeof(path), "/session_%04d.json", sessionId);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;
  char ts[32]; nowTimestamp(ts, sizeof(ts));
  f.printf("{\"session\":%d,\"sw\":\"%s\",\"mac\":\"%s\",\"start_utc\":\"%s\","
           "\"bat_v\":%.2f,\"mode\":\"log_all\"}\n",
           sessionId, SW_VERSION, WiFi.macAddress().c_str(), ts, batVolts);
  f.close();
  Serial.printf("meta: %s\n", path);
}

static void setupSD() {
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!SD.begin(PIN_SD_CS, SPI)) {
    Serial.println("SD init FAILED - logging disabled");
    sdOk = false; return;
  }
  sdOk = true;
  sessionId = nextSessionId();
  Serial.printf("SD ok, session %d\n", sessionId);
  openLogs();
}

static void tryRemountSD() {
  if (sdOk || (int32_t)(millis() - sdRemountAt) < 0) return;
  sdRemountAt = millis() + SD_REMOUNT_MS;
  if (wifiFile) wifiFile.close();   // never tear the card down with handles open
  if (bleFile) bleFile.close();
  SD.end();
  if (SD.begin(PIN_SD_CS, SPI)) {
    sdOk = true;
    sessionId = nextSessionId();
    openLogs();
    writeSessionMeta();
    Serial.printf("SD remounted, session %d\n", sessionId);
  }
}

// ============================================================ serial cmds ===
// Lets tools/web pull CSVs off the card without ejecting it. Commands are
// newline terminated. Every response is framed between "--BEGIN <what>--" and
// "--END--" so the host can resync past the periodic scan chatter on this same
// port. A CAT runs to completion inside pump(), so nothing else prints into
// the middle of a file transfer.
//
//   HELP            list commands
//   STATUS          one line of device state, key=value
//   LIST            every CSV on the card, "path<tab>bytes"
//   CAT <path>      raw file contents
static const char *CMD_END = "--END--";

static void cmdCat(const char *path) {
  File f = SD.open(path, FILE_READ);
  if (!f) { Serial.printf("--BEGIN cat %s--\nERR not found\n%s\n", path, CMD_END); return; }
  Serial.printf("--BEGIN cat %s--\n", path);
  static uint8_t buf[512];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    Serial.write(buf, n);
    feedGps();                      // a big file takes a while; keep NMEA flowing
  }
  f.close();
  Serial.printf("\n%s\n", CMD_END);
}

static void cmdListDir(const char *dir) {
  File d = SD.open(dir);
  if (!d || !d.isDirectory()) { if (d) d.close(); return; }
  File f;
  while ((f = d.openNextFile())) {
    String n = f.name();
    if (!f.isDirectory())
      Serial.printf("%s\t%lu\n", n.startsWith("/") ? n.c_str() : (String(dir) + "/" + n).c_str(),
                    (unsigned long)f.size());
    f.close();
  }
  d.close();
}

static void cmdList() {
  Serial.println("--BEGIN list--");
  if (!sdOk) Serial.println("ERR no sd");
  else { cmdListDir("/wifi_logs"); cmdListDir("/ble_logs"); }
  Serial.println(CMD_END);
}

static void cmdStatus() {
  Serial.println("--BEGIN status--");
  Serial.printf("sw=%s\nsession=%d\nsd=%d\nsd_pct=%u\nrows=%lu\nbat_v=%.2f\n"
                "fix=%d\nsats=%d\nbledrop=%lu\nuptime_s=%lu\n",
                SW_VERSION, sessionId, sdOk ? 1 : 0, sdPct, (unsigned long)rowsLogged,
                batVolts, gpsFix() ? 1 : 0, gpsSats(), (unsigned long)bleDropped,
                (unsigned long)(millis() / 1000));
  Serial.println(CMD_END);
}

static void handleCmd(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;
  char *arg = strchr(line, ' ');
  if (arg) { *arg++ = 0; while (*arg == ' ') arg++; }
  if (!strcasecmp(line, "LIST")) cmdList();
  else if (!strcasecmp(line, "STATUS")) cmdStatus();
  else if (!strcasecmp(line, "CAT") && arg && *arg) cmdCat(arg);
  else if (!strcasecmp(line, "HELP")) {
    Serial.println("--BEGIN help--");
    Serial.println("HELP\nSTATUS\nLIST\nCAT <path>");
    Serial.println(CMD_END);
  } else {
    Serial.printf("--BEGIN error--\nERR unknown '%s'\n%s\n", line, CMD_END);
  }
}

static void serviceSerial() {
  static char buf[80];
  static uint8_t len = 0;
  static bool busy = false;
  if (busy) return;                 // cmdCat calls feedGps, never re-enter here
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = 0;
      busy = true;
      handleCmd(buf);
      busy = false;
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      len = 0;                      // overlong line, drop it
    }
  }
}

// ============================================================== setup =======

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT);
  buzzOff();
  pinMode(PIN_BUTTON, BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
  pinMode(BAT_VOLT_PIN, INPUT);
  pinMode(BAT_VOLT_PIN_EN, OUTPUT);
  digitalWrite(BAT_VOLT_PIN_EN, LOW);
  readBattery();        // before writeSessionMeta, so bat_v is real not 0.00

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  display.begin();
  display.setFont(u8g2_font_6x10_tf);
  display.clearBuffer();
  display.drawStr(0, 20, "Wardrive v3 boot...");
  display.sendBuffer();

  Serial1.setRxBufferSize(2048);
  Serial1.begin(BAUD_CANDIDATES[0], SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  baudSwitchedAt = millis();

  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1200) delay(10);

  setupSD();

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);         // don't save credentials to flash
  WiFi.setAutoReconnect(false);   // never auto-reconnect (kills the open-AP loop)
  WiFi.disconnect(false, true);   // erase any stored AP
  WiFi.setBandMode(WIFI_BAND_MODE_AUTO);
  Serial.printf("after WiFi: free heap %lu\n", (unsigned long)ESP.getFreeHeap());

  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  if (pBLEScan) {
    // duplicate filtering ON -> ~one hit per device per scan pass
    pBLEScan->setAdvertisedDeviceCallbacks(new AdvCallback(), false, true);
    pBLEScan->setActiveScan(true);
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
    bleEnabled = true;
  } else {
    Serial.println("BLE init failed (low heap) - BLE scanning disabled");
  }
  Serial.printf("after BLE: free heap %lu\n", (unsigned long)ESP.getFreeHeap());

  if (sdOk) writeSessionMeta();
  Serial.printf("Setup done. free heap %lu. Scanning.\n", (unsigned long)ESP.getFreeHeap());
}

// ============================================================== loop ========

void loop() {
  pump();
  maintainBaud();
  maybeSyncRtc();
  tryRemountSD();

  if (millis() - lastFlush >= LOG_FLUSH_MS) {
    lastFlush = millis();
    bufFlush(wifiFile, wifiBuf);
    bufFlush(bleFile, bleBuf);
  }

  if (currentPage == PAGE_FOX) { foxTick(); return; }

  memset(chanCount, 0, sizeof(chanCount));  // histogram = this cycle only

  scanTag = "[2.4GHz]";
  maybeDraw();
  wifiScanBand(WIFI_BAND_MODE_2G_ONLY, "2.4", cnt24, list24, list24Count);
  if (currentPage == PAGE_FOX) return;

  pump();
  scanTag = "[5GHz]";
  maybeDraw();
  wifiScanBand(WIFI_BAND_MODE_5G_ONLY, "5", cnt5, list5, list5Count);
  if (currentPage == PAGE_FOX) return;

  pump();
  scanTag = "[BLE]";
  maybeDraw();
  bleScanPass();

  static uint32_t cycle = 0;
  Serial.printf("cycle %lu: last2.4=%lu 5G=%lu BLE=%lu rows=%lu sats=%d fix=%d sd=%u%% heap=%luk\n",
                (unsigned long)++cycle, (unsigned long)cnt24, (unsigned long)cnt5,
                (unsigned long)cntBle, (unsigned long)rowsLogged, gpsSats(),
                gpsFix() ? 1 : 0, sdPct, (unsigned long)(ESP.getFreeHeap() / 1024));
}
