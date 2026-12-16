/*
  BCMCH Tremor v3 (battery build) – Waveshare ESP32-S3-Touch-AMOLED-2.06

  Features
   - Logo / title / date-time on AMOLED; screen off after 10 s, touch or BOOT wakes it for 10 s
   - QMI8658 IMU read through its FIFO (falls back to polling if the FIFO self-test fails)
   - BLE streaming of binary packets to the web dashboard (Web Bluetooth)
   - SD card CSV logging, started/stopped with the BOOT button (works without BLE)
   - Clock set by the dashboard at pairing and stored in the PCF85063 RTC

  Power saving (v3)
   - Bluetooth advertises only for 60 s after power-up, a BOOT press, or a disconnect (screen shows a countdown)
   - Slow Bluetooth connection interval while connected but not streaming
   - Panel put to real sleep when the screen times out; brightness lowered
   - Deep sleep when not connected, not recording and the pairing window has closed; BOOT wakes it
   - Connected but idle for CONNECTED_IDLE_MS -> disconnect and deep sleep (set 0 to disable)
   - IMU self-test result cached in flash, so waking is fast; SD card unmounted after each recording

  BOOT button:  deep sleep            = wake and open a 60 s pairing window (this press does nothing else)
                screen off            = wake screen (and reopen pairing window if not connected)
                screen on, short      = start / stop SD recording
                hold 1 s              = stop SD recording

  Libraries: GFX Library for Arduino (>=1.6.0), NimBLE-Arduino (2.x). SD_MMC ships with the ESP32 core.
  Board: ESP32S3 Dev Module, ESP32 core 3.x, USB CDC On Boot: Enabled, PSRAM: Disabled (unused, saves power), Flash 32MB.
  SD card: FAT32, 32 GB or smaller.

  v3.1 changes: gyro range +/-2048 dps (no clipping); Rest/Posture/Action task written to the SD "task" column in Clinic
  and Home mode and reported to the dashboard (TASK characteristic); date/time also shown on the screen in Home mode.

  BLE  Service B3C10000-7A21-4E6F-9D3A-0B5C1E7A9F01
    DATA B3C10001-... (Notify)   packet, little endian, 8 + n*12 bytes (n = (len-8)/12, max 16)
         uint32 c0      index of the first sample (counts from IMU start; a jump = lost samples)
         uint32 t_us    micros() at the LAST sample of the packet (wraps every 71 min)
         n * int16 ax ay az gx gy gz   raw: accel +/-4 g (8192 LSB/g), gyro +/-2048 dps (16 LSB/dps, see GYRO_LSB_PER_DPS)
    CTRL B3C10002-... (Write)
         0x01 + uint32 sec + uint16 ms : set clock (LOCAL time as seconds since 1970 + milliseconds)
         0x02 start BLE stream   0x03 stop BLE stream   0x04 disconnect and deep sleep (BOOT wakes it)
         0x09 + task (0 end, 1 rest, 2 posture, 3 action) [+ 1 = silent]: clinic task button (ignored during a Home test)
    TASK B3C10004-... (Notify)  6 bytes: uint8 task, uint32 sample index of the change, uint8 kind (0 change, 1 = task at stream start)
    INFO B3C10005-... (Read)    2 bytes: protocol version (3), gyro LSB per dps
*/
#include <Arduino.h>
#include <Wire.h>
#include <sys/time.h>
#include <time.h>
#include <SD_MMC.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include "driver/rtc_io.h"
#include "Tremora.h"
#include "esp_mac.h"
#define ENABLE_AUDIO 1                     // 1 = speaker beeps/voice prompts (needs the ESP_I2S library of Arduino-ESP32 3.x); 0 = silent
#if ENABLE_AUDIO
#include "ESP_I2S.h"
I2SClass i2s;
#endif
#if __has_include("prompts.h")             // voice clips, made by make_prompts.py (optional)
#include "prompts.h"
#define HAVE_PROMPTS 1
#endif
RTC_DATA_ATTR char uhid[24] = "";
RTC_DATA_ATTR time_t uhidSet = 0;   // when the UHID was set; it is cleared after 12 h so it cannot be carried to the next patient   // patient UHID set by the dashboard (kept through deep sleep, cleared on power loss)
volatile int battPct = -1; volatile uint8_t battFlags = 0; int battMv = 0;   // flags: 1 battery present, 2 charging, 4 USB power
NimBLECharacteristic *battChr = nullptr;
#define BATT_UUID "b3c10003-7a21-4e6f-9d3a-0b5c1e7a9f01"   // BLE: [percent (255 = none), flags]
volatile uint8_t audioVol = 60;               // speaker volume 0-100 (set from the dashboard, kept in flash)
struct Tone { int16_t hz, ms; int8_t clip; };  // sound request: a beep (hz, ms) or a voice clip (clip >= 0)
QueueHandle_t toneQ = nullptr;
// ---- Home / Clinic mode (Home = patient-guided test with the BOOT button) ----
volatile uint8_t curTask = 0;                 // 0 none, 1 rest, 2 outstretched ("posture"), 3 action: written to the SD "task" column
const char *const TASK_NAMES[4] = { "", "rest", "posture", "action" };
uint8_t homeMode = 0;                         // 0 = Clinic, 1 = Home (kept in flash, set from the dashboard)
volatile bool modeSave = false;
RTC_DATA_ATTR uint8_t homeStage = 0;          // 0 = baseline test not done, 1 = waiting for the medicine, 2 = after the dose
RTC_DATA_ATTR time_t doseQ[4]; RTC_DATA_ATTR uint8_t doseN = 0;   // dose times waiting to be written into the next CSV
bool hActive = false; uint8_t hTask = 0, hPhase = 0; uint32_t hUntil = 0, hStart = 0;   // test in progress (phase 0 = get ready, 1 = hold)
#define HOME_INTERVAL_S 900                   // Home mode: a guided test every 15 minutes after the dose ...
#define HOME_SLOTS 24                         // ... for 6 hours
RTC_DATA_ATTR time_t doseAt = 0, nextDue = 0; RTC_DATA_ATTR uint8_t slotN = 0;   // slotN = number of the next scheduled test (0 = no schedule)
RTC_DATA_ATTR time_t skipQ[8]; RTC_DATA_ATTR uint8_t skipN = 0;                  // scheduled tests the patient did not answer
uint8_t alertState = 0; uint32_t alertAt = 0; bool timerWake = false;            // alertState: 0 none, 1 first beep sounded, 2 reminder sounded
char devName[16] = "BCMCH-Tremor";   // becomes BCMCH-XXXXXX (last 3 bytes of the chip MAC) so each module is unique

// ---------- Pins (Waveshare ESP32-S3-Touch-AMOLED-2.06) ----------
#define LCD_CS 12
#define LCD_SCLK 11
#define LCD_SDIO0 4
#define LCD_SDIO1 5
#define LCD_SDIO2 6
#define LCD_SDIO3 7
#define LCD_RESET 8
#define LCD_W 410
#define LCD_H 502
#define IIC_SDA 15
#define IIC_SCL 14
#define BTN_BOOT 0
#define TP_INT 38
#define TP_RST 9
#define SD_CLK 2
#define SD_CMD 1
#define SD_D0 3
#define SD_CS_D3 17

#define SCREEN_ON_MS 10000
// Gyro full scale. QMI8658 gFS code: 5 = +/-512, 6 = +/-1024, 7 = +/-2048 dps. LSB per dps = 32768 / full scale.
// If you change these two, nothing else needs editing: the dashboard reads the scale from the INFO characteristic.
#define GYRO_FS_CODE 7
#define GYRO_LSB_PER_DPS 16.0
// ---- Battery settings ----
#define SCREEN_BRIGHTNESS 120                // 0-255 (was 200)
#define USE_PANEL_SLEEP 1                    // 1 = send sleep/wake commands to the panel; set 0 if the screen ever fails to wake
#define PAIR_WINDOW_MS 60000UL               // Bluetooth advertising window
#define CONNECTED_IDLE_MS (15UL * 60000UL)   // connected but idle this long -> disconnect + deep sleep (0 = never)
#define IMU_TEST_ID 1                        // bump to force the IMU FIFO self-test to run again
#define FIFO_PERIOD_MS 60
#define FIFO_CFG 0x0A            // stream mode, 64-sample FIFO
// CTRL5 low-pass filters (accel + gyro): 0x77 = ON, mode 3 = 13.37% of ODR = about 30 Hz at 222 Hz. 0x00 = filters OFF.
// Tremor is 3-12 Hz, so 30 Hz keeps it intact and removes aliasing from vibration above Nyquist (111 Hz).
#define IMU_CTRL5 0x77
#define CHUNK_MAX 16
#define SAMPLE_BYTES 12
#define HDR 8
#define RTC_ADDR 0x51

struct TaskEvt { uint8_t task; uint8_t kind; uint32_t idx; };   // task change sent to the dashboard
const char *const TASK_LABEL[4] = { "", "REST", "POSTURE", "ACTION" };
struct Pkt { uint16_t len; uint8_t d[HDR + CHUNK_MAX * SAMPLE_BYTES]; };
struct Chunk { uint32_t c0, tLast; uint64_t t64; float p; uint8_t k; uint8_t task; uint8_t raw[CHUNK_MAX * SAMPLE_BYTES]; };

Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *gfx = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_W, LCD_H, 22, 0, 0, 0);

#define SVC_UUID  "b3c10000-7a21-4e6f-9d3a-0b5c1e7a9f01"
#define DATA_UUID "b3c10001-7a21-4e6f-9d3a-0b5c1e7a9f01"
#define CTRL_UUID "b3c10002-7a21-4e6f-9d3a-0b5c1e7a9f01"
#define TASK_UUID "b3c10004-7a21-4e6f-9d3a-0b5c1e7a9f01"
#define INFO_UUID "b3c10005-7a21-4e6f-9d3a-0b5c1e7a9f01"

NimBLECharacteristic *dataChr;
QueueHandle_t bleQ, sdQ, taskQ = nullptr;
NimBLECharacteristic *taskChr = nullptr;
SemaphoreHandle_t i2cMtx;
uint8_t imuAddr = 0x6B;
bool imuOk = false, fifoMode = true;
int8_t cachedMode = -1;              // cached self-test result: -1 none, 0 polling, 1 FIFO
volatile bool connected = false, bleStream = false, sdRec = false, timeSynced = false, wakeReq = false;
volatile bool sdCmdStart = false, sdCmdStop = false, sdMsgNew = false, touchFlag = false;
volatile uint8_t spp = 1;
volatile uint32_t sdDropped = 0;
char sdMsg[32] = "";
uint32_t sampleCnt = 0;
void queueTask(uint8_t kind) {                // tell the dashboard (only while it is streaming)
  if (!taskQ || !bleStream) return;
  TaskEvt e; e.task = curTask; e.kind = kind; e.idx = sampleCnt;   // idx is within one BLE packet (about 60 ms) of the change
  xQueueSend(taskQ, &e, 0);
}
void setTask(uint8_t t) { if (t == curTask) return; curTask = t; queueTask(0); }
float pEst = 4500.0f;                 // estimated sample period in microseconds
bool timingHave = false;
uint32_t tmLastT = 0, tmLastEnd = 0;
uint64_t t64Acc = 0;                  // micros() unwrapped to 64 bits

// ---------- I2C (shared bus, protected by a mutex) ----------
struct I2CLock { I2CLock() { xSemaphoreTake(i2cMtx, portMAX_DELAY); } ~I2CLock() { xSemaphoreGive(i2cMtx); } };
bool i2cWrite(uint8_t a, uint8_t r, const uint8_t *b, size_t n) {
  I2CLock l; Wire.beginTransmission(a); Wire.write(r); Wire.write(b, n);
  return Wire.endTransmission() == 0;
}
bool i2cRead(uint8_t a, uint8_t r, uint8_t *b, size_t n) {
  I2CLock l; Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)a, (size_t)n, true) != n) return false;
  for (size_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
bool imuWrite(uint8_t r, uint8_t v) { return i2cWrite(imuAddr, r, &v, 1); }
bool imuRead(uint8_t r, uint8_t *b, size_t n) { return i2cRead(imuAddr, r, b, n); }

// ---------- RTC (PCF85063, stores LOCAL time) ----------
uint8_t bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }
uint8_t unbcd(uint8_t b) { return (b >> 4) * 10 + (b & 15); }
void rtcSet(time_t e) {
  struct tm t; gmtime_r(&e, &t);
  uint8_t b[7] = { bcd(t.tm_sec) & 0x7F, bcd(t.tm_min), bcd(t.tm_hour), bcd(t.tm_mday), (uint8_t)t.tm_wday, bcd(t.tm_mon + 1), bcd(t.tm_year - 100) };
  i2cWrite(RTC_ADDR, 0x04, b, 7);
}
bool rtcGet(time_t &e) {
  uint8_t b[7];
  if (!i2cRead(RTC_ADDR, 0x04, b, 7) || (b[0] & 0x80)) return false;   // bit7 = oscillator stopped / time invalid
  struct tm t = {};
  t.tm_sec = unbcd(b[0] & 0x7F); t.tm_min = unbcd(b[1] & 0x7F); t.tm_hour = unbcd(b[2] & 0x3F);
  t.tm_mday = unbcd(b[3] & 0x3F); t.tm_mon = unbcd(b[5] & 0x1F) - 1; t.tm_year = unbcd(b[6]) + 100;
  if (t.tm_year < 125) return false;
  e = mktime(&t);                                                       // TZ is UTC, so no offset applied
  return true;
}

// ---------- IMU (QMI8658) ----------
bool imuCmd(uint8_t cmd) {                      // CTRL9 command handshake
  imuWrite(0x0A, cmd);
  for (int i = 0; i < 50; i++) {
    uint8_t s;
    if (imuRead(0x2D, &s, 1) && (s & 0x80)) { imuWrite(0x0A, 0x00); return true; }
    vTaskDelay(2);
  }
  return false;
}
int fifoReadAll(uint8_t *out, int maxS) {       // returns number of samples, <0 on error
  if (!imuCmd(0x05)) return -1;                 // request FIFO data
  uint8_t cnt, st;
  if (!imuRead(0x15, &cnt, 1) || !imuRead(0x16, &st, 1)) return -1;
  int s = ((((st & 3) << 8) | cnt) * 2) / SAMPLE_BYTES;   // count is in 16-bit words
  if (s > maxS) s = maxS;
  if (s > 0 && !imuRead(0x17, out, s * SAMPLE_BYTES)) s = -1;
  imuWrite(0x14, FIFO_CFG);                     // leave FIFO read mode
  return s;
}
void imuEnable() {
  imuWrite(0x08, 0x00);
  if (fifoMode) { imuWrite(0x14, FIFO_CFG); imuCmd(0x04); }   // configure + reset FIFO
  imuWrite(0x08, 0x03);                         // accel + gyro on
  timingHave = false; pEst = 4500.0f;
}
void imuDisable() { imuWrite(0x08, 0x00); imuWrite(0x14, 0x00); }
bool imuInit() {
  uint8_t id = 0;
  for (uint8_t a : {0x6B, 0x6A}) { imuAddr = a; if (imuRead(0x00, &id, 1) && id == 0x05) break; id = 0; }
  if (id != 0x05) return false;
  imuWrite(0x60, 0xB0); delay(30);              // soft reset
  imuWrite(0x02, 0x40);                         // address auto-increment, little endian
  imuWrite(0x03, (0x01 << 4) | 0x05);           // accel +/-4 g, 250 Hz setting (about 222 Hz real)
  imuWrite(0x04, (GYRO_FS_CODE << 4) | 0x05);   // gyro +/-2048 dps, same output rate as before
  imuWrite(0x06, IMU_CTRL5);                    // on-chip low-pass filters (anti-aliasing)
  if (cachedMode >= 0) { fifoMode = (cachedMode == 1); Serial.printf("IMU %s (cached self-test)\n", fifoMode ? "FIFO mode" : "polling mode"); return true; }
  // FIFO self-test: only use FIFO if it returns plausible, non-repeating data
  static uint8_t tb[64 * SAMPLE_BYTES];
  fifoMode = true; imuEnable(); delay(250);
  int k = fifoReadAll(tb, 64);
  bool ok = k >= 8;
  for (int i = 0; ok && i < k; i++) {
    int16_t a[3]; memcpy(a, tb + i * SAMPLE_BYTES, 6);
    int64_t m = (int64_t)a[0] * a[0] + (int64_t)a[1] * a[1] + (int64_t)a[2] * a[2];
    if (m < 3000LL * 3000 || m > 17000LL * 17000) ok = false;   // 0.37 g .. 2 g
  }
  if (ok && k > 9 && !memcmp(tb, tb + 9 * SAMPLE_BYTES, SAMPLE_BYTES)) ok = false;
  if (ok) {                                      // a second read 120 ms later must hold only ~27 new samples
    delay(120);
    int k2 = fifoReadAll(tb, 64);
    Serial.printf("FIFO 2nd read: %d samples (expect about 27)\n", k2);
    if (k2 < 15 || k2 > 45) ok = false;
  }
  // Rate check: the FIFO must deliver as many samples as the polled data-ready rate (no samples lost per read)
  float rPoll = 0, rFifo = 0;
  if (ok) {
    uint8_t st, r[12]; int cnt = 0;
    fifoMode = false; imuEnable(); vTaskDelay(pdMS_TO_TICKS(150));
    uint32_t t0 = micros();
    while (micros() - t0 < 1500000UL) { if (imuRead(0x2E, &st, 1) && (st & 3) && imuRead(0x35, r, 12)) cnt++; vTaskDelay(1); }
    rPoll = cnt * 1e6f / (float)(micros() - t0);
    fifoMode = true; imuEnable(); vTaskDelay(pdMS_TO_TICKS(150)); imuCmd(0x04);
    int total = 0; t0 = micros();
    for (int i = 0; i < 25; i++) { vTaskDelay(pdMS_TO_TICKS(FIFO_PERIOD_MS)); int kk = fifoReadAll(tb, 64); if (kk > 0) total += kk; }
    rFifo = total * 1e6f / (float)(micros() - t0);
    if (rPoll > 150 && rPoll < 300 && rFifo < 0.985f * rPoll) ok = false;   // FIFO loses samples -> use polling
  }
  Serial.printf("Rate check: polled %.1f Hz, FIFO %.1f Hz\n", rPoll, rFifo);
  fifoMode = ok;
  imuDisable();
  Serial.printf("IMU %s (self-test samples: %d)\n", fifoMode ? "FIFO mode" : "polling fallback", k);
  return true;
}

void emitChunk(const uint8_t *raw, int k, uint32_t tLast) {
  Chunk c; c.c0 = sampleCnt; c.tLast = tLast; c.k = k; c.task = curTask;
  if (!timingHave) t64Acc = tLast; else t64Acc += (int32_t)(tLast - tmLastT);
  c.t64 = t64Acc;
  if (timingHave) {
    uint32_t dt = tLast - tmLastT, dc = (sampleCnt + k) - tmLastEnd;
    if (dc > 0 && dt > 0) { float q = (float)dt / dc; if (q > 3000 && q < 6000) pEst = 0.95f * pEst + 0.05f * q; }
  }
  tmLastT = tLast; tmLastEnd = sampleCnt + k; timingHave = true;
  c.p = pEst; memcpy(c.raw, raw, k * SAMPLE_BYTES);
  if (sdRec && xQueueSend(sdQ, &c, 0) != pdTRUE) sdDropped++;
  if (bleStream) {
    for (int off = 0; off < k;) {
      int n = min((int)spp, k - off);
      Pkt q; uint32_t c0 = sampleCnt + off, t = tLast - (uint32_t)((k - off - n) * pEst);
      memcpy(q.d, &c0, 4); memcpy(q.d + 4, &t, 4); memcpy(q.d + HDR, raw + off * SAMPLE_BYTES, n * SAMPLE_BYTES);
      q.len = HDR + n * SAMPLE_BYTES;
      xQueueSend(bleQ, &q, 0);                  // full queue = dropped packet, visible as a counter gap
      off += n;
    }
  }
  sampleCnt += k;
}

void imuTask(void *) {
  static uint8_t fb[64 * SAMPLE_BYTES];
  uint8_t pb[CHUNK_MAX * SAMPLE_BYTES], st, r[12];
  int pn = 0; bool on = false;
  for (;;) {
    bool want = imuOk && (bleStream || sdRec);
    if (!want) { if (on) { imuDisable(); on = false; } vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    if (!on) { imuEnable(); on = true; sampleCnt = 0; pn = 0; vTaskDelay(pdMS_TO_TICKS(500)); if (fifoMode) imuCmd(0x04); continue; }   // discard start-up transient
    if (fifoMode) {
      vTaskDelay(pdMS_TO_TICKS(FIFO_PERIOD_MS));
      int k = fifoReadAll(fb, 64); uint32_t tr = micros();
      if (k <= 0) continue;
      static uint8_t lastFirst[12]; static int bad = 0;      // repeated or oversized reads = FIFO not behaving
      bool dup = !memcmp(fb, lastFirst, 12); memcpy(lastFirst, fb, 12);
      bad = (dup || k > 40) ? bad + 1 : 0;
      if (bad >= 3) { Serial.println("FIFO misbehaving -> polling fallback"); imuDisable(); fifoMode = false; imuEnable(); bad = 0; pn = 0; continue; }
      for (int off = 0; off < k; off += CHUNK_MAX) {
        int n = min(CHUNK_MAX, k - off);
        emitChunk(fb + off * SAMPLE_BYTES, n, tr - (uint32_t)((k - off - n) * pEst));
      }
    } else {
      if (!imuRead(0x2E, &st, 1) || !(st & 0x03)) { vTaskDelay(1); continue; }
      uint32_t t = micros();
      if (!imuRead(0x35, r, 12)) continue;
      memcpy(pb + pn * SAMPLE_BYTES, r, 12);
      if (++pn >= CHUNK_MAX) { emitChunk(pb, pn, t); pn = 0; }
    }
  }
}

void sendTask(void *) {
  Pkt p;
  for (;;) {
    if (xQueueReceive(bleQ, &p, bleStream ? pdMS_TO_TICKS(50) : portMAX_DELAY) == pdTRUE && connected && bleStream) {
      for (int tries = 0; tries < 30 && !dataChr->notify(p.d, p.len); tries++) vTaskDelay(1);
    }
    TaskEvt e;
    while (taskQ && xQueueReceive(taskQ, &e, 0) == pdTRUE) {
      if (!connected || !bleStream || !taskChr) continue;
      uint8_t b[6]; b[0] = e.task; memcpy(b + 1, &e.idx, 4); b[5] = e.kind;
      for (int tries = 0; tries < 30 && !taskChr->notify(b, 6); tries++) vTaskDelay(1);
    }
  }
}

// ---------- SD logging ----------
File sdFile; bool sdMounted = false, sdFirst = true, sdWallOk = false;
char wbuf[4608]; size_t wlen = 0;
uint32_t sdC0, sdNext; uint64_t sdT64Ref; double sdAcc, sdP; int64_t sdWall0;
const char *sdErr = "No SD card";
void setMsg(const char *m) { strlcpy(sdMsg, m, sizeof sdMsg); sdMsgNew = true; }

void sdFail() {
  sdRec = false;
  if (sdFile) sdFile.close();
  SD_MMC.end(); sdMounted = false; wlen = 0;
  setMsg("SD write error");
}
void sdFlushBuf() {
  if (!sdFile || !wlen) return;
  size_t n = wlen; wlen = 0;
  if (sdFile.write((const uint8_t *)wbuf, n) != n) sdFail();
}
bool sdOpen() {
  for (int attempt = 0; attempt < 2; attempt++) {
    if (!sdMounted) {
      pinMode(SD_CS_D3, OUTPUT); digitalWrite(SD_CS_D3, HIGH);   // DAT3 high for 1-bit mode
      SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0);
      if (!SD_MMC.begin("/sdcard", true, false, 20000) || SD_MMC.cardType() == CARD_NONE) { SD_MMC.end(); sdErr = "No SD card"; return false; }
      sdMounted = true;
    }
    makeDevName();
    char name[72], pre[28] = "";
    if (uhid[0]) snprintf(pre, sizeof pre, "%s_", uhid);
    if (timeSynced) {
      struct timeval tv; gettimeofday(&tv, nullptr); time_t t = tv.tv_sec; struct tm ti; gmtime_r(&t, &ti);
      char ts[24]; strftime(ts, sizeof ts, "%Y%m%d_%H%M%S", &ti); snprintf(name, sizeof name, "/%s%s_%s.csv", pre, devName, ts);
    } else {
      for (int i = 1; i < 1000; i++) { snprintf(name, sizeof name, "/%s%s_%03d.csv", pre, devName, i); if (!SD_MMC.exists(name)) break; }
    }
    sdFile = SD_MMC.open(name, FILE_WRITE);
    if (sdFile) {
      for (uint8_t i = 0; i < doseN; i++) { struct tm ti; gmtime_r(&doseQ[i], &ti); char b[32]; strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S", &ti); sdFile.printf("# dose,%s\n", b); }
      doseN = 0;                                   // dose times pressed on the module are stored in the next file
      for (uint8_t i = 0; i < skipN; i++) { struct tm ti; gmtime_r(&skipQ[i], &ti); char b[32]; strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S", &ti); sdFile.printf("# skipped,%s\n", b); }
      skipN = 0;                                   // scheduled tests that were not answered are listed in the next file
      sdFile.print("sample,time_s,datetime_local,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,task\n");
      Serial.printf("SD file %s\n", name);
      return true;
    }
    SD_MMC.end(); sdMounted = false; sdErr = "SD file error";   // stale mount (card swapped/removed): remount once and retry
  }
  return false;
}
// Row times come from a small software PLL: spacing stays even (it follows a slowly adapting sample period)
// while the running time is steered back to the device clock, so it never jumps, goes backwards or wraps.
void sdRows(const Chunk &c) {
  if (!sdFile) return;
  if (sdFirst) {
    sdFirst = false; sdC0 = c.c0; sdNext = c.c0;
    sdP = c.p; sdT64Ref = c.t64 - (uint64_t)((c.k - 1) * c.p); sdAcc = -sdP;
    struct timeval tv; gettimeofday(&tv, nullptr);
    sdWallOk = timeSynced;
    sdWall0 = (int64_t)tv.tv_sec * 1000000 + tv.tv_usec - (int64_t)(uint32_t)(micros() - (uint32_t)sdT64Ref);
  }
  if ((int32_t)(c.c0 - sdNext) > 0) sdAcc += (double)(c.c0 - sdNext) * sdP;   // chunks dropped in the queue: keep time moving
  sdNext = c.c0 + c.k;
  double meas = (double)(int64_t)(c.t64 - sdT64Ref);        // device time of this chunk's last sample
  double e = meas - (sdAcc + c.k * sdP);                    // phase error in microseconds
  sdP += 0.002 * e / c.k; sdP = constrain(sdP, 3500.0, 6000.0);
  double step = sdP + 0.1 * e / c.k;
  static int64_t cacheSec = -1; static char cacheStr[24] = "";
  for (int i = 0; i < c.k && sdFile; i++) {
    int16_t v[6]; memcpy(v, c.raw + i * SAMPLE_BYTES, 12);
    sdAcc += step;
    char dt[32] = "";
    if (sdWallOk) {
      int64_t wall = sdWall0 + (int64_t)sdAcc, sec = wall / 1000000;
      if (sec != cacheSec) { time_t tt = (time_t)sec; struct tm ti; gmtime_r(&tt, &ti); strftime(cacheStr, sizeof cacheStr, "%Y-%m-%dT%H:%M:%S", &ti); cacheSec = sec; }
      snprintf(dt, sizeof dt, "%s.%03d", cacheStr, (int)((wall / 1000) % 1000));
    }
    if (wlen > sizeof(wbuf) - 160) sdFlushBuf();
    wlen += snprintf(wbuf + wlen, sizeof(wbuf) - wlen, "%lu,%.5f,%s,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%s\n",
                     (unsigned long)(c.c0 + i - sdC0), sdAcc / 1e6, dt,
                     v[0] / 8192.0, v[1] / 8192.0, v[2] / 8192.0, v[3] / GYRO_LSB_PER_DPS, v[4] / GYRO_LSB_PER_DPS, v[5] / GYRO_LSB_PER_DPS, TASK_NAMES[c.task & 3]);
  }
}
void sdTask(void *) {
  Chunk c; uint32_t lastFlush = 0;
  for (;;) {
    if (sdCmdStart) {
      sdCmdStart = false;
      if (!sdRec) {
        if (sdOpen()) { sdFirst = true; wlen = 0; sdDropped = 0; xQueueReset(sdQ); sdRec = true; lastFlush = millis(); setMsg("SD recording started"); }
        else setMsg(sdErr);
      }
    }
    if (sdCmdStop) {
      sdCmdStop = false;
      if (sdRec && sdFile) {
        sdRec = false;
        while (xQueueReceive(sdQ, &c, 0) == pdTRUE) sdRows(c);
        sdFlushBuf();
        if (sdFile) { sdFile.flush(); sdFile.close(); setMsg(sdDropped ? "SD saved (gaps)" : "SD saved"); SD_MMC.end(); sdMounted = false; }
      }
    }
    if (sdFile && xQueueReceive(sdQ, &c, pdMS_TO_TICKS(50)) == pdTRUE) sdRows(c);
    else if (!sdFile) vTaskDelay(pdMS_TO_TICKS(50));
    if (sdFile && sdRec && millis() - lastFlush > 2000) { sdFlushBuf(); if (sdFile) sdFile.flush(); lastFlush = millis(); }
  }
}

// ---------- Power / pairing state ----------
volatile uint16_t connH = 0xFFFF;
volatile uint8_t paramReq = 0;                  // 1 = fast connection interval, 2 = slow
volatile bool advReq = false, sleepReq = false, idleDrop = false;
volatile uint32_t lastActive = 0, idleParamsAt = 0, touchIrq = 0;
bool advOn = false, paramsIdle = false, screenOn = true;
uint32_t advUntil = 0, offAt = 0, screenOnMs = 0;

void openWindow() {                             // start advertising for PAIR_WINDOW_MS
  if (connected) return;
  NimBLEDevice::getAdvertising()->start();
  advOn = true; advUntil = millis() + PAIR_WINDOW_MS;
}
void connParams(bool fast) {
  NimBLEServer *s = NimBLEDevice::getServer();
  if (!s || !connected || connH == 0xFFFF) return;
  if (fast) s->updateConnParams(connH, 24, 40, 0, 400);     // 30-50 ms while streaming
  else s->updateConnParams(connH, 160, 200, 0, 600);        // 200-250 ms while connected but idle
  paramsIdle = !fast;
}

// ---------- BLE ----------
class SrvCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &ci) override {
    connected = true; connH = ci.getConnHandle(); wakeReq = true;
    lastActive = millis(); idleParamsAt = millis() + 15000; paramsIdle = false; paramReq = 1;
  }
  void onDisconnect(NimBLEServer *s, NimBLEConnInfo &ci, int reason) override {
    connected = false; bleStream = false; connH = 0xFFFF; wakeReq = true;
    if (!hActive) curTask = 0;                  // a clinic task does not outlive the connection
    Serial.printf("[ble] disconnected, reason %d (520 = link timeout, 531 = closed by the phone/PC), up %lus\n", reason, (unsigned long)(millis() / 1000));
    if (!idleDrop) advReq = true;               // normal disconnect: reopen the pairing window
    idleDrop = false;
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo &ci) override {
    spp = constrain((int)((mtu - 3 - HDR) / SAMPLE_BYTES), 1, CHUNK_MAX);
  }
};
class CtrlCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &ci) override {
    NimBLEAttValue v = c->getValue(); const uint8_t *d = v.data();
    if (v.length() < 1) return;
    lastActive = millis();
    if (d[0] == 0x01 && v.length() >= 7) {
      uint32_t s; uint16_t ms; memcpy(&s, d + 1, 4); memcpy(&ms, d + 5, 2);
      struct timeval tv = { (time_t)s, (suseconds_t)ms * 1000 };
      settimeofday(&tv, nullptr);
      rtcSet((time_t)s);
      timeSynced = true;
    } else if (d[0] == 0x02) { if (taskQ) xQueueReset(taskQ); bleStream = true; paramReq = 1; queueTask(1); }   // kind 1 = task already running at stream start
    else if (d[0] == 0x03) { bleStream = false; paramReq = 2; if (taskQ) xQueueReset(taskQ); if (!hActive) curTask = 0; }
    else if (d[0] == 0x05) {            // set patient UHID: 0x05 + ASCII (letters, digits, -), empty = clear
      char b[24]; size_t n = 0;
      for (size_t i = 1; i < v.length() && n < 20; i++) if (isalnum(d[i]) || d[i] == '-') b[n++] = (char)d[i];
      b[n] = 0; memcpy(uhid, b, n + 1); uhidSet = time(nullptr);
    }
    else if (d[0] == 0x06 && v.length() > 1) { homeMode = d[1] ? 1 : 0; homeReset(); modeSave = true; }   // pairing starts a fresh Home session   // 0 = Clinic, 1 = Home
    else if (d[0] == 0x07 && v.length() > 1) { audioVol = d[1] > 100 ? 100 : d[1]; modeSave = true; }   // volume
    else if (d[0] == 0x08) playTone(880, 300);                                                          // test sound
    else if (d[0] == 0x09 && v.length() > 1) {                     // clinic mode: the dashboard task button was pressed
      if (hActive) return;                                         // a Home guided test controls the task itself
      uint8_t t = d[1] <= 3 ? d[1] : 0; bool quiet = v.length() > 2 && d[2];
      setTask(t);                                                  // written to the SD "task" column and reported back to the dashboard
      if (!quiet) { if (t) { playTone(880, 300); playPrompt(1 + t); } else { playTone(660, 400); playPrompt(5); } }   // rest / outstretched / action / end
    }
    else if (d[0] == 0x04) sleepReq = true;
  }
};

// ---------- Display ----------
const uint16_t BLACK = 0x0000, WHITE = 0xFFFF, RED = 0xE125, GREY = 0x8C71, GREEN = 0x07E0;
String lastDate, lastTime, lastStatus, lastMsg, lastSub, lastUhid, lastBattTxt, lastHome, lastTop;
uint16_t lastBg = 0;
const uint16_t BLUE = 0x041F, LTGREY = 0xC618, DKGREY = 0x2104;

void IRAM_ATTR touchISR() { touchFlag = true; touchIrq = touchIrq + 1; }

void panelOn() {                                // leave panel sleep (brightness is restored after drawing)
#if USE_PANEL_SLEEP
  bus->sendCommand(0x11); delay(120); bus->sendCommand(0x29);
#endif
}
void panelOff() {
  gfx->setBrightness(0);
#if USE_PANEL_SLEEP
  bus->sendCommand(0x28); bus->sendCommand(0x10);
#endif
}
void makeDevName() { uint8_t m[6]; esp_efuse_mac_get_default(m); snprintf(devName, sizeof devName, "BCMCH-%02X%02X%02X", m[3], m[4], m[5]); }
// AXP2101 power chip (I2C 0x34): battery percent from its fuel gauge, charging state, USB present, voltage.
void readBattery() {
  uint8_t s1, s2, pct = 0, adc = 0, v[2];
  if (!i2cRead(0x34, 0x00, &s1, 1) || !i2cRead(0x34, 0x01, &s2, 1)) { battPct = -1; battFlags = 0; return; }
  if (i2cRead(0x34, 0x30, &adc, 1) && !(adc & 1)) { adc |= 1; i2cWrite(0x34, 0x30, &adc, 1); }   // enable battery-voltage ADC
  bool present = s1 & 0x08, vbus = s1 & 0x20, chg = (s2 & 0x60) == 0x20;
  if (i2cRead(0x34, 0x34, v, 2)) battMv = ((v[0] & 0x1F) << 8) | v[1];
  battPct = (present && i2cRead(0x34, 0xA4, &pct, 1)) ? (pct > 100 ? 100 : pct) : -1;
  battFlags = (present ? 1 : 0) | (chg ? 2 : 0) | (vbus ? 4 : 0);
}
// ---------- Home mode: guided test (rest 60 s, outstretched 60 s, action 60 s, each after 5 s to get ready) ----------
// ---------- Sound: ES8311 codec + NS4150B speaker amplifier (pins and register values from Waveshare's own example) ----------
#if ENABLE_AUDIO
static bool esW(uint8_t r, uint8_t v) { return i2cWrite(0x18, r, &v, 1); }
static void esM(uint8_t r, uint8_t mask, uint8_t val) { uint8_t x = 0; i2cRead(0x18, r, &x, 1); esW(r, (x & ~mask) | val); }
static void codecInit() {                       // playback only: 16 kHz, 16-bit, MCLK = 256 x fs
  esW(0x00, 0x1F); delay(5); esW(0x00, 0x00); esW(0x00, 0x80);   // reset, then power on
  esW(0x01, 0x3F);                              // all clocks on, MCLK from the pin
  esM(0x02, 0xF8, 0x00); esW(0x03, 0x10); esW(0x04, 0x10); esW(0x05, 0x00);
  esM(0x06, 0x3F, 0x03); esM(0x07, 0x3F, 0x00); esW(0x08, 0xFF);
  esM(0x00, 0x40, 0x00);                        // slave serial port
  esW(0x09, 0x0C); esW(0x0A, 0x0C);             // I2S, 16-bit in and out
  esW(0x0D, 0x01); esW(0x0E, 0x02); esW(0x12, 0x00); esW(0x13, 0x10); esW(0x1C, 0x6A); esW(0x37, 0x08);
  esW(0x17, 0xC8); esW(0x14, 0x1A);             // microphone path idle
  esW(0x32, 85 * 256 / 100 - 1); esM(0x31, 0x60, 0x00);          // codec volume fixed, unmuted (loudness is set in software)
}
static void sineOut(int hz, int ms) {
  const int SR = 16000, N = SR / 1000 * ms, F = SR / 100;       // 10 ms fades avoid clicks
  static int16_t b[512]; float v = audioVol / 100.0f, amp = 30000.0f * v * v, ph = 0, dph = 2 * PI * hz / SR;
  for (int i = 0; i < N;) {
    int n = N - i < 256 ? N - i : 256;
    for (int k = 0; k < n; k++, i++) {
      float env = i < F ? (float)i / F : (N - i < F ? (float)(N - i) / F : 1.0f);
      b[2 * k] = b[2 * k + 1] = hz ? (int16_t)(amp * env * sinf(ph)) : 0; ph += dph;
    }
    i2s.write((uint8_t *)b, n * 4);
  }
}
static void clipOut(int id) {
#ifdef HAVE_PROMPTS
  if (id < 0 || id >= NUM_PROMPTS) return;
  static int16_t b[512]; const int16_t *p = PROMPT_PTR[id]; uint32_t len = PROMPT_LEN[id]; float g = audioVol / 100.0f;
  for (uint32_t i = 0; i < len;) {
    int n = len - i < 256 ? (int)(len - i) : 256;
    for (int k = 0; k < n; k++, i++) b[2 * k] = b[2 * k + 1] = (int16_t)(p[i] * g);
    i2s.write((uint8_t *)b, n * 4);
  }
#endif
}
static void audioTask(void *) {                 // powers the amplifier only while something is playing
  Tone t;
  for (;;) {
    if (xQueueReceive(toneQ, &t, portMAX_DELAY) != pdTRUE) continue;
    i2s.setPins(41, 45, 40, 42, 16);            // BCLK, WS, DOUT, DIN, MCLK
    if (!i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) { Serial.println("[audio] I2S start failed"); continue; }
    pinMode(46, OUTPUT); digitalWrite(46, HIGH); codecInit();
    do { if (t.clip >= 0) clipOut(t.clip); else sineOut(t.hz, t.ms); } while (xQueueReceive(toneQ, &t, pdMS_TO_TICKS(250)) == pdTRUE);
    vTaskDelay(pdMS_TO_TICKS(80)); esW(0x32, 0); esW(0x00, 0x1F); digitalWrite(46, LOW); i2s.end();
  }
}
void audioInit() { toneQ = xQueueCreate(8, sizeof(Tone)); xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 2, nullptr, 0); }
void playTone(int hz, int ms) { Serial.printf("[tone] %d Hz %d ms\n", hz, ms); if (toneQ) { Tone t = { (int16_t)hz, (int16_t)ms, -1 }; xQueueSend(toneQ, &t, 0); } }
void playPrompt(int id) {                       // 0 press button, 1 take medicine, 2 rest, 3 outstretched, 4 action, 5 finished
#ifdef HAVE_PROMPTS
  if (toneQ) { Tone t = { 0, 0, (int8_t)id }; xQueueSend(toneQ, &t, 0); }
#endif
}
#else
void audioInit() {}
void playTone(int hz, int ms) { Serial.printf("[tone] %d Hz %d ms (audio disabled)\n", hz, ms); }
void playPrompt(int id) {}
#endif
void homeReset() { homeStage = 0; slotN = 0; alertState = 0; doseN = 0; skipN = 0; curTask = 0; }
void slotAdvance() {                            // move to the next scheduled test (after one was done or skipped)
  alertState = 0;
  if (++slotN > HOME_SLOTS) { slotN = 0; homeStage = 3; return; }
  nextDue = doseAt + (time_t)slotN * HOME_INTERVAL_S;
}
void slotSkipped() {
  if (skipN < 8) skipQ[skipN++] = nextDue; else { memmove(skipQ, skipQ + 1, 7 * sizeof(time_t)); skipQ[7] = nextDue; }
  slotAdvance(); setMsg("Test skipped");
}
void homeSchedule(uint32_t now) {               // 2 s beep when a test is due, reminder 1 min later, skipped after 2 min
  if (!homeMode || !slotN || hActive || !timeSynced) return;
  if (alertState == 0) {
    if (time(nullptr) >= nextDue) {
      alertState = 1; alertAt = now; wake(); offAt = now + SCREEN_ON_MS;
      playTone(880, 2000); playPrompt(0);
    }
    return;
  }
  offAt = now + SCREEN_ON_MS;                   // keep the screen on while waiting for the patient
  if (alertState == 1 && now - alertAt >= 60000) { alertState = 2; playTone(1000, 400); playTone(0, 150); playTone(1000, 400); playPrompt(0); }
  else if (alertState == 2 && now - alertAt >= 120000) slotSkipped();
}
void homeStop(bool finished) {
  hActive = false; setTask(0); if (sdRec) sdCmdStop = true;
  if (finished) { playTone(660, 600); playPrompt(5); if (homeStage == 0) { homeStage = 1; playPrompt(1); } if (slotN && time(nullptr) >= nextDue - 300) slotAdvance(); }
}
void homeStart() { hActive = true; hTask = 1; hPhase = 0; setTask(1); hStart = millis(); hUntil = hStart + 5000; sdCmdStart = true; playTone(880, 300); playPrompt(2); }
void homeDose() {
  if (!timeSynced) { setMsg("Clock not set: pair first"); playTone(300, 500); return; }
  if (doseN >= 4) { memmove(doseQ, doseQ + 1, 3 * sizeof(time_t)); doseN = 3; }
  doseAt = time(nullptr); doseQ[doseN++] = doseAt; homeStage = 2; alertState = 0;
  slotN = 1; nextDue = doseAt + HOME_INTERVAL_S;                 // schedule the first test 15 minutes after the dose
  playTone(880, 200); setMsg("Dose time saved");
}
void homePress() {
  if (hActive) return;
  if (homeStage == 1) { homeDose(); return; }
  if (alertState) slotAdvance();                                  // answered a reminder: this test counts for that slot
  homeStart();
}
void homeTick(uint32_t now) {
  if (!hActive) return;
  offAt = now + SCREEN_ON_MS;                                   // keep the screen on during a test
  if (!sdRec && (int32_t)(now - hStart) > 4000) { homeStop(false); setMsg(sdErr); return; }   // SD card did not start
  if ((int32_t)(now - hUntil) < 0) return;
  if (hPhase == 0) { hPhase = 1; hUntil = now + 60000; playTone(1000, 200); }
  else if (hTask < 3) { hTask++; setTask(hTask); hPhase = 0; hUntil = now + 5000; playTone(880, 300); playPrompt(1 + hTask); }
  else homeStop(true);
}
// Calm, uncluttered layout: logo + title, big LED-style clock, date, one status pill, UHID. Battery icon top right.
void centerText(const String &s, int y, int size, uint16_t fg, uint16_t bg = BLACK) {
  while (size > 1 && (int)s.length() * 6 * size > LCD_W - 8) size--;      // shrink only if too wide
  gfx->fillRect(0, y, LCD_W, 8 * size + 6, bg);
  gfx->setTextSize(size); gfx->setTextColor(fg, bg);
  gfx->setCursor((LCD_W - (int)s.length() * 6 * size) / 2, y + 3);
  gfx->print(s);
}
void drawDigit(int x, int y, int w, int h, int t, int d, uint16_t col) {   // seven-segment digit with rounded bars; d < 0 = dash
  static const uint8_t M[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };
  uint8_t m = d >= 0 ? M[d] : 0x40;
  gfx->fillRect(x, y, w, h, BLACK);
  int r = t / 2, hv = h / 2 - 2;
  if (m & 1)  gfx->fillRoundRect(x + 2, y, w - 4, t, r, col);
  if (m & 64) gfx->fillRoundRect(x + 2, y + h / 2 - r, w - 4, t, r, col);
  if (m & 8)  gfx->fillRoundRect(x + 2, y + h - t, w - 4, t, r, col);
  if (m & 32) gfx->fillRoundRect(x, y + 2, t, hv, r, col);
  if (m & 2)  gfx->fillRoundRect(x + w - t, y + 2, t, hv, r, col);
  if (m & 16) gfx->fillRoundRect(x, y + h / 2, t, hv, r, col);
  if (m & 4)  gfx->fillRoundRect(x + w - t, y + h / 2, t, hv, r, col);
}
void drawClock(const String &tm) {
  const int w = 60, h = 100, t = 12, gap = 12, cw = 36, y = 184, x0 = (LCD_W - (4 * w + 2 * gap + cw)) / 2;
  const int xs[4] = { x0, x0 + w + gap, x0 + 2 * w + gap + cw, x0 + 3 * w + 2 * gap + cw }, idx[4] = { 0, 1, 3, 4 };
  for (int i = 0; i < 4; i++) { char ch = tm[idx[i]]; drawDigit(xs[i], y, w, h, t, (ch >= '0' && ch <= '9') ? ch - '0' : -1, WHITE); }
  int cx = x0 + 2 * w + gap + (cw - t) / 2;
  gfx->fillRect(cx, y + 28, t, t, WHITE); gfx->fillRect(cx, y + 60, t, t, WHITE);
}

void drawStatic() {
  gfx->fillScreen(BLACK);
  gfx->draw16bitRGBBitmap((LCD_W - TREMORA_W) / 2, 8, tremora_img, TREMORA_W, TREMORA_H);
  centerText("Believers TremorA", 124, 3, LTGREY);
}   

void updateDisplay() {
  char d[24], t[8]; String date, tm;
  if (timeSynced) {
    struct timeval tv; gettimeofday(&tv, nullptr);
    time_t now = tv.tv_sec; struct tm ti; gmtime_r(&now, &ti);
    strftime(d, sizeof d, "%a %d %b %Y", &ti); strftime(t, sizeof t, "%H:%M", &ti);
    date = d; tm = t;
  } else { date = "Pair to sync time"; tm = "--:--"; }
  bool ble = bleStream, sd = sdRec;
  String status; uint16_t bg = 0x3186, fg = WHITE;                 // soft grey pill when idle
  if (ble || sd) { status = curTask ? String("REC ") + TASK_LABEL[curTask & 3] : String("RECORDING"); bg = 0xC945; }   // shows the running task
  else if (connected) { status = "CONNECTED"; bg = 0x2E6E; fg = BLACK; }
  else if (advOn) {
    int rem = (int)((int32_t)(advUntil - millis()) / 1000); if (rem < 0) rem = 0;
    char b[24]; snprintf(b, sizeof b, "PAIRING %d:%02d", rem / 60, rem % 60); status = b; bg = 0x1B39;
  } else status = "PAIRING OFF";   // (a BOOT press while the screen is on starts SD recording, so do not say "press BOOT")
  if (homeMode && alertState && !hActive) { status = "TEST DUE"; bg = 0xFD20; fg = BLACK; }
  else if (homeMode && hActive && hPhase == 0) { status = "GET READY"; bg = 0x1B39; fg = WHITE; }
  else if (homeMode && !connected && !hActive && !sdRec && !advOn) status = "HOME MODE";
  if (status != lastStatus) {
    gfx->fillRect(0, 340, LCD_W, 68, BLACK);
    gfx->fillRoundRect(35, 346, 340, 56, 28, bg);
    int sz = 4; while (sz > 1 && (int)status.length() * 6 * sz > 300) sz--;
    gfx->setTextSize(sz); gfx->setTextColor(fg, bg);
    gfx->setCursor((LCD_W - (int)status.length() * 6 * sz) / 2, 346 + (56 - 8 * sz) / 2);
    gfx->print(status); lastStatus = status;
  }
  bool hb = homeMode && !connected;                           // Home mode shows big instructions instead of the clock
  String top = hb ? (timeSynced ? date + "  " + tm : String("Pair to sync time")) : String("Believers TremorA");   // Home mode: date and time replace the title
  if (top != lastTop) { centerText(top, 124, 3, LTGREY); lastTop = top; }
  static bool lastHb = false;
  if (hb != lastHb) { gfx->fillRect(0, 176, LCD_W, 164, BLACK); lastTime = lastDate = lastHome = "#"; lastHb = hb; }
  if (hb) {
    String l1, l2; int num = -1;
    if (hActive) {
      static const char *A[3] = { "REST YOUR HAND", "STRETCH YOUR ARM", "ACT OUT LIFTING" }, *B[3] = { "ON YOUR THIGH", "OUT IN FRONT", "A CUP TO YOUR MOUTH" };
      l1 = A[hTask - 1]; l2 = B[hTask - 1]; num = (int)(((int32_t)(hUntil - millis()) + 999) / 1000); if (num < 0) num = 0;
    } else if (alertState) { l1 = "TIME FOR YOUR TEST"; l2 = "PRESS THE BUTTON"; }
    else if (homeStage == 3) { l1 = "ALL TESTS DONE"; l2 = "THANK YOU"; }
    else if (slotN) { char b[8]; struct tm ti; time_t nd = nextDue; gmtime_r(&nd, &ti); strftime(b, sizeof b, "%H:%M", &ti); l1 = "NEXT TEST AT"; l2 = b; }
    else if (homeStage == 1) { l1 = "TAKE YOUR MEDICINE"; l2 = "THEN PRESS THE BUTTON"; }
    else { l1 = "PRESS THE BUTTON"; l2 = homeStage == 0 ? "TO START THE TEST" : "TO START A TEST"; }
    String key = l1 + "|" + l2 + "|" + String(num);
    if (key != lastHome) {
      gfx->fillRect(0, 176, LCD_W, 164, BLACK);
      centerText(l1, 184, 4, WHITE); centerText(l2, 226, 4, LTGREY);
      if (num >= 0) centerText(String(num), 268, 8, WHITE);
      lastHome = key;
    }
  } else {
    if (tm != lastTime) { drawClock(tm); lastTime = tm; }
    if (date != lastDate) { centerText(date, 300, 3, timeSynced ? LTGREY : GREY); lastDate = date; }
  }
  String u = uhid, ul = u.length() ? String("UHID ") + u : String("UHID not set");
  if (ul != lastUhid) { centerText(ul, 420, 3, u.length() ? WHITE : GREY); lastUhid = ul; }
  String msg = sdMsg;
  if (msg != lastMsg) { centerText(msg, 462, 2, GREY); lastMsg = msg; }
  int bp = battPct; bool chg = battFlags & 2, low = bp >= 0 && bp <= 15 && !chg;
  String bs = bp < 0 ? String("--") : String(bp) + "%", key = bs + (chg ? "c" : "");
  if (key != lastBattTxt) {
    uint16_t c = chg ? 0x2E6E : (low ? 0xF800 : LTGREY);
    gfx->fillRect(300, 8, 106, 62, BLACK);
    gfx->drawRoundRect(344, 14, 46, 24, 5, c); gfx->fillRect(390, 21, 4, 10, c);
    if (bp > 5) gfx->fillRoundRect(347, 17, (40 * bp) / 100 + 1, 18, 3, c);
    gfx->setTextSize(2); gfx->setTextColor(c, BLACK); gfx->setCursor(402 - bs.length() * 12, 44); gfx->print(bs);
    lastBattTxt = key;
  }
}
void wake() {
  offAt = millis() + SCREEN_ON_MS;
  if (!screenOn) {
    panelOn();
    lastDate = lastTime = lastStatus = lastMsg = lastSub = lastUhid = lastBattTxt = lastHome = lastTop = "#"; lastBg = 0x1234;   // force a full refresh
    updateDisplay();
    gfx->setBrightness(SCREEN_BRIGHTNESS);
    screenOn = true;
  }
}

// ---------- Deep sleep ----------
void goToSleep() {
  Serial.println("Deep sleep: press BOOT to wake");
  Serial.flush();
  if (advOn) NimBLEDevice::getAdvertising()->stop();
  if (sdMounted) { SD_MMC.end(); sdMounted = false; }
  panelOff();
  while (!digitalRead(BTN_BOOT)) delay(10);     // a held button would wake us immediately
  delay(50);
  rtc_gpio_pullup_en(GPIO_NUM_0); rtc_gpio_pulldown_dis(GPIO_NUM_0);
  if (homeMode && slotN && timeSynced) {        // Home mode: wake by itself when the next test is due
    int64_t sec = (int64_t)nextDue - (int64_t)time(nullptr) - 2; if (sec < 1) sec = 1;
    esp_sleep_enable_timer_wakeup((uint64_t)sec * 1000000ULL); Serial.printf("Timer wake in %lld s\n", (long long)sec);
  }
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0);  // BOOT button, active low
  esp_deep_sleep_start();
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  timerWake = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;   // scheduled Home test: do not open pairing
  setCpuFrequencyMhz(80);                       // plenty for this job, saves power
  i2cMtx = xSemaphoreCreateMutex();
  Wire.setBufferSize(1024);                     // IMU FIFO burst reads
  Wire.begin(IIC_SDA, IIC_SCL); Wire.setClock(400000); audioInit();
  pinMode(BTN_BOOT, INPUT_PULLUP);
  pinMode(TP_RST, OUTPUT); digitalWrite(TP_RST, LOW); delay(10); digitalWrite(TP_RST, HIGH); delay(50);
  pinMode(TP_INT, INPUT); attachInterrupt(TP_INT, touchISR, FALLING);

  time_t e;
  if (rtcGet(e)) { struct timeval tv = { e, 0 }; settimeofday(&tv, nullptr); timeSynced = true; }

  if (!gfx->begin()) Serial.println("Display init failed");   // also resets the panel after deep sleep
  gfx->setBrightness(SCREEN_BRIGHTNESS);
  drawStatic();
  offAt = millis() + SCREEN_ON_MS;

  Preferences prefs; prefs.begin("tremor", false); homeMode = prefs.getUChar("mode", 0); audioVol = prefs.getUChar("vol", 60);               // IMU self-test result is cached in flash
  if (prefs.getUChar("tid", 0) == IMU_TEST_ID) cachedMode = prefs.getChar("fifo", -1);
  imuOk = imuInit();
  if (!imuOk) { setMsg("IMU not found"); Serial.println("QMI8658 not found"); }
  else if (cachedMode < 0) { prefs.putChar("fifo", fifoMode ? 1 : 0); prefs.putUChar("tid", IMU_TEST_ID); }
  prefs.end();

  bleQ = xQueueCreate(40, sizeof(Pkt));
  taskQ = xQueueCreate(8, sizeof(TaskEvt));
  sdQ = xQueueCreate(100, sizeof(Chunk));       // about 6 s of buffering for SD write stalls

  makeDevName(); NimBLEDevice::init(devName);
  // ---- Optional passkey pairing (DISABLED for now). To enable, uncomment these three lines, then add
  // ---- NIMBLE_PROPERTY::READ_ENC / WRITE_ENC to the characteristics below, and show the code on the screen.
  // ---- (Names are for NimBLE-Arduino 2.x; check them against your installed version.)
  // NimBLEDevice::setSecurityAuth(true, true, true);           // bonding + MITM + secure connections
  // NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);    // module shows a 6-digit code, you type it in the browser
  // NimBLEDevice::setSecurityPasskey(random(100000, 999999));  // new random code each time; display it on the AMOLED
  NimBLEDevice::setMTU(247);
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  srv->advertiseOnDisconnect(false);            // advertising is controlled by the pairing window
  NimBLEService *svc = srv->createService(SVC_UUID);
  dataChr = svc->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *ctrl = svc->createCharacteristic(CTRL_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  ctrl->setCallbacks(new CtrlCB());
  battChr = svc->createCharacteristic(BATT_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  { uint8_t z[2] = { 255, 0 }; battChr->setValue(z, 2); }
  taskChr = svc->createCharacteristic(TASK_UUID, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *infoChr = svc->createCharacteristic(INFO_UUID, NIMBLE_PROPERTY::READ);
  { uint8_t iv[2] = { 3, (uint8_t)GYRO_LSB_PER_DPS }; infoChr->setValue(iv, 2); }
  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  // Name goes in the main advertising packet (always seen); the 128-bit service UUID goes in the scan response.
  NimBLEAdvertisementData advData, scanData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.setName(devName);
  scanData.addServiceUUID(SVC_UUID);
  adv->setAdvertisementData(advData); adv->setScanResponseData(scanData);
  adv->enableScanResponse(true);
  adv->setMinInterval(160); adv->setMaxInterval(240);           // 100-150 ms, only during the 60 s pairing window
  if (!timerWake) { adv->start(); advOn = true; advUntil = millis() + PAIR_WINDOW_MS; }
  lastActive = millis();

  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(sendTask, "tx", 4096, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(sdTask, "sd", 8192, nullptr, 2, nullptr, 1);
}

void loop() {
  uint32_t now = millis();
  static bool down = false, longDone = false, armed = false;
  static uint32_t pressT = 0, lastBtn = 0, lastTouch = 0, lastDraw = 0, lastStat = 0, lastLoop = millis();
  if (screenOn) screenOnMs += now - lastLoop;
  lastLoop = now;
  homeTick(now); homeSchedule(now);
  if (modeSave) { modeSave = false; Preferences p; p.begin("tremor", false); p.putUChar("mode", homeMode); p.putUChar("vol", audioVol); p.end(); }

  if (now - lastBtn >= 20) {                    // BOOT button, 20 ms debounce
    lastBtn = now;
    bool pr = !digitalRead(BTN_BOOT);
    if (!armed) { if (!pr) armed = true; }      // ignore the press that woke the unit until it is released
    else if (pr && !down) { down = true; pressT = now; longDone = false; }
    else if (pr && down && !longDone && now - pressT >= 1000) {
      longDone = true; if (hActive) homeStop(false); else if (sdRec) sdCmdStop = true; lastActive = now; wake();
    } else if (!pr && down) {
      down = false;
      if (!longDone && now - pressT >= 30) {
        lastActive = now;
        if (!screenOn) { openWindow(); wake(); }                       // reopen pairing if not connected
        else { if (homeMode) homePress(); else { if (sdRec) sdCmdStop = true; else sdCmdStart = true; } wake(); }
      }
    }
  }
  if (touchFlag) { touchFlag = false; if (now - lastTouch > 200) { lastTouch = now; lastActive = now; wake(); } }
  if (wakeReq) { wakeReq = false; wake(); }
  if (sdMsgNew) { sdMsgNew = false; wake(); }

  // pairing window and connection interval
  if (advReq) { advReq = false; openWindow(); }
  if (connected) advOn = false;
  if (advOn && (int32_t)(now - advUntil) > 0) { NimBLEDevice::getAdvertising()->stop(); advOn = false; Serial.println("Pairing window closed"); }
  if (paramReq) { uint8_t r = paramReq; paramReq = 0; connParams(r == 1); }
  if (connected && !bleStream && !paramsIdle && (int32_t)(now - idleParamsAt) > 0) connParams(false);

  // sleep decisions
  if (sleepReq) {                               // "Put device to sleep" from the dashboard
    sleepReq = false;
    if (sdRec) setMsg("Stop SD recording first");
    else {
      bleStream = false; idleDrop = true;
      NimBLEServer *s = NimBLEDevice::getServer(); if (s && connected) s->disconnect(connH);
      delay(300); goToSleep();
    }
  }
  bool busy = sdRec || bleStream || sdCmdStart;
  if (!busy) {
    if (connected && (CONNECTED_IDLE_MS > 0) && now - lastActive > CONNECTED_IDLE_MS) {
      NimBLEServer *s = NimBLEDevice::getServer(); idleDrop = true; if (s) s->disconnect(connH); lastActive = now;
    }
    if (!connected && !advOn && !screenOn) goToSleep();
  }

  static uint32_t lastBattRead = 0;
  if (lastBattRead == 0 || now - lastBattRead >= 10000) {         // battery check every 10 s
    lastBattRead = now ? now : 1; readBattery();
    if (uhid[0] && timeSynced && time(nullptr) - uhidSet > 12 * 3600) uhid[0] = 0;
    if (battChr) { uint8_t b[2] = { (uint8_t)(battPct < 0 ? 255 : battPct), battFlags }; battChr->setValue(b, 2); if (connected) battChr->notify(); }
    if (sdRec && battPct >= 0 && battPct <= 5 && !(battFlags & 2)) sdCmdStop = true;   // close the SD file cleanly before the battery dies
  }
  if (now - lastStat >= 60000) {                // one line a minute for checking power behaviour
    lastStat = now;
    Serial.printf("[pwr] up %lus screen-on %lus touchIrq %lu adv %d conn %d ble %d sd %d batt %d%% %dmV f%d\n",
                  (unsigned long)(now / 1000), (unsigned long)(screenOnMs / 1000), (unsigned long)touchIrq, advOn, connected, bleStream, sdRec, (int)battPct, battMv, (int)battFlags);
  }

  if (screenOn) {
    if (now - lastDraw >= 200) { lastDraw = now; updateDisplay(); }
    if ((int32_t)(now - offAt) > 0) { panelOff(); screenOn = false; }
  }
  delay(25);
}
