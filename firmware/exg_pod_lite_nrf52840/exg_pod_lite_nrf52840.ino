// ExG Pod Lite - Bluetooth LE firmware v1.4 for the XIAO nRF52840 (+ BioAmp EXG Pill)
//
// Board package: "Seeed nRF52 Boards" (Boards Manager URL https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json),
// board "Seeed XIAO nRF52840". Use this package, NOT "Seeed nRF52 mbed-enabled Boards": the Bluetooth library
// (Bluefruit) and the file system used here come with it.
//
// Same behaviour, filters, Bluetooth UUIDs and packets as the ESP32 sketch (exg_pod_lite_ble), so the same phone
// page works. What is specific to the nRF52840:
//   * Sampling: hardware timer TIMER4 fires at exactly 500 or 1000 Hz. Its interrupt takes one SAADC reading of A0:
//     8 conversions averaged in hardware, 14-bit result. The main loop filters the readings and sends them.
//   * Battery: the XIAO's own divider on P0.31 (enabled by P0.14 LOW, which this sketch keeps LOW all the time, as
//     Seeed recommends while charging) is read every 5 s and published as the standard Bluetooth Battery Service.
//   * Charging: 100 mA (P0.13 LOW) instead of the board's default 50 mA, to suit a 400-500 mAh cell.
//   * Settings: mode and notch are stored in the internal flash file system.
//
// Bench test over USB (laptop on battery!): open the Serial Monitor at 115200. Once a second it prints the mode, the
// sample rate, the signal size (peak-to-peak and RMS in mV), clipping, the battery voltage and whether the phone is
// connected. Type a letter and press Enter: e = EEG, c = ECG, m = EMG, r = RAW, n = notch on/off, s = save as default.
//
// LEDs (RGB LED next to USB-C):
//   blue blink every second = waiting for the phone,  blue blink every 3 s = streaming,
//   red steady = the Pill output is saturated (usually an electrode is off or dry).
//
// Safety: wear the pod only on battery. Never connect USB while electrodes are on a person.

#include <Arduino.h>
#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include "exg_filters.h"
#include "exg_stream.h"

using namespace Adafruit_LittleFS_Namespace;

// ------------------------------------------------------------------ settings
static const exg::Mode DEFAULT_MODE = exg::MODE_EEG;  // used until a default is saved from the phone
#define SERIAL_PLOT 0       // 1 = print every sample instead of the status line (IDE 2's plotter shows only 50 points)
#define SAMPLE_PIN -1       // test board: set to D1 to toggle that pin on every sample (scope check)
#define CHARGE_100MA 1      // 1 = charge at 100 mA (cells of 300 mAh and more); 0 = the XIAO's default 50 mA
static const uint8_t FW_VERSION = 14;   // reported to the phone page (14 = v1.4)

// Bluetooth UUIDs (the phone page uses the same ones)
#define SVC_UUID  "6b1e0001-3c2a-4d6e-9f10-2a7c5e8b4d01"
#define DATA_UUID "6b1e0002-3c2a-4d6e-9f10-2a7c5e8b4d01"   // notify: sample packets
#define CTRL_UUID "6b1e0003-3c2a-4d6e-9f10-2a7c5e8b4d01"   // write [mode, notch, save]; read [mode, notch, fs lo, fs hi, version]

// XIAO nRF52840 hardware: A0 = P0.02 = AIN0; battery divider 1 M / 510 k on P0.31 = AIN7
static const uint32_t SIG_AIN = SAADC_CH_PSELP_PSELP_AnalogInput0;
static const uint32_t BAT_AIN = SAADC_CH_PSELP_PSELP_AnalogInput7;
static const double ADC_MV_PER_COUNT = 3600.0 / 16384.0;   // gain 1/6 with the 0.6 V reference = 3.6 V full scale, 14 bits
static const double VBAT_DIVIDER = 1510.0 / 510.0;
#define LED_ON LOW          // the XIAO nRF52840's LEDs light when the pin is LOW
#define LED_OFF HIGH

// ------------------------------------------------------------------ sampling (timer interrupt -> ring buffer)
static const uint32_t RB_SIZE = 1024;           // about 1 s of samples at 1000/s
static volatile int16_t rb[RB_SIZE];
static volatile uint32_t rbHead = 0, rbTail = 0, rbOverflow = 0;
static volatile int16_t saadcResult;            // EasyDMA target (must be in RAM)
static volatile bool battRequest = false;
static volatile int16_t battRaw = -1;

// channel settings: gain 1/6, internal 0.6 V reference (3.6 V full scale), single-ended, 8x burst oversampling
static uint32_t chConfig(uint32_t tacq) {
  return (SAADC_CH_CONFIG_RESP_Bypass << SAADC_CH_CONFIG_RESP_Pos) |
         (SAADC_CH_CONFIG_RESN_Bypass << SAADC_CH_CONFIG_RESN_Pos) |
         (SAADC_CH_CONFIG_GAIN_Gain1_6 << SAADC_CH_CONFIG_GAIN_Pos) |
         (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
         (tacq << SAADC_CH_CONFIG_TACQ_Pos) |
         (SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos) |
         (SAADC_CH_CONFIG_BURST_Enabled << SAADC_CH_CONFIG_BURST_Pos);
}

static void saadcInit() {
  NRF_SAADC->ENABLE = 0;
  NRF_SAADC->INTENCLR = 0xFFFFFFFF;
  NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_14bit;
  NRF_SAADC->OVERSAMPLE = SAADC_OVERSAMPLE_OVERSAMPLE_Over8x;   // with BURST, one SAMPLE task = 8 averaged conversions
  for (int i = 1; i < 8; i++) NRF_SAADC->CH[i].PSELP = SAADC_CH_PSELP_PSELP_NC;
  NRF_SAADC->CH[0].CONFIG = chConfig(SAADC_CH_CONFIG_TACQ_5us);
  NRF_SAADC->CH[0].PSELN = SAADC_CH_PSELN_PSELN_NC;
  NRF_SAADC->CH[0].PSELP = SIG_AIN;
  NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Enabled << SAADC_ENABLE_ENABLE_Pos;
  NRF_SAADC->EVENTS_CALIBRATEDONE = 0;          // offset calibration once at start
  NRF_SAADC->TASKS_CALIBRATEOFFSET = 1;
  while (!NRF_SAADC->EVENTS_CALIBRATEDONE) {}
  NRF_SAADC->EVENTS_CALIBRATEDONE = 0;
  while (NRF_SAADC->STATUS == (SAADC_STATUS_STATUS_Busy << SAADC_STATUS_STATUS_Pos)) {}
}

// one oversampled conversion of the given input: about 60 us with a 5 us acquisition time
// (A0 has the 47 nF filter capacitor behind 6.7 k), about 180 us with 20 us (the battery divider is 340 k, no capacitor)
static int16_t saadcRead(uint32_t ain, uint32_t tacq) {
  NRF_SAADC->CH[0].CONFIG = chConfig(tacq);
  NRF_SAADC->CH[0].PSELP = ain;
  NRF_SAADC->RESULT.PTR = (uint32_t)&saadcResult;
  NRF_SAADC->RESULT.MAXCNT = 1;
  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->TASKS_START = 1;
  while (!NRF_SAADC->EVENTS_STARTED) {}
  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->EVENTS_END = 0;
  NRF_SAADC->TASKS_SAMPLE = 1;
  while (!NRF_SAADC->EVENTS_END) {}
  NRF_SAADC->EVENTS_END = 0;
  return saadcResult;
}

extern "C" void TIMER4_IRQHandler(void) {
  if (!NRF_TIMER4->EVENTS_COMPARE[0]) return;
  NRF_TIMER4->EVENTS_COMPARE[0] = 0;
  (void)NRF_TIMER4->EVENTS_COMPARE[0];          // make sure the clear has landed before returning
  const int16_t r = saadcRead(SIG_AIN, SAADC_CH_CONFIG_TACQ_5us);
  const uint32_t h = rbHead;
  if (h - rbTail < RB_SIZE) {
    rb[h % RB_SIZE] = r;
    rbHead = h + 1;
  } else {
    rbOverflow = rbOverflow + 1;
  }
#if SAMPLE_PIN >= 0
  digitalWrite(SAMPLE_PIN, (h & 1) ? HIGH : LOW);
#endif
  if (battRequest) {                            // the battery is read here too, so only this interrupt uses the ADC
    battRaw = saadcRead(BAT_AIN, SAADC_CH_CONFIG_TACQ_20us);
    battRequest = false;
  }
}

static void timerStart(int fs) {
  NRF_TIMER4->TASKS_STOP = 1;
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER4->PRESCALER = 4;                    // 16 MHz / 2^4 = 1 MHz
  NRF_TIMER4->CC[0] = 1000000UL / (uint32_t)fs;
  NRF_TIMER4->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;
  NRF_TIMER4->EVENTS_COMPARE[0] = 0;
  NRF_TIMER4->INTENSET = TIMER_INTENSET_COMPARE0_Msk;
  NVIC_SetPriority(TIMER4_IRQn, 3);             // 2, 3, 5, 6, 7 are free for the application with the SoftDevice
  NVIC_ClearPendingIRQ(TIMER4_IRQn);
  NVIC_EnableIRQ(TIMER4_IRQn);
  NRF_TIMER4->TASKS_START = 1;
}

// ------------------------------------------------------------------ Bluetooth
BLEService svc(SVC_UUID);
BLECharacteristic dataChr(DATA_UUID);
BLECharacteristic ctrlChr(CTRL_UUID);
BLEBas blebas;
BLEDis bledis;
static volatile uint32_t ctrlRequest = 0;       // bit 31 = new request; bits 0-7 mode, 8 notch, 16 save
static volatile bool connected = false;

static void onConnect(uint16_t) { connected = true; }
static void onDisconnect(uint16_t, uint8_t) { connected = false; }

static void onCtrlWrite(uint16_t, BLECharacteristic *, uint8_t *data, uint16_t len) {
  if (len == 0 || data == nullptr) return;
  const uint32_t mode = data[0];
  const uint32_t notch = len >= 2 ? (data[1] ? 1 : 0) : 2;   // 2 = keep the current notch setting
  const uint32_t save = (len >= 3 && data[2] == 1) ? 1 : 0;
  ctrlRequest = 0x80000000UL | mode | (notch << 8) | (save << 16);
}

static void publishState(uint8_t cfg) {
  const uint16_t fs = (uint16_t)exg::MODES[cfg & 3].fs;
  uint8_t st[5] = {(uint8_t)(cfg & 3), (uint8_t)((cfg & 4) ? 1 : 0), (uint8_t)(fs & 0xFF), (uint8_t)(fs >> 8),
                   FW_VERSION};
  ctrlChr.write(st, sizeof(st));
}

static void startBle(uint8_t cfg) {
  char name[16];
  snprintf(name, sizeof(name), "ExG-Pod-%04X", (unsigned)(NRF_FICR->DEVICEADDR[0] & 0xFFFF));
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);  // room for several packets per connection event (EMG: 125/s)
  Bluefruit.begin();
  Bluefruit.autoConnLed(false);                  // the sketch drives the LEDs itself
  Bluefruit.setTxPower(0);                       // 0 dBm: enough for a phone within a few metres, saves battery
  Bluefruit.setName(name);
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  Bluefruit.Periph.setConnInterval(6, 18);       // ask for 7.5-22.5 ms (units of 1.25 ms)

  bledis.setManufacturer("AJCE ECE");
  bledis.setModel("ExG Pod Lite (XIAO nRF52840)");
  bledis.begin();
  blebas.begin();
  blebas.write(100);

  svc.begin();
  dataChr.setProperties(CHR_PROPS_NOTIFY);
  dataChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  dataChr.setFixedLen(exg::PACKET_BYTES);
  dataChr.begin();
  ctrlChr.setProperties(CHR_PROPS_READ | CHR_PROPS_WRITE);
  ctrlChr.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  ctrlChr.setMaxLen(5);
  ctrlChr.setWriteCallback(onCtrlWrite);
  ctrlChr.begin();
  publishState(cfg);

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(svc);         // the 128-bit UUID fills most of the advert
  Bluefruit.ScanResponse.addName();              // so the name goes in the scan response
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(160, 244);   // 100 ms, then 152.5 ms (units of 0.625 ms)
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);                // advertise until a phone connects
  Serial.printf("Bluetooth name: %s\n", name);
}

// ------------------------------------------------------------------ settings in flash
static const char *CFG_FILE = "/exgpod.cfg";

static uint8_t loadCfg() {
  uint8_t mode = (uint8_t)DEFAULT_MODE, notch = 1;
  File f(InternalFS);
  if (f.open(CFG_FILE, FILE_O_READ)) {
    uint8_t b[2];
    if (f.read(b, 2) == 2 && b[0] < exg::MODE_COUNT) {
      mode = b[0];
      notch = b[1] ? 1 : 0;
    }
    f.close();
  }
  return exg::makeCfg((exg::Mode)mode, notch != 0);
}

static void saveCfg(uint8_t cfg) {
  InternalFS.remove(CFG_FILE);
  File f(InternalFS);
  if (f.open(CFG_FILE, FILE_O_WRITE)) {
    const uint8_t b[2] = {(uint8_t)(cfg & 3), (uint8_t)((cfg & 4) ? 1 : 0)};
    f.write(b, 2);
    f.close();
    Serial.println("saved as power-on default");
  }
}

// ------------------------------------------------------------------ battery
static uint8_t batteryPercent(double v) {
  // resting LiPo voltage to charge, roughly; it reads high while charging and low under heavy load
  static const double V[] = {3.30, 3.50, 3.60, 3.70, 3.80, 3.90, 4.00, 4.10, 4.20};
  static const double P[] = {0, 3, 10, 25, 45, 62, 78, 90, 100};
  if (v <= V[0]) return 0;
  for (int i = 1; i < 9; i++)
    if (v <= V[i]) return (uint8_t)(P[i - 1] + (P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]) + 0.5);
  return 100;
}

// ------------------------------------------------------------------ setup / loop
static exg::Pipeline pipe;
static exg::Packer packer;

static void applyConfig(uint8_t cfg) {
  const exg::Mode m = (exg::Mode)(cfg & 3);
  const int fsOld = pipe.fs();
  pipe.configure(m, (cfg & 4) != 0);
  if (pipe.fs() != fsOld) timerStart(pipe.fs());
  rbTail = rbHead;                              // drop readings taken with the old settings
  publishState(pipe.cfg());
  Serial.printf("mode %s, notch %s\n", exg::MODES[m].name, (cfg & 4) ? "on" : "off");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, LED_OFF);
  digitalWrite(LED_GREEN, LED_OFF);
  digitalWrite(LED_BLUE, LED_OFF);
  pinMode(VBAT_ENABLE, OUTPUT);                 // P0.14 LOW: battery divider on (keep it LOW, also while charging)
  digitalWrite(VBAT_ENABLE, LOW);
#if CHARGE_100MA
  pinMode(PIN_CHARGING_CURRENT, OUTPUT);        // P0.13 LOW: 100 mA charging
  digitalWrite(PIN_CHARGING_CURRENT, LOW);
#endif
#if SAMPLE_PIN >= 0
  pinMode(SAMPLE_PIN, OUTPUT);
#endif

  InternalFS.begin();
  const uint8_t cfg = loadCfg();
  pipe.configure((exg::Mode)(cfg & 3), (cfg & 4) != 0);
  Serial.printf("ExG Pod Lite firmware v1.4 (XIAO nRF52840), mode %s, notch %s\n", exg::MODES[cfg & 3].name,
                (cfg & 4) ? "on" : "off");

  startBle(pipe.cfg());
  saadcInit();
  battRequest = true;
  timerStart(pipe.fs());
}

// signal statistics for the once-a-second status line
struct Stats {
  int16_t lo = 32767, hi = -32768;
  double sq = 0;
  uint32_t n = 0, clips = 0;
};

static void serialCommands() {
  // e / c / m / r = mode, n = notch on/off, s = save as power-on default, h or ? = help
  while (Serial.available()) {
    const int ch = Serial.read();
    uint32_t mode = 0xFF, notch = 2, save = 0;      // 0xFF = keep the mode, 2 = keep the notch
    switch (ch) {
      case 'e': case 'E': mode = exg::MODE_EEG; break;
      case 'c': case 'C': mode = exg::MODE_ECG; break;
      case 'm': case 'M': mode = exg::MODE_EMG; break;
      case 'r': case 'R': mode = exg::MODE_RAW; break;
      case 'n': case 'N': notch = pipe.notch ? 0 : 1; break;
      case 's': case 'S': save = 1; break;
      case 'h': case 'H': case '?':
        Serial.println("keys: e EEG, c ECG, m EMG, r RAW, n notch on/off, s save as default (then Enter)");
        continue;
      default: continue;                             // Enter, spaces and other keys are ignored
    }
    ctrlRequest = 0x80000000UL | (save << 16) | (notch << 8) | mode;
  }
}

void loop() {
  static uint32_t lastClipMs = 0, lastBlinkMs = 0, lastBattMs = 0, lastStatMs = 0;
  static double vbatAvg = 0;
  static Stats st;
#if !SERIAL_PLOT
  static bool termWasOpen = false;
#endif

  serialCommands();

  // settings from the phone
  const uint32_t req = ctrlRequest;
  if (req & 0x80000000UL) {
    ctrlRequest = 0;
    uint8_t mode = req & 0xFF;
    if (mode >= exg::MODE_COUNT) mode = pipe.mode;
    const uint32_t n = (req >> 8) & 0xFF;
    const bool notch = (n == 2) ? pipe.notch : (n != 0);
    const uint8_t cfg = exg::makeCfg((exg::Mode)mode, notch);
    if (cfg != pipe.cfg()) applyConfig(cfg);
    if (req & 0x10000UL) saveCfg(cfg);
  }

  // filter the new readings, pack them, send them
  int done = 0;
  while (rbTail != rbHead && done < 64) {
    const int16_t r = rb[rbTail % RB_SIZE];
    rbTail = rbTail + 1;
    exg::Sample s = pipe.sample(r * ADC_MV_PER_COUNT);
    if (s.clip) { lastClipMs = millis(); st.clips++; }
    if (s.v < st.lo) st.lo = s.v;
    if (s.v > st.hi) st.hi = s.v;
    st.sq += (double)s.v * s.v;
    st.n++;
#if SERIAL_PLOT
    Serial.println(s.v / 10.0f);
#endif
    if (packer.push(s) && connected && dataChr.notifyEnabled()) dataChr.notify(packer.data(), exg::PACKET_BYTES);
    done++;
  }

  // battery every 5 s
  const uint32_t now = millis();
  if (battRaw >= 0) {
    const double v = battRaw * ADC_MV_PER_COUNT * VBAT_DIVIDER / 1000.0;
    battRaw = -1;
    vbatAvg = (vbatAvg == 0) ? v : 0.7 * vbatAvg + 0.3 * v;
    const uint8_t pct = batteryPercent(vbatAvg);
    if (connected) blebas.notify(pct); else blebas.write(pct);
  }
  if (now - lastBattMs >= 5000) {
    lastBattMs = now;
    battRequest = true;
  }

  // status line once a second, only while a Serial Monitor is open
  if (now - lastStatMs >= 1000) {
#if !SERIAL_PLOT
    const uint32_t ms = now - lastStatMs;
    const bool termOpen = (bool)Serial;
    if (termOpen && !termWasOpen)
      Serial.println("ExG Pod Lite v1.4 (XIAO nRF52840). Keys: e EEG, c ECG, m EMG, r RAW, n notch, s save (then Enter)");
    if (termOpen && st.n) {
      Serial.printf("%s notch %s | %lu samples/s | p-p %.2f mV | rms %.2f mV | clipped %lu %% | battery %.2f V | phone %s\n",
                    exg::MODES[pipe.mode].name, pipe.notch ? "on" : "off", (unsigned long)(st.n * 1000UL / ms),
                    (st.hi - st.lo) / 10.0, sqrt(st.sq / st.n) / 10.0, (unsigned long)(st.clips * 100UL / st.n), vbatAvg,
                    connected ? "connected" : "not connected");
    }
    termWasOpen = termOpen;
#endif
    lastStatMs = now;
    st = Stats();
  }

  // LEDs
  digitalWrite(LED_RED, (now - lastClipMs < 500) ? LED_ON : LED_OFF);
  const uint32_t period = connected ? 3000 : 1000;
  if (now - lastBlinkMs >= period) lastBlinkMs = now;
  digitalWrite(LED_BLUE, (now - lastBlinkMs < 30) ? LED_ON : LED_OFF);

  if (done == 0) delay(2);   // let the CPU sleep; the ring buffer holds about 1 s
}
