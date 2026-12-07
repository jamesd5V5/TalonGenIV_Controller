// OCU passthrough: the ESP32 sits between the OCU's blue board and the FreeWave radio.
//   - Laptop not sending: the OCU's own bytes go to the radio unchanged (OCU drives as stock).
//   - Laptop sending (the hub or the fleet): the laptop's bytes go to the radio instead.
//   - Laptop stops for LAPTOP_HOLD_MS: back to the OCU.
//   - OCU override: if the operator touches a control while the laptop is driving, the OCU gets the
//     radio at once and keeps it until its controls have been back at rest for OCU_HOLD_MS. Laptop
//     bytes are dropped meanwhile; after that the laptop gets the radio back if it is still sending.
// Switching to the OCU only happens between whole OCU bursts. A laptop packet cut by an override fails
// its CRC and the robot ignores it.
//
// "Touched" is read from the OCU's command packet (type 94 04 01 07, ASCII "U001X028Y127J127K127..."),
// field map docs/COMMAND_MAP.md: Y J K A B L away from 127, X far from both 127 and its rest
// at boot (learned: 029 at the slowest drive dial, ~127 otherwise), gripper/lights bits in E, or
// C (camera) / D (zoom) changing.
// U (light knob) and the E heartbeat / dial bits are ignored.
//
// Board: original ESP32 (ESP32-WROOM-32 / -32E, "ESP32 Dev Module"). Needs Classic Bluetooth.
//
// Wiring (labels as printed on the 30-pin terminal board). Radio lines are RS-232 (idle -5.5 V):
//   TX2 (GPIO17) --330R--> radio's brown wire ("perma", FreeWave pin 7, radio input)
//   RX2 (GPIO16) <-- network <-- top-row white lug (telemetry out of the radio)
//   D4  (GPIO4)  <-- network <-- lug the radio's brown used to be on (blue board's brown, "temp":
//                                the OCU's commands)
//   Each network:  lug --47k--+-- pin        -5.5 V idle -> ~0.4 V at the pin, +5.5 V -> ~3.0 V
//                             +--22k-- 3V3
//                             +--47k-- GND
//   GND -------------- ground lug on the comms switch
// All radio-side UARTs run inverted (true in begin()) because of the RS-232 sense.

#include <Arduino.h>
#include "BluetoothSerial.h"
#include "driver/gpio.h"
#include "drive_lock_vectors.h"

// Set before flashing each board: the robot this OCU is paired with. The laptop sees "OCU-<id>".
#define ROBOT_ID "1387"
const char *DEVICE_NAME = "OCU-" ROBOT_ID;

// Bluetooth allow-list: secrets.h in this folder (copy secrets.example.h and fill it in).
#if __has_include("secrets.h")
#include "secrets.h"
#else
#define BT_ALLOWED_PEERS
#define NO_SECRETS 1
#endif

const char *ALLOWED[] = {
  BT_ALLOWED_PEERS
  nullptr
};
const int ALLOWED_COUNT = sizeof(ALLOWED) / sizeof(ALLOWED[0]) - 1;

const uint32_t RADIO_BAUD = 38400;
const uint32_t USB_BAUD = 115200;
const int PIN_RADIO_RX = 16;    // RX2 <- white lug (telemetry)
const int PIN_RADIO_TX = 17;    // TX2 -> radio's brown, through 330 R
const int PIN_OCU_RX = 4;       // D4  <- blue board's commands
const int PIN_UNUSED_TX1 = 18;  // UART1 needs a TX pin; nothing is connected to D18
const int PIN_LED = 2;

// Laptop silent this long -> the OCU gets the radio back.
const uint32_t LAPTOP_HOLD_MS = 500;
// OCU line silent this long -> its current burst is complete (one byte = 0.26 ms at 38400).
const uint32_t OCU_GAP_US = 3000;
// OCU override: controls back at rest this long before the laptop may drive again.
const uint32_t OCU_HOLD_MS = 1500;
// Stick counts away from rest that count as "touched" (rest drifts by about +-10).
const int AXIS_DEADBAND = 15;
// The turn stick (X) drifts much more: it rested at 99 and 153 after turns (logs/sniff_20261204_*).
// A mid-dial turn sends +-57, so 35 still catches a real push.
const int X_DEADBAND = 35;

BluetoothSerial SerialBT;
HardwareSerial &Radio = Serial2;
HardwareSerial Ocu(1);

volatile bool btKick = false;
volatile bool btConnected = false;
bool btAccepted = false;
char btPeer[18] = "";

enum Source { SRC_OCU, SRC_LAPTOP };
Source source = SRC_OCU;
uint32_t lastLaptopMs = 0;

uint8_t ocuBuf[1024];
size_t ocuLen = 0;
uint32_t ocuLastByteUs = 0;
uint32_t ocuBursts = 0, ocuDropped = 0;

bool ocuOverride = false;       // operator has the radio, laptop locked out
uint32_t ocuLastActiveMs = 0;
int xRest = -1;                 // X at rest on this line (learned from the first all-rest frame)
int lastC = -1, lastD = -1;

uint16_t crc16Xmodem(const uint8_t *p, size_t n) {
  uint16_t crc = 0;
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// ---- Boot drive lock. Reference: link/drive_lock.py (tests/test_drive_lock.py) ----
// The OCU's drive puck reads off centre after power-up until the stick is moved: 2026-11-24 it sent
// X082, then X039 at link-up, and the robot turned left by itself until the handle was touched.
// Until the drive stick has read centred once since the OCU's commands (re)started, X is rewritten
// to 127 in the OCU's packets (ASCII frame and binary copy; escape, LEN and CRC redone). A self-test
// at boot checks the rewrite against vectors made by the Python reference; if it fails, the lock
// stays off and the OCU's bytes pass unchanged, as before.
const int DRIVE_UNLOCK_BAND = 10;             // |X - 127| <= this: the drive stick reads centred
const uint32_t OCU_SILENT_RELOCK_MS = 3000;   // no OCU command frame this long: OCU off, re-arm
bool driveLockOk = false;
bool driveLocked = true;
bool driveLockAnnounced = false;
uint32_t lastOcuFrameMs = 0;
uint8_t lockBuf[1024 + 128];

static bool digits3(const uint8_t *p) {
  return p[0] >= '0' && p[0] <= '9' && p[1] >= '0' && p[1] <= '9' && p[2] >= '0' && p[2] <= '9';
}

// One packet from its unescaped inner bytes. Returns bytes written, 0 if it does not fit.
static size_t rebuildPacket(const uint8_t *inner, size_t m, uint8_t *out, size_t cap) {
  size_t n = 2 + 2;
  for (size_t k = 0; k < m; k++) n += (inner[k] == 0x2A) ? 2 : 1;
  if (n > cap || n > 255) return 0;
  size_t o = 0;
  out[o++] = 0x2A;
  out[o++] = (uint8_t)n;
  for (size_t k = 0; k < m; k++) {
    if (inner[k] == 0x2A) out[o++] = 0x5C;
    out[o++] = inner[k];
  }
  uint16_t crc = crc16Xmodem(out + 1, o - 1);   // LEN + escaped inner, as the OCU does
  out[o++] = crc >> 8;
  out[o++] = crc & 0xFF;
  return o;
}

// The burst with X at 127 in every drive (05 04 01 21) and command (94 04 01 07) packet with a good
// CRC. Everything else is copied unchanged. Returns the output length, 0 if out is too small.
size_t centreX(const uint8_t *b, size_t len, uint8_t *out, size_t cap) {
  size_t i = 0, o = 0;
  while (i < len) {
    if (b[i] == 0x2A && i + 1 < len) {
      size_t n = b[i + 1];
      if (n >= 20 && i + n <= len &&
          crc16Xmodem(b + i + 1, n - 3) == (uint16_t)((b[i + n - 2] << 8) | b[i + n - 1])) {
        uint8_t inner[256];
        size_t m = 0;
        for (size_t k = i + 2; k < i + n - 2 && m < sizeof(inner); k++) {
          if (b[k] == 0x5C && k + 1 < i + n - 2 && b[k + 1] == 0x2A) k++;   // 5C 2A = escaped 2A
          inner[m++] = b[k];
        }
        bool drive = m >= 22 && inner[2] == 0x05 && inner[3] == 0x04 && inner[4] == 0x01 && inner[5] == 0x21;
        bool command = inner[2] == 0x94 && inner[3] == 0x04 && inner[4] == 0x01 && inner[5] == 0x07;
        if (drive) {               // payload 21 00 <X pair> <Y pair>: X pair at rest is 80 FF
          inner[18] = 0x80;
          inner[19] = 0xFF;
        }
        if (command) {             // first "U ddd X ddd": X digits -> 127
          for (size_t k = 0; k + 7 < m; k++) {
            if (inner[k] == 'U' && digits3(inner + k + 1) && inner[k + 4] == 'X' && digits3(inner + k + 5)) {
              inner[k + 5] = '1';
              inner[k + 6] = '2';
              inner[k + 7] = '7';
              break;
            }
          }
        }
        if (drive || command) {
          size_t w = rebuildPacket(inner, m, out + o, cap - o);
          if (w == 0) return 0;
          o += w;
        } else {
          if (o + n > cap) return 0;
          memcpy(out + o, b + i, n);
          o += n;
        }
        i += n;
        continue;
      }
    }
    if (o >= cap) return 0;
    out[o++] = b[i++];
  }
  return o;
}

// X in the burst's last command frame ("U ddd X ddd Y"), or -1.
int burstX(const uint8_t *b, size_t len) {
  int x = -1;
  for (size_t k = 0; k + 8 < len; k++) {
    if (b[k] == 'U' && digits3(b + k + 1) && b[k + 4] == 'X' && digits3(b + k + 5) && b[k + 8] == 'Y')
      x = (b[k + 5] - '0') * 100 + (b[k + 6] - '0') * 10 + (b[k + 7] - '0');
  }
  return x;
}

bool driveLockSelfTest() {
  for (int v = 0; v < DRIVE_LOCK_VECTOR_COUNT; v++) {
    const DriveLockVector &t = DRIVE_LOCK_VECTORS[v];
    size_t n = centreX(t.in, t.inLen, lockBuf, sizeof(lockBuf));
    if (n != t.outLen || memcmp(lockBuf, t.out, n) != 0) {
      Serial.printf("# DRIVE LOCK SELF-TEST FAILED (vector %d): lock off, OCU bytes pass unchanged\r\n", v);
      return false;
    }
  }
  if (burstX(DRIVE_LOCK_VECTORS[0].in, DRIVE_LOCK_VECTORS[0].inLen) != 39) {
    Serial.print("# DRIVE LOCK SELF-TEST FAILED (burstX): lock off, OCU bytes pass unchanged\r\n");
    return false;
  }
  Serial.printf("# drive lock self-test ok (%d vectors)\r\n", DRIVE_LOCK_VECTOR_COUNT);
  return true;
}

// Called with every OCU burst: unlock once the stick reads centred.
void driveLockSee(int x) {
  if (x < 0) return;
  lastOcuFrameMs = millis();
  if (!driveLocked) return;
  if (abs(x - 127) <= DRIVE_UNLOCK_BAND) {
    driveLocked = false;
    if (driveLockAnnounced) announce("\r\n# OCU DRIVE UNLOCKED (stick centred)\r\n");
    driveLockAnnounced = false;
  } else if (!driveLockAnnounced && driveLockOk) {
    char line[112];
    snprintf(line, sizeof(line), "\r\n# OCU DRIVE LOCKED: OCU sends X%03d with the stick untouched; "
             "turn held at 127 until the stick is moved\r\n", x);
    announce(line);
    driveLockAnnounced = true;
  }
}

// One command frame: true if the operator is touching something.
bool frameActive(const uint8_t *f, size_t n) {
  int val[26];
  bool have[26] = {false};
  for (size_t i = 0; i < n;) {
    char c = (char)f[i++];
    if (c < 'A' || c > 'Z') continue;
    int v = 0, digits = 0;
    while (i < n && f[i] >= '0' && f[i] <= '9' && digits < 6) { v = v * 10 + (f[i++] - '0'); digits++; }
    if (digits) { val[c - 'A'] = v; have[c - 'A'] = true; }
  }
  auto off = [&](char c, int rest) { return have[c - 'A'] && abs(val[c - 'A'] - rest) > AXIS_DEADBAND; };

  bool active = off('Y', 127) || off('J', 127) || off('K', 127) || off('A', 127) || off('B', 127) || off('L', 127);
  if (have['E' - 'A'] && (val['E' - 'A'] & (128 | 256 | 1024))) active = true;   // gripper open/close, lights
  if (have['C' - 'A']) { if (lastC >= 0 && val['C' - 'A'] != lastC) active = true; lastC = val['C' - 'A']; }
  if (have['D' - 'A']) { if (lastD >= 0 && val['D' - 'A'] != lastD) active = true; lastD = val['D' - 'A']; }
  if (have['X' - 'A']) {
    if (xRest < 0) {
      if (!active) {
        xRest = val['X' - 'A'];
        Serial.printf("\r\n# OCU X rest = %d\r\n", xRest);
      }
    } else {
      int x = val['X' - 'A'];
      if (abs(x - 127) > X_DEADBAND && abs(x - xRest) > X_DEADBAND) active = true;
    }
  }
  return active;
}

// Scans a burst for command packets. Returns -1 if none, else 1 if any one is active, 0 if all at rest.
int burstActive(const uint8_t *b, size_t len) {
  int result = -1;
  for (size_t i = 0; i + 4 <= len; i++) {
    if (b[i] != 0x2A) continue;
    size_t n = b[i + 1];
    if (n < 20 || i + n > len) continue;
    if (crc16Xmodem(b + i + 1, n - 3) != (uint16_t)((b[i + n - 2] << 8) | b[i + n - 1])) continue;
    uint8_t inner[256];
    size_t m = 0;
    for (size_t k = i + 2; k < i + n - 2 && m < sizeof(inner); k++) {
      if (b[k] == 0x5C && k + 1 < i + n - 2 && b[k + 1] == 0x2A) k++;   // 5C 2A = escaped 2A
      inner[m++] = b[k];
    }
    // inner: 0B 01 | type(4) | 02 02 01 20 | 01 01 | payload len(2, LE) | counter(2) | payload
    if (m > 16 && inner[2] == 0x94 && inner[3] == 0x04 && inner[4] == 0x01 && inner[5] == 0x07) {
      bool a = frameActive(inner + 16, m - 16);
      result = (result == 1 || a) ? 1 : 0;
    }
    i += n - 1;
  }
  return result;
}

void btOnConnect(const BTAddress &addr) {
  String s = addr.toString();
  s.toLowerCase();
  strncpy(btPeer, s.c_str(), sizeof(btPeer) - 1);
  btPeer[sizeof(btPeer) - 1] = 0;
  btConnected = true;
  btKick = true;
}

void btOnDisconnect(const BTAddress &) {
  btConnected = false;
  btKick = true;
}

bool peerAllowed() {
  if (ALLOWED_COUNT == 0) return true;
  for (int i = 0; i < ALLOWED_COUNT; i++) {
    if (!strcasecmp(ALLOWED[i], btPeer)) return true;
  }
  return false;
}

void handleBtEvents() {
  if (!btKick) return;
  btKick = false;
  if (btConnected) {
    if (!peerAllowed()) {
      Serial.printf("# BT REJECTED %s\r\n", btPeer);
      btAccepted = false;
      SerialBT.disconnect();
      return;
    }
    btAccepted = true;
    Serial.printf("# BT CONNECTED %s%s\r\n", btPeer, ALLOWED_COUNT ? "" : " (allow-list empty: anyone may connect)");
  } else {
    btAccepted = false;
    Serial.print("# BT DISCONNECTED\r\n");
  }
}

// Lines the laptop program acts on (SOURCE, OCU OVERRIDE, OCU RELEASED) go to USB and to an
// accepted Bluetooth peer, so the laptop's executive hears an override on either link.
void announce(const char *line) {
  Serial.print(line);
  if (btAccepted) SerialBT.print(line);
}

void setSource(Source s) {
  if (s == source) return;
  source = s;
  announce(s == SRC_OCU ? "\r\n# SOURCE OCU\r\n" : "\r\n# SOURCE LAPTOP\r\n");
}

// Laptop bytes go straight to the radio (the laptop builds whole packets itself).
void pumpLaptop(Stream &from, uint8_t *buf, size_t size) {
  int n;
  while ((n = from.available()) > 0) {
    n = from.readBytes(buf, min((size_t)n, size));
    lastLaptopMs = millis();
    if (ocuOverride) continue;   // operator has the radio: laptop bytes are dropped
    // Switching to the laptop: any OCU burst still being collected is dropped below, and every
    // OCU burst already written is complete, so the two never interleave.
    setSource(SRC_LAPTOP);
    Radio.write(buf, n);
  }
}

// OCU bytes are collected into bursts and written whole, only while the OCU has the radio.
void pumpOcu() {
  while (Ocu.available() > 0) {
    int b = Ocu.read();
    if (ocuLen < sizeof(ocuBuf)) ocuBuf[ocuLen++] = (uint8_t)b;
    ocuLastByteUs = micros();
  }
  bool full = ocuLen == sizeof(ocuBuf);
  if (ocuLen > 0 && (full || micros() - ocuLastByteUs >= OCU_GAP_US)) {
    int act = burstActive(ocuBuf, ocuLen);
    driveLockSee(burstX(ocuBuf, ocuLen));
    if (act == 1) {
      ocuLastActiveMs = millis();
      if (!ocuOverride && source == SRC_LAPTOP) {
        announce("\r\n# OCU OVERRIDE\r\n");
        ocuOverride = true;
        setSource(SRC_OCU);   // this burst (the operator's) goes out below
      }
    }
    if (source == SRC_OCU) {
      size_t n = (driveLocked && driveLockOk) ? centreX(ocuBuf, ocuLen, lockBuf, sizeof(lockBuf)) : 0;
      if (n) Radio.write(lockBuf, n);
      else Radio.write(ocuBuf, ocuLen);
      ocuBursts++;
    } else {
      ocuDropped++;
    }
    ocuLen = 0;
  }
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(USB_BAUD);
  Radio.begin(RADIO_BAUD, SERIAL_8N1, PIN_RADIO_RX, PIN_RADIO_TX, true);   // true = inverted (RS-232 sense)
  Ocu.begin(RADIO_BAUD, SERIAL_8N1, PIN_OCU_RX, PIN_UNUSED_TX1, true);
  // The UART driver turns on the RX pins' internal pull-up (~45k to 3V3). With the resistor networks
  // that lifts idle from ~0.4 V to ~1.0 V, close to the input's "low" limit. Turn it off.
  gpio_pullup_dis((gpio_num_t)PIN_RADIO_RX);
  gpio_pullup_dis((gpio_num_t)PIN_OCU_RX);
  SerialBT.onConnect(btOnConnect);
  SerialBT.onDisconnect(btOnDisconnect);
  SerialBT.begin(DEVICE_NAME);
  delay(200);
  Serial.printf("# ocu passthrough %s: OCU (D4) or laptop -> radio %lu baud, inverted%s\r\n", DEVICE_NAME,
                (unsigned long)RADIO_BAUD,
#ifdef NO_SECRETS
                ", NO secrets.h: anyone may connect over Bluetooth"
#else
                ""
#endif
  );
  driveLockOk = driveLockSelfTest();
  Serial.print("# SOURCE OCU\r\n");
}

void loop() {
  static uint8_t buf[256];
  handleBtEvents();

  // Telemetry from the radio -> laptop (USB and Bluetooth).
  int n;
  while ((n = Radio.available()) > 0) {
    n = Radio.readBytes(buf, min((size_t)n, sizeof(buf)));
    Serial.write(buf, n);
    if (btAccepted) SerialBT.write(buf, n);
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));   // blinks with telemetry
  }

  pumpLaptop(Serial, buf, sizeof(buf));
  if (btAccepted) pumpLaptop(SerialBT, buf, sizeof(buf));
  else while (SerialBT.available()) SerialBT.read();   // not accepted: drop

  if (source == SRC_LAPTOP && millis() - lastLaptopMs >= LAPTOP_HOLD_MS) setSource(SRC_OCU);
  if (ocuOverride && millis() - ocuLastActiveMs >= OCU_HOLD_MS) {
    ocuOverride = false;
    announce("\r\n# OCU RELEASED (laptop may drive again)\r\n");
  }

  pumpOcu();
  if (!driveLocked && lastOcuFrameMs && millis() - lastOcuFrameMs > OCU_SILENT_RELOCK_MS) {
    driveLocked = true;               // the OCU went quiet (off, or lost link): its puck may be stuck again
    Serial.print("\r\n# OCU silent: drive lock re-armed\r\n");
  }
}
