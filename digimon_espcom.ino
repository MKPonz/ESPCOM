// ESPCom -- ESP32 A-Com for Digimon virtual pets, controlled over Bluetooth LE
// by the VitalLink Android app (or over USB serial).
//
// Protocol timings and packet handling are ported from the DMComm project by
// BladeSabre (MIT): "V" for 2-prong classic toys (DM20, D-3, DMOG) and
// "C" for the Color series (Digimon Color, Pendulum Color, D-3/D-Ark Color).
//
// v0.2.0 removes WiFi, the web page and the wificom.dev / MQTT connection.

#include <Arduino.h>
#include <esp_arduino_version.h>

// Arduino-ESP32 core 4.x ships a ready-made Nordic UART stream (BLEStream);
// core 2.x/3.x use the classic BLEDevice API. Both expose the same service.
#if ESP_ARDUINO_VERSION_MAJOR >= 4
#define ESPCOM_BLE_STREAM 1
#include <BLE.h>
#else
#define ESPCOM_BLE_STREAM 0
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#endif

#define ESPCOM_VERSION "0.2.1"
#define BLE_NAME       "ESPCom"

// Nordic UART Service. The app writes command lines to RX and gets output on TX.
#define UART_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// How often an active DigiROM is retried until it is paused.
#define DIGIROM_LOOP_MS 3000

static const int  SIGNAL_PIN  = 33;   // ADC1-capable; see README for the circuit
static const long SERIAL_BAUD = 115200;

// Declared before any function so the Arduino build's generated prototypes can use it.
struct Segment {
  uint16_t bits;
  uint16_t copyMask;
  uint16_t invertMask;
  int      checksumTarget;
  int      checkDigitPos;
};

// ---------------------------------------------------------------------------
// Output: every line goes to USB serial and, when connected, to Bluetooth.
// ---------------------------------------------------------------------------

#if ESPCOM_BLE_STREAM
static BLEStream bleSerial(512);

static void bleWrite(const String &line) {
  if (!bleSerial.isConnected()) return;
  String payload = line + "\n";
  bleSerial.write((const uint8_t *)payload.c_str(), payload.length()); // chunked to the MTU
}
#else
static BLECharacteristic *txChar = nullptr;
static volatile bool bleConnected = false;

static void bleWrite(const String &line) {
  if (!bleConnected || txChar == nullptr) return;
  String payload = line + "\n";
  // 20-byte chunks always fit, whatever MTU the phone negotiated.
  for (unsigned int i = 0; i < payload.length(); i += 20) {
    String chunk = payload.substring(i, min((unsigned int)payload.length(), i + 20));
    txChar->setValue((uint8_t *)chunk.c_str(), chunk.length());
    txChar->notify();
    delay(4);
  }
}
#endif

static void out(const String &line) {
  Serial.print(line);
  Serial.print("\r\n");
  bleWrite(line);
}

static void outf(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  out(String(buf));
}

// ---------------------------------------------------------------------------
// Line control
// ---------------------------------------------------------------------------

static inline void driveIdle()   { pinMode(SIGNAL_PIN, OUTPUT); digitalWrite(SIGNAL_PIN, HIGH); }
static inline void driveActive() { pinMode(SIGNAL_PIN, OUTPUT); digitalWrite(SIGNAL_PIN, LOW); }
static inline void releaseLine() { pinMode(SIGNAL_PIN, INPUT); }
static inline bool lineHigh()    { return digitalRead(SIGNAL_PIN) == HIGH; }

// Busy-waits for bit timings. Only the long pre-active pulses (40 ms and more,
// with wide tolerances) use delay(), which can yield to other tasks.
static void holdUs(uint32_t us) {
  if (us >= 20000) {
    delay(us / 1000);
    delayMicroseconds(us % 1000);
  } else {
    delayMicroseconds(us);
  }
}

static uint32_t measurePulse(bool level, uint32_t timeoutUs) {
  uint32_t start = micros();
  while (lineHigh() == level) {
    if (micros() - start > timeoutUs) return 0;
  }
  return micros() - start;
}

static bool waitFor(bool level, uint32_t timeoutUs) {
  uint32_t start = micros();
  while (lineHigh() != level) {
    if (micros() - start > timeoutUs) return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// "V" classic 2-prong protocol (DMComm ClassicParams "V"). Bit 0 idle is
// 850us, matching DMComm's timing relaxed for the US D-3 Ver.1.
// ---------------------------------------------------------------------------

namespace VSig {
  const uint32_t PRE_IDLE_SEND = 3000, PRE_ACTIVE_MIN = 40000, PRE_ACTIVE_SEND = 59000;
  const uint32_t START_IDLE_MIN = 1500, START_IDLE_SEND = 2083, START_IDLE_MAX = 2500;
  const uint32_t START_ACTIVE_MIN = 600, START_ACTIVE_SEND = 917, START_ACTIVE_MAX = 1400;
  const uint32_t BIT_IDLE_MIN = 700, BIT0_IDLE_SEND = 850, BIT_IDLE_THRESHOLD = 1800,
                 BIT1_IDLE_SEND = 2667, BIT_IDLE_MAX = 3400;
  const uint32_t BIT_ACTIVE_MIN = 1000, BIT1_ACTIVE_SEND = 1667, BIT0_ACTIVE_SEND = 3167,
                 BIT_ACTIVE_MAX = 4000;
  const uint32_t COOLDOWN_SEND = 400, REPLY_TIMEOUT_MS = 100;
}

void sendPacketV(uint16_t bits) {
  driveIdle();
  holdUs(VSig::PRE_IDLE_SEND);
  driveActive();
  holdUs(VSig::PRE_ACTIVE_SEND);
  driveIdle();
  delayMicroseconds(VSig::START_IDLE_SEND);
  driveActive();
  delayMicroseconds(VSig::START_ACTIVE_SEND);
  for (int i = 0; i < 16; i++) {
    bool one = bits & 1;
    driveIdle();
    holdUs(one ? VSig::BIT1_IDLE_SEND : VSig::BIT0_IDLE_SEND);
    driveActive();
    holdUs(one ? VSig::BIT1_ACTIVE_SEND : VSig::BIT0_ACTIVE_SEND);
    bits >>= 1;
  }
  driveIdle();
  delayMicroseconds(VSig::COOLDOWN_SEND);
  releaseLine();
}

bool receivePacketV(uint16_t *outBits, uint32_t timeoutMs, const char **err) {
  releaseLine();
  if (!waitFor(false, timeoutMs * 1000UL)) { *err = "no activity"; return false; }
  uint32_t t = measurePulse(false, 200000);
  if (t < VSig::PRE_ACTIVE_MIN) { *err = "pre_active too short"; return false; }
  t = measurePulse(true, 10000);
  if (t < VSig::START_IDLE_MIN || t > VSig::START_IDLE_MAX) { *err = "bad start_idle"; return false; }
  t = measurePulse(false, 10000);
  if (t < VSig::START_ACTIVE_MIN || t > VSig::START_ACTIVE_MAX) { *err = "bad start_active"; return false; }
  uint16_t result = 0;
  for (int i = 0; i < 16; i++) {
    t = measurePulse(true, 10000);
    if (t < VSig::BIT_IDLE_MIN || t > VSig::BIT_IDLE_MAX) { *err = "bad bit_idle"; return false; }
    result >>= 1;
    if (t > VSig::BIT_IDLE_THRESHOLD) result |= 0x8000;
    t = measurePulse(false, 10000);
    if (i < 15 && (t < VSig::BIT_ACTIVE_MIN || t > VSig::BIT_ACTIVE_MAX)) { *err = "bad bit_active"; return false; }
  }
  *outBits = result;
  return true;
}

// ---------------------------------------------------------------------------
// "C" Color protocol (DMComm ColorParams). A packet is 8 words; each bit is a
// 500us idle followed by a 1500us (1) or 500us (0) active pulse.
// ---------------------------------------------------------------------------

namespace CSig {
  const uint32_t PRE_IDLE_SEND = 1000, PRE_ACTIVE_MIN = 65535, PRE_ACTIVE_SEND = 150000;
  const uint32_t BIT_IDLE_MIN = 200, BIT_IDLE_SEND = 500, BIT_IDLE_MAX = 700;
  const uint32_t BIT_ACTIVE_MIN = 200, BIT1_ACTIVE_SEND = 1500, BIT_ACTIVE_THRESHOLD = 1000,
                 BIT0_ACTIVE_SEND = 500, BIT_ACTIVE_MAX = 1700;
  const uint32_t COOLDOWN_SEND = 500, REPLY_TIMEOUT_MS = 200;
  const int WORDS = 8;
}

void sendPacketC(const uint16_t *words, int count) {
  driveIdle();
  holdUs(CSig::PRE_IDLE_SEND);
  driveActive();
  holdUs(CSig::PRE_ACTIVE_SEND);
  for (int w = 0; w < count; w++) {
    uint16_t bits = words[w];
    for (int i = 0; i < 16; i++) {
      driveIdle();
      delayMicroseconds(CSig::BIT_IDLE_SEND);
      driveActive();
      holdUs((bits & 1) ? CSig::BIT1_ACTIVE_SEND : CSig::BIT0_ACTIVE_SEND);
      bits >>= 1;
    }
  }
  driveIdle();
  delayMicroseconds(CSig::COOLDOWN_SEND);
  releaseLine();
}

bool receivePacketC(uint16_t *words, int count, uint32_t timeoutMs, const char **err) {
  releaseLine();
  if (!waitFor(false, timeoutMs * 1000UL)) { *err = "no activity"; return false; }
  uint32_t t = measurePulse(false, 400000);
  if (t < CSig::PRE_ACTIVE_MIN) { *err = "pre_active too short"; return false; }
  for (int w = 0; w < count; w++) {
    uint16_t result = 0;
    for (int i = 0; i < 16; i++) {
      t = measurePulse(true, 5000);
      if (t < CSig::BIT_IDLE_MIN || t > CSig::BIT_IDLE_MAX) { *err = "bad bit_idle"; return false; }
      t = measurePulse(false, 5000);
      if (t < CSig::BIT_ACTIVE_MIN || t > CSig::BIT_ACTIVE_MAX) { *err = "bad bit_active"; return false; }
      result >>= 1;
      if (t > CSig::BIT_ACTIVE_THRESHOLD) result |= 0x8000;
    }
    words[w] = result;
  }
  return true;
}

// ---------------------------------------------------------------------------
// DigiROMs
//
// V1-XXXX-XXXX...   ESPCom sends first.   V2-...  the toy sends first.
//   Each segment is 4 hex digits. A digit prefixed with ^ copies (^0) or
//   inverts (^F) the matching bits of the last received packet, and @N marks
//   the check digit that brings the running checksum to N (DMComm syntax).
// C1-<8 words>...   Color protocol, ESPCom first.  C2-...  the toy sends first.
//   Each segment is 8 words of 4 hex digits; ____ copies the received word
//   at that position and ++++ is the sum of the earlier words in the packet.
// ---------------------------------------------------------------------------

// (struct Segment is declared near the top of the file.)

static int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool parseSegmentV(const String &text, Segment *seg) {
  seg->bits = 0; seg->copyMask = 0; seg->invertMask = 0;
  seg->checksumTarget = -1; seg->checkDigitPos = 12;
  int cursor = 0;
  for (int i = 0; i < 4; i++) {
    int lsbPos = 12 - (i * 4);
    seg->bits <<= 4;
    if (cursor >= (int)text.length()) return false;
    char marker = text[cursor];
    if (marker == '@' || marker == '^') {
      cursor++;
      if (cursor >= (int)text.length()) return false;
    }
    int digit = hexDigit(text[cursor]);
    if (digit < 0) return false;
    if (marker == '@') {
      seg->checksumTarget = digit;
      seg->checkDigitPos = lsbPos;
    } else if (marker == '^') {
      seg->copyMask   |= (uint16_t)((~digit & 0xF) << lsbPos);
      seg->invertMask |= (uint16_t)(digit << lsbPos);
    } else {
      seg->bits |= digit;
    }
    cursor++;
  }
  return cursor == (int)text.length();
}

static uint16_t buildSendBits(const Segment &c, uint16_t received, uint32_t *checksum) {
  uint16_t bits = c.bits;
  bits &= ~c.copyMask;
  bits |= c.copyMask & received;
  bits &= ~c.invertMask;
  bits |= c.invertMask & (uint16_t)~received;
  if (c.checksumTarget >= 0) bits &= ~(uint16_t)(0xF << c.checkDigitPos);
  for (int i = 0; i < 4; i++) *checksum += (uint32_t)(bits >> (4 * i));
  *checksum %= 16;
  if (c.checksumTarget >= 0) {
    int checkDigit = (c.checksumTarget - (int)(*checksum)) & 0xF;
    bits |= (uint16_t)(checkDigit << c.checkDigitPos);
    *checksum = (uint32_t)c.checksumTarget;
  }
  return bits;
}

// Splits "X1-AAAA-BBBB" into its segments after the first dash.
static int splitSegments(const String &line, String *parts, int maxParts) {
  int n = 0;
  int pos = line.indexOf('-');
  if (pos < 0) return 0;
  pos++;
  while (pos <= (int)line.length() && n < maxParts) {
    int next = line.indexOf('-', pos);
    String tok = (next < 0) ? line.substring(pos) : line.substring(pos, next);
    tok.trim();
    if (tok.length() > 0) parts[n++] = tok;
    if (next < 0) break;
    pos = next + 1;
  }
  return n;
}

static String executeV(const String &line, int turn) {
  String parts[24];
  int n = splitSegments(line, parts, 24);
  String result = "";
  char buf[16];
  uint32_t checksum = 0;
  uint16_t lastReceived = 0, got;
  const char *err = "unknown";

  if (turn == 2) {
    if (!receivePacketV(&got, 5000, &err)) return "t";
    snprintf(buf, sizeof(buf), "r:%04X ", got);
    result += buf;
    lastReceived = got;
  }
  for (int i = 0; i < n; i++) {
    Segment seg;
    if (!parseSegmentV(parts[i], &seg)) return result + "error: bad segment " + parts[i];
    uint16_t val = buildSendBits(seg, lastReceived, &checksum);
    snprintf(buf, sizeof(buf), "s:%04X ", val);
    result += buf;
    sendPacketV(val);
    if (!receivePacketV(&got, VSig::REPLY_TIMEOUT_MS, &err)) return result + "t";
    snprintf(buf, sizeof(buf), "r:%04X ", got);
    result += buf;
    lastReceived = got;
  }
  return result + "t";
}

static String wordsToHex(const uint16_t *w, int count) {
  String s = "";
  char buf[6];
  for (int i = 0; i < count; i++) { snprintf(buf, sizeof(buf), "%04X", w[i]); s += buf; }
  return s;
}

static String executeC(const String &line, int turn) {
  String parts[8];
  int n = splitSegments(line, parts, 8);
  String result = "";
  uint16_t received[CSig::WORDS] = {0};
  uint16_t toSend[CSig::WORDS];
  const char *err = "unknown";

  if (turn == 2) {
    if (!receivePacketC(received, CSig::WORDS, 5000, &err)) return "t";
    result += "r:" + wordsToHex(received, CSig::WORDS) + " ";
  }
  for (int p = 0; p < n; p++) {
    const String &seg = parts[p];
    if (seg.length() != 4 * CSig::WORDS) return result + "error: color segments need 8 words";
    uint32_t sum = 0;
    for (int w = 0; w < CSig::WORDS; w++) {
      String item = seg.substring(w * 4, w * 4 + 4);
      uint16_t value;
      if (item == "++++") {
        value = (uint16_t)(sum & 0xFFFF);
      } else if (item == "____") {
        value = received[w];
      } else {
        long v = strtol(item.c_str(), nullptr, 16);
        value = (uint16_t)v;
      }
      toSend[w] = value;
      sum += value;
    }
    result += "s:" + wordsToHex(toSend, CSig::WORDS) + " ";
    sendPacketC(toSend, CSig::WORDS);
    if (!receivePacketC(received, CSig::WORDS, CSig::REPLY_TIMEOUT_MS, &err)) return result + "t";
    result += "r:" + wordsToHex(received, CSig::WORDS) + " ";
  }
  return result + "t";
}

// Runs one attempt of a DigiROM and returns DMComm-style output.
static String executeDigiRom(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() < 2) return "error: empty DigiROM";
  char op = line[0];
  int turn = line[1] - '0';
  if (turn != 1 && turn != 2) return "error: turn must be 1 or 2";
  if (op == 'V') return executeV(line, turn);
  if (op == 'C') return executeC(line, turn);
  return "error: unsupported protocol " + String(op);
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

void runVoltageTest() {
  releaseLine();
  delay(5);
  bool digital = lineHigh();
  int raw = analogRead(SIGNAL_PIN);
  float volts = raw * 3.3f / 4095.0f;
  releaseLine();
  outf("Released line: %d raw (~%.2fV), digital reads %s", raw, volts, digital ? "HIGH" : "LOW");
  if (raw >= 4090)       out("ADC saturated. Increase R1 so the level drops below ~3.1V.");
  else if (!digital)     out("Below digital threshold. Decrease R1 to raise the idle level.");
  else                   out("Idle level looks usable.");
}

void captureAfterSend(uint16_t data, uint32_t captureMs) {
  outf("Sending 0x%04X, capturing %lums...", data, (unsigned long)captureMs);
  sendPacketV(data);
  uint32_t startUs = micros();
  uint32_t endMs = millis() + captureMs;
  bool last = lineHigh();
  int edges = 0;
  outf("t=0: %s", last ? "HIGH" : "LOW");
  while (millis() < endMs) {
    bool now = lineHigh();
    if (now != last) {
      outf("t=%luus -> %s", (unsigned long)(micros() - startUs), now ? "HIGH" : "LOW");
      last = now;
      if (++edges > 120) { out("(stopping, too many edges)"); break; }
    }
  }
  outf("Done. %d edges.", edges);
}

// ---------------------------------------------------------------------------
// Commands (identical over USB serial and Bluetooth)
// ---------------------------------------------------------------------------

static String activeDigiRom = "";
static uint32_t lastRun = 0;

static void printVersion() {
  out("name = \"espcom\"");
  out("version = \"" ESPCOM_VERSION "\"");
  out("protocols = \"V C\"");
  out("transport = \"ble serial\"");
}

static void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "t") { runVoltageTest(); return; }
  if (line == "c") { captureAfterSend(0xFC03, 300); return; }

  String upper = line;
  upper.toUpperCase();
  if (upper == "I") { printVersion(); return; }
  if (upper == "P") {
    activeDigiRom = "";
    out("paused");
    return;
  }

  char op = upper[0];
  if ((op == 'V' || op == 'C') && upper.length() > 1) {
    int turn = upper[1] - '0';
    if (turn != 1 && turn != 2) { outf("error: bad turn in %s", line.c_str()); return; }
    activeDigiRom = upper;
    lastRun = 0;
    outf("digirom %s", upper.c_str());
    return;
  }
  outf("error: unknown command %s", line.c_str());
}

static void digiRomLoop() {
  if (activeDigiRom.length() == 0) return;
  if (lastRun != 0 && millis() - lastRun < DIGIROM_LOOP_MS) return;
  lastRun = millis();
  String result = executeDigiRom(activeDigiRom);
  out(result);
}

// ---------------------------------------------------------------------------
// Bluetooth LE (Nordic UART Service)
// ---------------------------------------------------------------------------

#if ESPCOM_BLE_STREAM
static String bleRx = "";

static void startBle() {
  BTStatus status = bleSerial.begin(BLE_NAME);
  if (!status) out(String("error: bluetooth failed to start (") + status.toString() + ")");
}

static void pollBle() {
  while (bleSerial.available() > 0) {
    int c = bleSerial.read();
    if (c < 0) break;
    if (c == '\n') {
      handleLine(bleRx);
      bleRx = "";
    } else if (c != '\r' && bleRx.length() < 250) {
      bleRx += (char)c;
    }
  }
}
#else
// Written in the BLE task, consumed in loop().
static QueueHandle_t bleLines;
struct LineMsg { char text[200]; };
static String bleAssembly = "";

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { bleConnected = true; }
  void onDisconnect(BLEServer *server) override {
    bleConnected = false;
    bleAssembly = "";
    server->getAdvertising()->start();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto value = c->getValue();
    bleAssembly += String(value.c_str());
    int nl;
    while ((nl = bleAssembly.indexOf('\n')) >= 0) {
      String line = bleAssembly.substring(0, nl);
      bleAssembly = bleAssembly.substring(nl + 1);
      LineMsg msg;
      strncpy(msg.text, line.c_str(), sizeof(msg.text) - 1);
      msg.text[sizeof(msg.text) - 1] = 0;
      xQueueSend(bleLines, &msg, 0);
    }
  }
};

static void startBle() {
  bleLines = xQueueCreate(8, sizeof(LineMsg));
  BLEDevice::init(BLE_NAME);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(UART_SERVICE_UUID);
  txChar = service->createCharacteristic(UART_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  BLECharacteristic *rx = service->createCharacteristic(
      UART_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  service->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(UART_SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

static void pollBle() {
  LineMsg msg;
  while (xQueueReceive(bleLines, &msg, 0) == pdTRUE) handleLine(String(msg.text));
}
#endif

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  releaseLine();
  startBle();
  out("espcom " ESPCOM_VERSION " ready (bluetooth name " BLE_NAME ")");
}

void loop() {
  if (Serial.available()) handleLine(Serial.readStringUntil('\n'));
  pollBle();
  digiRomLoop();
}
