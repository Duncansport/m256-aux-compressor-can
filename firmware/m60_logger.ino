// m60_logger.ino - listen-only CAN logger for capturing the M256 engine computer
// talking to the electric auxiliary compressor (M60/1) on a real car.
//
// Hardware: Teensy 4.1 on the triple-CAN board, CAN3 (FD port) back-probed onto
// CAN I at the M60/1 connector, common ground. NO terminator on the car (the car's
// bus is already terminated) - remove the bench 120 ohm resistor.
//
// - LISTEN-ONLY: never transmits, never ACKs. Safe on a running car.
// - Receives classic CAN and CAN FD (500k nominal / 2M data by default).
// - Frames are captured in the receive interrupt with a microsecond timestamp,
//   buffered in RAM, and written to the SD card in the background.
// - New file every boot: CAN000.CSV, CAN001.CSV, ...  Flushed every second, so
//   pulling power loses at most ~1 s.
// - No SD card? It streams the same CSV over USB instead.
// - Marks: type a line in the serial monitor (e.g. "xentry test start") or
//   short pin 2 to GND (a pushbutton) to drop a MARK line into the log.
// - BENCH ONLY: type "!bench" to switch to ACK mode. A two-node bench (Teensy +
//   compressor) needs someone to ACK or no frame ever completes. Never use this
//   on the car. "!listen" switches back. Every boot starts in listen-only.
// - "!sdinfo" shows card size/usage. "!format yes" ERASES and formats the card
//   (FAT32/exFAT chosen automatically), then starts a new log file.
// - LED: slow blink = logging, fast blink = SD problem, LED solid on = buffer full.
//
// CSV columns:  us,id,ext,fd,brs,len,data
//   us   = microseconds since boot   id = hex   data = hex bytes, space separated
// MARK lines:   us,MARK,text

#include <FlexCAN_T4.h>
#include <SD.h>

// ---------------------------------------------------------------- settings
const uint32_t NOMINAL_RATE = 500000;   // CAN I: 500k (confirmed on the bench)
const uint32_t DATA_RATE    = 2000000;  // only used if FD frames with BRS appear
const uint8_t  MARK_PIN     = 2;        // pushbutton to GND
const uint8_t  LED          = 13;

FlexCAN_T4FD<CAN3, RX_SIZE_16, TX_SIZE_16> can;

// ---------------------------------------------------------------- frame ring buffer
struct Rec {
  uint32_t us;
  uint32_t id;
  uint8_t flags;   // bit0 ext, bit1 fd, bit2 brs, bit3 overrun
  uint8_t len;
  uint8_t data[64];
};
const uint32_t RING = 4096;             // ~300 KB in RAM2
DMAMEM Rec ring[RING];
volatile uint32_t head = 0, tail = 0, dropped = 0, total = 0;

void onFrame(const CANFD_message_t &m) {   // runs in the CAN interrupt
  uint32_t next = (head + 1) % RING;
  if (next == tail) { dropped++; return; }
  Rec &r = ring[head];
  r.us = micros();
  r.id = m.id;
  r.flags = (m.flags.extended ? 1 : 0) | (m.edl ? 2 : 0) | (m.brs ? 4 : 0) | (m.flags.overrun ? 8 : 0);
  r.len = m.len > 64 ? 64 : m.len;
  memcpy(r.data, m.buf, r.len);
  head = next;
  total++;
}

// ---------------------------------------------------------------- output
File logFile;
bool sdOK = false;
char fileName[16] = "";
char out[16384];
uint32_t outLen = 0;
uint32_t lastFlush = 0;

void emit(const char *s, uint32_t n) {
  if (!sdOK) { Serial.write(s, n); return; }
  if (outLen + n > sizeof(out)) { logFile.write(out, outLen); outLen = 0; }
  memcpy(out + outLen, s, n); outLen += n;
  if (outLen > 8192) { logFile.write(out, outLen); outLen = 0; }
}

void flushOut() {
  if (!sdOK) return;
  if (outLen) { logFile.write(out, outLen); outLen = 0; }
  logFile.flush();
}

static const char HEXC[] = "0123456789ABCDEF";

void writeRec(const Rec &r) {
  char line[256]; uint32_t n = 0;
  n += snprintf(line + n, sizeof(line) - n, "%lu,%lX,%u,%u,%u,%u,",
                (unsigned long)r.us, (unsigned long)r.id,
                r.flags & 1, (r.flags >> 1) & 1, (r.flags >> 2) & 1, r.len);
  for (uint8_t i = 0; i < r.len; i++) {
    line[n++] = HEXC[r.data[i] >> 4]; line[n++] = HEXC[r.data[i] & 0xF];
    if (i + 1 < r.len) line[n++] = ' ';
  }
  if (r.flags & 8) { memcpy(line + n, ",OVR", 4); n += 4; }
  line[n++] = '\n';
  emit(line, n);
}

void writeMark(const char *text) {
  char line[160];
  int n = snprintf(line, sizeof(line), "%lu,MARK,%s\n", (unsigned long)micros(), text);
  emit(line, n);
  flushOut();
  if (sdOK) { Serial.print("# MARK: "); Serial.println(text); }
}

// ---------------------------------------------------------------- setup
void setupSD() {
  if (!SD.begin(BUILTIN_SDCARD)) { sdOK = false; return; }
  for (int i = 0; i < 1000; i++) {
    snprintf(fileName, sizeof(fileName), "CAN%03d.CSV", i);
    if (!SD.exists(fileName)) break;
  }
  logFile = SD.open(fileName, FILE_WRITE);
  sdOK = (bool)logFile;
}

bool benchAck = false;

void setupCAN() {
  can.begin();
  can.setRegions(64);
  CANFD_timings_t cfg;
  cfg.clock = CLK_40MHz;
  cfg.baudrate = NOMINAL_RATE;
  cfg.baudrateFD = DATA_RATE;
  cfg.propdelay = 190;
  cfg.bus_length = 1;
  cfg.sample = 75;
  can.setBaudRate(cfg, benchAck ? TX : LISTEN_ONLY);
  can.onReceive(onFrame);
  can.enableMBInterrupts();
}

void setup() {
  pinMode(LED, OUTPUT);
  pinMode(MARK_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) {}

  setupSD();
  setupCAN();

  char hdr[200];
  int n = snprintf(hdr, sizeof(hdr),
    "# m60_logger CAN3 listen-only %lu/%lu  file=%s\nus,id,ext,fd,brs,len,data\n",
    (unsigned long)NOMINAL_RATE, (unsigned long)DATA_RATE, sdOK ? fileName : "(USB)");
  emit(hdr, n);
  flushOut();
  if (sdOK) { Serial.print("# logging to SD: "); Serial.println(fileName); }
  else Serial.println("# no SD card - streaming CSV over USB");
}

// ---------------------------------------------------------------- loop
String cmd;
uint32_t lastStatus = 0, lastBlink = 0, markCount = 0, lastMarkMs = 0;
bool ledState = false;

void loop() {
  // drain the ring buffer to the output
  uint32_t budget = 256;
  while (tail != head && budget--) {
    writeRec(ring[tail]);
    tail = (tail + 1) % RING;
  }

  uint32_t now = millis();
  if (sdOK && now - lastFlush >= 1000) { flushOut(); lastFlush = now; }

  // marks from serial
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      cmd.trim();
      if (cmd == "!sdinfo") {
        if (!SD.mediaPresent()) Serial.println("# no card detected");
        else {
          Serial.print("# card present, size MB: "); Serial.print((uint32_t)(SD.totalSize() / 1048576));
          Serial.print("  used MB: "); Serial.print((uint32_t)(SD.usedSize() / 1048576));
          Serial.print("  logging: "); Serial.println(sdOK ? fileName : "no (not mounted)");
        }
      } else if (cmd == "!format yes") {
        Serial.println("# formatting card - this erases everything on it...");
        if (sdOK) { logFile.close(); sdOK = false; }
        bool ok = SD.format(0, '.', Serial);
        Serial.println(ok ? "\n# format OK" : "\n# format FAILED");
        setupSD();
        if (sdOK) { Serial.print("# logging to SD: "); Serial.println(fileName);
                    const char *h = "us,id,ext,fd,brs,len,data\n"; emit(h, strlen(h)); flushOut(); }
      } else if (cmd == "!bench" || cmd == "!listen") {
        benchAck = (cmd == "!bench");
        setupCAN();
        writeMark(benchAck ? "mode ACK (bench only)" : "mode listen-only");
      } else if (cmd.length()) writeMark(cmd.c_str());
      cmd = "";
    }
    else if (cmd.length() < 120) cmd += c;
  }
  // marks from the button (debounced)
  if (digitalReadFast(MARK_PIN) == LOW && now - lastMarkMs > 500) {
    lastMarkMs = now; char t[24]; snprintf(t, sizeof(t), "button %lu", (unsigned long)++markCount); writeMark(t);
  }

  // LED
  uint32_t used = (head + RING - tail) % RING;
  uint32_t period = !sdOK ? 100 : 500;
  if (used > RING * 9 / 10) digitalWriteFast(LED, HIGH);
  else if (now - lastBlink >= period) { lastBlink = now; ledState = !ledState; digitalWriteFast(LED, ledState); }

  // status line to USB every 2 s (SD mode only, so USB streaming stays pure CSV)
  if (sdOK && now - lastStatus >= 2000) {
    lastStatus = now;
    Serial.print("# frames="); Serial.print(total);
    Serial.print(" dropped="); Serial.print(dropped);
    Serial.print(" buffered="); Serial.print(used);
    Serial.print(" file="); Serial.println(fileName);
  }
}
