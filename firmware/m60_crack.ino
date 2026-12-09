// m60_crack.ino - Standalone Control & Battery Curve Mapper for Mercedes M256
// Electric Auxiliary Compressor (M60/1, BorgWarner 48V eBooster, A 256 090 27 00)
//
// Hardware: Teensy 4.1 on Copperhill triple-CAN board, CAN3 (500 kbps classic,
// pins RX=30 / TX=31) with 120 ohm terminator on bench (REMOVE 120R on car!).
//
// DECODED PROTOCOL SUMMARY (2026-12-08 live bench session):
// - 0x6D (8B, 10 ms, ME -> M60/1):
//     * bytes 2..3 (LE16): Target Speed + Fault Reset:
//         - 0x0000       = Standby / Stop (pre-arm >=300 ms before run; hold until spd==0 before contactor open!)
//         - 0x0004       = Software CAN Fault Reset (clears 0x6B byte1 0x80 FAULT80! when spd==0)
//         - ~0x0060      = Closed-loop minimum sustained speed floor (below ~0x0060 start-kicks & coasts)
//         - 0x0060..0x01xx+ = Driven closed-loop target speed (~250-300 rpm/count; map full top end on 48V battery!)
//     * bytes 0, 1, 4, 5, byte 6 high nibble: Swept 0x00..0xFF at 0x0060 & 0x0100; no current/ramp clamp found.
//       Implement soft-start & gentle decel by slew-limiting bytes 2..3 LE in the gateway!
//     * byte 6 low nibble: Rolling counter 0..14 (mod 15).
//     * byte 7: CRC-8 (poly 0x1D, init 0x05, xorout 0x00) over bytes 0..6.
// - 0x6B (8B, 10 ms, M60/1 -> ME):
//     * byte 0: bit6 (0x40)=0x6D missing (>120ms), bit1 (0x02)=48V UV, bit0 (0x01)=active/coasting
//     * byte 1: bit7 (0x80)=FAULT80! latched (trips >=55.5V regen OV or mid-spin timeout), bit6 (0x40)=no cmd since boot
//     * bytes 2..3 (BE16): Actual rotor speed raw
//     * bytes 4..5 (BE16): Current raw (~0.25 A/count DC or phase current)
//     * byte 7: Internal thermal estimate (raw - 40 C)
// - 0x17B (8B, 100 ms, M60/1 -> ME):
//     * byte 0: ASCII HW/SW/Part ID muxed by byte 1 (0x00..0x1F)
//     * byte 2: Inverter PCB temperature (raw - 40 C; 0x3F=23C, 0x40=24C, 0x42=26C)
//     * byte 3: 48V rail voltage (raw * 0.25 V)

#include <FlexCAN_T4.h>

FlexCAN_T4FD<CAN3, RX_SIZE_256, TX_SIZE_16> fd;

struct Rate { uint32_t nom; uint32_t data; };
const Rate SCAN_RATES[] = {
  {500000, 2000000}, {500000, 1000000}, {500000, 4000000}, {500000, 5000000},
  {1000000, 2000000}, {1000000, 4000000}, {1000000, 5000000},
  {250000, 1000000}, {250000, 2000000}, {125000, 1000000},
};
const uint8_t NUM_RATES = sizeof(SCAN_RATES) / sizeof(SCAN_RATES[0]);

uint32_t curNom = 500000, curData = 2000000;
bool txAsFD = false;
bool sniffing = false;
const uint8_t PAD = 0xAA;
uint8_t gOvTripRaw = 216; // 216 * 0.25 V = 54.00 V default overvoltage guard

uint8_t gCtrMod = 15;
uint8_t csCtr = 0;

// Forward declarations
void cmdStatusDecoded();
void cmdKwpDtc();
void cmdKwpClear(bool withReset);
void cmdFaultClear();
void cmdArmTest(uint32_t pulseMs);
void cmdKnock2(uint32_t pulseMs, bool nibbles);
void cmdSweep16(uint16_t startCmd, uint16_t endCmd, uint16_t stepCmd, uint32_t holdMs);
void cmdRun();
void cmdGo(uint32_t ms, const uint8_t *tpl);
void cmdLive(uint8_t *t);
void cmdKnock(uint32_t ms, bool solo, uint8_t val);
void cmdText17B();
void cmdSweep(uint32_t id, uint8_t svc, int hi);

// ---------------------------------------------------------------- per-ID stats
struct IdStat { uint32_t id; bool ext; uint32_t count; uint32_t firstMs, lastMs; uint8_t len; uint8_t data[64]; bool fd; };
IdStat stats[64];
uint8_t numStats = 0;

void resetStats() { numStats = 0; }

void noteFrame(const CANFD_message_t &m) {
  uint32_t now = millis();
  for (uint8_t i = 0; i < numStats; i++) {
    if (stats[i].id == m.id && stats[i].ext == m.flags.extended) {
      stats[i].count++; stats[i].lastMs = now; stats[i].len = m.len; stats[i].fd = m.edl;
      memcpy(stats[i].data, m.buf, m.len);
      return;
    }
  }
  if (numStats < 64) {
    IdStat &s = stats[numStats++];
    s.id = m.id; s.ext = m.flags.extended; s.count = 1; s.firstMs = s.lastMs = now;
    s.len = m.len; s.fd = m.edl; memcpy(s.data, m.buf, m.len);
  }
}

// ---------------------------------------------------------------- printing
void printHexByte(uint8_t b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
}

void printHex(const uint8_t *b, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    printHexByte(b[i]);
    if (i + 1 < n) Serial.print(' ');
  }
}

void printFrame(const char *tag, const CANFD_message_t &m) {
  Serial.print(tag); Serial.print(','); Serial.print(millis()); Serial.print(",0x");
  Serial.print(m.id, HEX); Serial.print(m.flags.extended ? ",EXT" : ",STD");
  Serial.print(m.edl ? ",FD" : ",CL"); Serial.print(m.brs ? ",BRS," : ",---,");
  Serial.print(m.len); Serial.print(','); printHex(m.buf, m.len); Serial.println();
}

void printErrors() {
  uint32_t ecr = FLEXCANb_ECR(CAN3);
  uint32_t esr = FLEXCANb_ESR1(CAN3);
  Serial.print("  TEC="); Serial.print(ecr & 0xFF);
  Serial.print(" REC="); Serial.print((ecr >> 8) & 0xFF);
  Serial.print(" state=");
  uint8_t flt = (esr >> 4) & 0x3;
  Serial.print(flt == 0 ? "active" : flt == 1 ? "passive" : "bus-off");
  if (esr & (1UL << 13)) Serial.print(" ACKERR");
  if (esr & (1UL << 12)) Serial.print(" CRCERR");
  if (esr & (1UL << 11)) Serial.print(" FRMERR");
  if (esr & (1UL << 10)) Serial.print(" STFERR");
  if (esr & (3UL << 14)) Serial.print(" BITERR");
  Serial.println();
}

bool setRate(uint32_t nom, uint32_t data) {
  fd.begin();
  fd.setRegions(64);
  CANFD_timings_t cfg;
  cfg.clock = CLK_40MHz;
  cfg.baudrate = nom;
  cfg.baudrateFD = data;
  cfg.propdelay = 190;
  cfg.bus_length = 1;
  cfg.sample = 75;
  bool ok = fd.setBaudRate(cfg, TX);
  curNom = nom; curData = data;
  (void)FLEXCANb_ESR1(CAN3);
  return ok;
}

void drain(uint32_t ms, bool print, const char *tag = "RX") {
  uint32_t t0 = millis();
  CANFD_message_t m;
  while (millis() - t0 < ms) {
    while (fd.read(m)) { noteFrame(m); if (print) printFrame(tag, m); }
  }
}

bool sendRaw(uint32_t id, bool ext, const uint8_t *d, uint8_t len) {
  CANFD_message_t m;
  m.id = id; m.flags.extended = ext;
  m.edl = txAsFD; m.brs = txAsFD;
  m.len = len;
  memcpy(m.buf, d, len);
  return fd.write(m);
}

void cmdStats() {
  Serial.println("# id, type, count, avg_interval_ms, last data");
  for (uint8_t i = 0; i < numStats; i++) {
    IdStat &s = stats[i];
    Serial.print("0x"); Serial.print(s.id, HEX); Serial.print(s.ext ? " EXT" : " STD");
    Serial.print(s.fd ? " FD " : " CL "); Serial.print(s.count); Serial.print(' ');
    Serial.print(s.count > 1 ? (s.lastMs - s.firstMs) / (s.count - 1) : 0); Serial.print("ms  ");
    printHex(s.data, s.len); Serial.println();
  }
}

// ---------------------------------------------------------------- ISO-TP / KWP2000
uint8_t udsBuf[512];
int udsLen = 0;
uint32_t udsRespId = 0;

int udsRequest(uint32_t reqId, bool ext, const uint8_t *p, uint8_t plen, uint32_t timeoutMs = 300) {
  if (plen > 7) return -1;
  uint8_t d[8]; memset(d, PAD, 8);
  d[0] = plen; memcpy(d + 1, p, plen);
  CANFD_message_t m;
  while (fd.read(m)) noteFrame(m);
  sendRaw(reqId, ext, d, 8);

  uint32_t t0 = millis();
  int total = -1; udsLen = 0; uint8_t nextSeq = 1;
  while (millis() - t0 < timeoutMs) {
    if (!fd.read(m)) continue;
    noteFrame(m);
    if (m.id == reqId || m.len < 2) continue;
    uint8_t pci = m.buf[0] >> 4;
    if (total < 0) {
      if (pci == 0 && (m.buf[0] & 0xF) > 0) {
        uint8_t n = m.buf[0] & 0xF;
        if (n > m.len - 1) continue;
        if (n >= 3 && m.buf[1] == 0x7F && m.buf[3] == 0x78) { t0 = millis(); timeoutMs = 2000; continue; }
        if (m.buf[1] != (p[0] + 0x40) && m.buf[1] != 0x7F) continue;
        memcpy(udsBuf, m.buf + 1, n); udsLen = n; udsRespId = m.id;
        return n;
      }
      if (pci == 1) {
        total = ((m.buf[0] & 0xF) << 8) | m.buf[1];
        if (m.buf[2] != (p[0] + 0x40)) { total = -1; continue; }
        if (total > (int)sizeof(udsBuf)) total = sizeof(udsBuf);
        memcpy(udsBuf, m.buf + 2, 6); udsLen = 6; udsRespId = m.id;
        uint8_t fc[8] = {0x30, 0x00, 0x00, PAD, PAD, PAD, PAD, PAD};
        sendRaw(reqId, ext, fc, 8);
        t0 = millis();
      }
    } else if (m.id == udsRespId && pci == 2 && (m.buf[0] & 0xF) == (nextSeq & 0xF)) {
      int n = min(7, total - udsLen);
      memcpy(udsBuf + udsLen, m.buf + 1, n); udsLen += n; nextSeq++;
      if (udsLen >= total) return udsLen;
      t0 = millis();
    }
  }
  return -1;
}

void printUds(int n) {
  if (n < 0) { Serial.println("  (no response)"); return; }
  Serial.print("  resp 0x"); Serial.print(udsRespId, HEX); Serial.print(": "); printHex(udsBuf, n);
  if (n >= 3 && udsBuf[0] == 0x7F) { Serial.print("  [NRC 0x"); Serial.print(udsBuf[2], HEX); Serial.print("]"); }
  Serial.println();
}

void cmdKwpDtc() {
  Serial.println("# kwpdtc on 0x7E6 (KWP2000 fault read):");
  const uint8_t s81[] = {0x10, 0x81};
  const uint8_t r13[] = {0x13};
  Serial.print("  10 81 -> "); printUds(udsRequest(0x7E6, false, s81, 2, 300));
  Serial.print("  13    -> "); printUds(udsRequest(0x7E6, false, r13, 1, 300));
}

void cmdKwpClear(bool withReset) {
  const uint8_t s92[] = {0x10, 0x92};
  const uint8_t c14[] = {0x14, 0xFF, 0x00};
  const uint8_t s81[] = {0x10, 0x81};
  udsRequest(0x7E6, false, s92, 2, 200);
  Serial.print("  14 FF 00 -> "); printUds(udsRequest(0x7E6, false, c14, 3, 400));
  if (withReset) {
    const uint8_t r11[] = {0x11, 0x01};
    Serial.print("  11 01    -> "); printUds(udsRequest(0x7E6, false, r11, 2, 400));
  }
  udsRequest(0x7E6, false, s81, 2, 200);
}

// ---------------------------------------------------------------- 0x6D engine + telemetry + auto-FAULT80 clear
uint8_t gTab[256]; bool gTabOk = false;
uint16_t gPeakSpd16; uint8_t gPeakSpd, gPeakB5, gMinV, gMaxV;
uint8_t gL6[8], gL17[8];
bool gH6 = false, gH17 = false, gOvTripped = false;

static const uint8_t ZERO7[7]   = {0, 0, 0, 0, 0, 0, 0};
static const uint8_t FCLEAR7[7] = {0, 0, 0x04, 0, 0, 0, 0}; // byte 2 bit 2 clears 0x6B b1=0x80!

void initCrcTab() {
  if (gTabOk) return;
  for (int i = 0; i < 256; i++) {
    uint8_t c = i;
    for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x1D) : (uint8_t)(c << 1);
    gTab[i] = c;
  }
  gTabOk = true;
}

uint8_t calcCrc6D(const uint8_t *d7, uint8_t initVal = 0x05) {
  initCrcTab();
  uint8_t c = initVal;
  for (uint8_t i = 0; i < 7; i++) c = gTab[c ^ d7[i]];
  return c;
}

void goSendEx(const uint8_t *tpl, uint8_t initVal = 0x05) {
  const uint8_t *src = gOvTripped ? ZERO7 : tpl;
  uint8_t d[8];
  memcpy(d, src, 6);
  d[6] = (uint8_t)((src[6] & 0xF0) | (csCtr & 0x0F));
  csCtr = (csCtr + 1) % gCtrMod;
  d[7] = calcCrc6D(d, initVal);
  sendRaw(0x6D, false, d, 8);
}

void goSend(const uint8_t *tpl) { goSendEx(tpl, 0x05); }

void goReset() {
  gPeakSpd16 = 0; gPeakSpd = 0; gPeakB5 = 0;
  gMinV = 255; gMaxV = 0;
  gH6 = false; gH17 = false; gOvTripped = false;
}

bool goTrack(const CANFD_message_t &m) {
  noteFrame(m);
  bool ch = false;
  if (m.id == 0x6B && m.len >= 8) {
    ch = !gH6 || memcmp(m.buf, gL6, 8) != 0;
    memcpy(gL6, m.buf, 8);
    gH6 = true;
    uint16_t spd16 = ((uint16_t)m.buf[2] << 8) | m.buf[3];
    if (spd16 > gPeakSpd16) gPeakSpd16 = spd16;
    if (m.buf[3] > gPeakSpd) gPeakSpd = m.buf[3];
    if (m.buf[5] > gPeakB5) gPeakB5 = m.buf[5];
  } else if (m.id == 0x17B && m.len >= 8) {
    ch = !gH17 || memcmp(m.buf + 2, gL17 + 2, 6) != 0;
    memcpy(gL17, m.buf, 8);
    gH17 = true;
    if (m.buf[3] < gMinV) gMinV = m.buf[3];
    if (m.buf[3] > gMaxV) gMaxV = m.buf[3];
    if (m.buf[3] >= gOvTripRaw && !gOvTripped) {
      gOvTripped = true;
      Serial.print("!! OVERVOLTAGE GUARD TRIPPED V=");
      Serial.print(m.buf[3] * 0.25f, 2);
      Serial.println("V -> forcing 00..00 command !!");
    }
  }
  return ch;
}

void goLine(uint32_t t) {
  Serial.print("t="); Serial.print(t);
  Serial.print("  6B=");
  if (gH6) {
    printHex(gL6, 8);
    uint16_t spd16 = ((uint16_t)gL6[2] << 8) | gL6[3];
    Serial.print(" [spd16=0x"); Serial.print(spd16, HEX);
    Serial.print(" cur="); Serial.print(gL6[5]);
    if (gL6[0] & 0x40) Serial.print(" MISS");
    if (gL6[0] & 0x02) Serial.print(" UV48");
    if (gL6[0] & 0x01) Serial.print(" ACTV");
    if (gL6[1] & 0x80) Serial.print(" FAULT80!");
    if (gL6[1] & 0x40) Serial.print(" NOCMD");
    Serial.print("]");
  } else {
    Serial.print("--");
  }
  if (gH17) {
    int tempC = (int)gL17[2] - 40;
    Serial.print("  T="); Serial.print(tempC); Serial.print("C(0x"); printHexByte(gL17[2]); Serial.print(")");
    Serial.print(" V="); Serial.print(gL17[3] * 0.25f, 2);
  }
  Serial.println();
}

void cmdStatusDecoded() {
  goReset();
  uint32_t t0 = millis();
  CANFD_message_t m;
  while (millis() - t0 < 250) {
    while (fd.read(m)) goTrack(m);
  }
  if (!gH6 && !gH17) {
    Serial.println("# status: no 0x6B / 0x17B received in 250 ms");
    printErrors();
    return;
  }
  goLine(0);
}

bool goRunEx(const uint8_t *tpl, uint32_t ms, bool verbose, uint32_t tOff, uint32_t gapMs, uint8_t crcInit = 0x05) {
  uint32_t t0 = millis(), tNext = 0, tPrint = 0;
  CANFD_message_t m;
  bool dirty = false;
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); return false; }
    if (tpl && millis() >= tNext) { goSendEx(tpl, crcInit); tNext = millis() + 10; }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (verbose && dirty && millis() - tPrint >= gapMs) {
      goLine(tOff + millis() - t0);
      tPrint = millis();
      dirty = false;
    }
  }
  if (verbose && dirty) goLine(tOff + ms);
  return true;
}

bool goRun(const uint8_t *tpl, uint32_t ms, bool verbose, uint32_t tOff, uint32_t gapMs) {
  return goRunEx(tpl, ms, verbose, tOff, gapMs, 0x05);
}

// Waits until rotor stops (spd16==0) and V < OvTrip, then pulses 00 00 04 00 00 00 00
// if FAULT80! (0x6B byte 1 bit 7) is latched. Returns false if aborted by user key.
bool ensureArmedIdle(bool verbose = false) {
  gOvTripped = false;
  if (!goRun(ZERO7, 200, false, 0, 100)) return false;
  // Wait up to 6 s for rotor coast-down & rail voltage settle
  for (int w = 0; w < 20; w++) {
    bool stopped = gH6 && gL6[2] == 0 && gL6[3] == 0;
    bool vSafe   = !gH17 || gL17[3] < (gOvTripRaw - 4);
    if (stopped && vSafe) break;
    gOvTripped = false;
    if (!goRun(ZERO7, 300, false, 0, 100)) return false;
  }
  // Auto-clear FAULT80! (up to 3 attempts)
  for (int attempt = 0; attempt < 3 && gH6 && (gL6[1] & 0x80); attempt++) {
    if (verbose) Serial.println("# auto-clearing FAULT80! via 00 00 04 00 00 00 00...");
    gOvTripped = false;
    if (!goRun(FCLEAR7, 100, false, 0, 100)) return false;
    if (!goRun(ZERO7, 250, false, 0, 100)) return false;
  }
  gOvTripped = false;
  return true;
}

void cmdFaultClear() {
  Serial.println("# fclear: waiting for 0 RPM then pulsing 00 00 04 00 00 00 00...");
  goReset();
  ensureArmedIdle(true);
  goLine(0);
}

void goSummary(const char *label) {
  Serial.print("== "); Serial.print(label);
  Serial.print("  peakSpd16=0x"); Serial.print(gPeakSpd16, HEX);
  Serial.print(" ("); Serial.print(gPeakSpd16);
  Serial.print(")  peakCur="); Serial.print(gPeakB5);
  Serial.print("  Vmin="); if (gMinV == 255) Serial.print("--"); else Serial.print(gMinV * 0.25f, 2);
  Serial.print("  Vmax="); Serial.print(gMaxV * 0.25f, 2);
  Serial.print("  end6B="); if (gH6) printHex(gL6, 8); else Serial.print("--");
  Serial.println();
}

// ---------------------------------------------------------------- Battery / Bench 16-bit Speed Curve Mapper
// sweep16 START_HEX END_HEX STEP_HEX [HOLD_MS]
// Maps bytes 2..3 (LE16) from START to END, slew-ramping gently between steps and
// auto-resetting FAULT80! if an overvoltage/regen trip occurs on a bench supply.
void buildSpeed7(uint16_t cmd16, uint8_t *out7) {
  memset(out7, 0, 7);
  out7[2] = (uint8_t)(cmd16 & 0xFF);
  out7[3] = (uint8_t)((cmd16 >> 8) & 0xFF);
}

bool slewToSpeed(uint16_t &curCmd, uint16_t targetCmd, uint16_t stepPer20ms = 4) {
  while (curCmd != targetCmd) {
    if (curCmd < targetCmd) {
      uint16_t d = targetCmd - curCmd;
      curCmd += (d > stepPer20ms) ? stepPer20ms : d;
    } else {
      uint16_t d = curCmd - targetCmd;
      curCmd -= (d > stepPer20ms) ? stepPer20ms : d;
    }
    uint8_t p[7];
    buildSpeed7(curCmd, p);
    if (!goRun(p, 20, false, 0, 100)) return false;
    if (gOvTripped || (gH6 && (gL6[1] & 0x80))) { curCmd = 0; return true; }
  }
  return true;
}

void cmdSweep16(uint16_t startCmd, uint16_t endCmd, uint16_t stepCmd, uint32_t holdMs) {
  if (stepCmd == 0) stepCmd = 0x10;
  if (holdMs < 200) holdMs = 200;
  if (holdMs > 10000) holdMs = 10000;

  Serial.print("# sweep16 cmd=0x"); Serial.print(startCmd, HEX);
  Serial.print("..0x"); Serial.print(endCmd, HEX);
  Serial.print(" step=0x"); Serial.print(stepCmd, HEX);
  Serial.print(" hold="); Serial.print(holdMs);
  Serial.println("ms (auto-FAULT80-reset enabled; any key aborts)");

  goReset();
  if (!ensureArmedIdle(true)) { Serial.println("# aborted"); return; }

  uint16_t curCmd = 0;
  for (uint32_t target = startCmd; target <= endCmd; target += stepCmd) {
    // If previous step faulted or tripped OV, auto-recover cleanly before continuing!
    if (gOvTripped || (gH6 && (gL6[1] & 0x80))) {
      curCmd = 0;
      if (!ensureArmedIdle(true)) { Serial.println("# aborted"); return; }
    }
    if (!slewToSpeed(curCmd, (uint16_t)target, 4)) {
      curCmd = 0; goRun(ZERO7, 1500, false, 0, 100); Serial.println("# aborted"); return;
    }
    goReset();
    uint8_t p[7];
    buildSpeed7((uint16_t)target, p);
    if (!goRun(p, holdMs, false, 0, 100)) {
      curCmd = 0; goRun(ZERO7, 1500, false, 0, 100); Serial.println("# aborted"); return;
    }
    char lab[32];
    snprintf(lab, sizeof(lab), "cmd=0x%04X (%4u)", (unsigned)target, (unsigned)target);
    goSummary(lab);
  }

  Serial.println("# sweep16 ramping down to 0x0000 before exit...");
  slewToSpeed(curCmd, 0, 3);
  ensureArmedIdle(true);
  Serial.println("# sweep16 done (rotor stopped, safe).");
}

// ---------------------------------------------------------------- Interactive 'run' console
// Keeps valid 00..00 streaming at 100 Hz; supports slew-ramped 16-bit speed ('spd HEX16')
// and instant CAN fault reset ('c')!
void cmdRun() {
  uint8_t cur[7] = {0, 0, 0, 0, 0, 0, 0};
  uint8_t pulse[7] = {0};
  uint32_t pulseEndMs = 0;
  bool inPulse = false;
  bool slewActive = false;
  uint16_t slewCur = 0, slewTarget = 0, slewStep = 3; // +3 counts per 10ms = smooth soft-start/stop!

  Serial.println("# run: ARMED HEARTBEAT CONSOLE (100 Hz valid 0x6D)");
  Serial.println("#   spd <HEX16> [STEP]      -> smooth slew-ramped target speed in bytes 2..3 LE (e.g. 'spd 0080', 'spd 0')");
  Serial.println("#   c                       -> software CAN fault clear (00 00 04 00)");
  Serial.println("#   z                       -> immediate 00..00 standby");
  Serial.println("#   <0..6> <HEX>            -> set raw byte N to HEX");
  Serial.println("#   all B0 B1 B2 B3 B4 B5 B6-> set all 7 raw bytes");
  Serial.println("#   p <MS> B0..B6           -> pulse raw bytes for MS ms");
  Serial.println("#   s                       -> print current status");
  Serial.println("#   q                       -> smooth ramp to 0 RPM, wait stop, and exit");

  goReset();
  ensureArmedIdle(true);

  uint32_t t0 = millis(), tNext = 0, tPrint = 0;
  CANFD_message_t m;
  bool dirty = false, active = true;
  String inLine;

  while (active) {
    uint32_t now = millis();
    if (inPulse && (int32_t)(now - pulseEndMs) >= 0) {
      inPulse = false;
    }
    if (now >= tNext) {
      if (slewActive && !inPulse) {
        if (slewCur < slewTarget) {
          uint16_t d = slewTarget - slewCur;
          slewCur += (d > slewStep) ? slewStep : d;
        } else if (slewCur > slewTarget) {
          uint16_t d = slewCur - slewTarget;
          slewCur -= (d > slewStep) ? slewStep : d;
        }
        cur[2] = (uint8_t)(slewCur & 0xFF);
        cur[3] = (uint8_t)((slewCur >> 8) & 0xFF);
      }
      goSend(inPulse ? pulse : cur);
      tNext = now + 10;
    }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (gOvTripped) {
      memset(cur, 0, 7);
      slewCur = 0; slewTarget = 0; inPulse = false;
      gOvTripped = false;
    }
    if (dirty && now - tPrint >= 150) {
      goLine(now - t0);
      tPrint = now;
      dirty = false;
    }

    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == '\r') continue;
      if (ch != '\n') { if (inLine.length() < 120) inLine += ch; continue; }
      inLine.trim();
      String sub = inLine;
      inLine = "";
      if (!sub.length()) continue;

      String tok[12]; uint8_t nt = 0; int pos = 0;
      while (nt < 12 && pos < (int)sub.length()) {
        int sp = sub.indexOf(' ', pos); if (sp < 0) sp = sub.length();
        if (sp > pos) tok[nt++] = sub.substring(pos, sp);
        pos = sp + 1;
      }
      if (!nt) continue;
      String k = tok[0];
      if (k == "q" || k == "stop" || k == "exit") {
        active = false;
        break;
      } else if (k == "z" || k == "zero") {
        memset(cur, 0, 7); slewCur = 0; slewTarget = 0; slewActive = false; inPulse = false;
        Serial.println("# holding 00 00 00 00 00 00 00");
      } else if (k == "c" || k == "clear") {
        memset(cur, 0, 7); slewCur = 0; slewTarget = 0; slewActive = false;
        memcpy(pulse, FCLEAR7, 7); inPulse = true; pulseEndMs = millis() + 100;
        Serial.println("# pulsing CAN fault clear (00 00 04 00)...");
      } else if (k == "s") {
        goLine(millis() - t0);
      } else if (k == "spd" && nt >= 2) {
        slewTarget = (uint16_t)strtoul(tok[1].c_str(), nullptr, 16);
        if (nt >= 3) { slewStep = (uint16_t)strtoul(tok[2].c_str(), nullptr, 0); if (!slewStep) slewStep = 1; }
        slewCur = (uint16_t)cur[2] | ((uint16_t)cur[3] << 8);
        slewActive = true; inPulse = false;
        Serial.print("# slewing speed -> 0x"); Serial.print(slewTarget, HEX);
        Serial.print(" (step="); Serial.print(slewStep); Serial.println("/10ms)");
      } else if (k == "all" && nt >= 8) {
        for (int i = 0; i < 7; i++) cur[i] = (uint8_t)strtoul(tok[1 + i].c_str(), nullptr, 16);
        cur[6] &= 0xF0;
        slewActive = false; inPulse = false;
        Serial.print("# holding "); printHex(cur, 7); Serial.println();
      } else if (k == "p" && nt >= 9) {
        uint32_t pms = strtoul(tok[1].c_str(), nullptr, 0);
        if (pms > 2000) pms = 2000;
        for (int i = 0; i < 7; i++) pulse[i] = (uint8_t)strtoul(tok[2 + i].c_str(), nullptr, 16);
        pulse[6] &= 0xF0;
        inPulse = true;
        pulseEndMs = millis() + pms;
        Serial.print("# pulsing "); Serial.print(pms); Serial.print(" ms: "); printHex(pulse, 7); Serial.println();
      } else if (k.length() == 1 && k[0] >= '0' && k[0] <= '6' && nt >= 2) {
        int idx = k[0] - '0';
        uint8_t val = (uint8_t)strtoul(tok[1].c_str(), nullptr, 16);
        cur[idx] = (idx == 6) ? (uint8_t)(val & 0xF0) : val;
        slewActive = false;
        Serial.print("# b"); Serial.print(idx); Serial.print(" -> "); printHex(cur, 7); Serial.println();
      } else {
        Serial.println("# unknown run cmd (use: spd HEX16, c, z, <0..6> HEX, all B0..B6, p MS B0..B6, s, q)");
      }
    }
  }

  Serial.println("# ramping down to 0 RPM and waiting for rotor stop before exit...");
  uint16_t exitSpd = (uint16_t)cur[2] | ((uint16_t)cur[3] << 8);
  slewToSpeed(exitSpd, 0, 3);
  ensureArmedIdle(true);
  Serial.println("# run exited cleanly (0 RPM, contactor-safe).");
}

// ---------------------------------------------------------------- Bench test & legacy commands (with auto-FAULT80 reset)
void cmdArmTest(uint32_t pulseMs) {
  if (pulseMs < 300) pulseMs = 340; // >=270 ms required for sensorless SmCo rotor alignment!
  if (pulseMs > 600) pulseMs = 600;
  static const uint8_t SPIN7[7] = {0, 0, 0, 0x01, 0, 0, 0}; // clean 0x0100 speed command
  Serial.print("# armtest (pulse="); Serial.print(pulseMs); Serial.println(" ms, auto-FAULT80 clear)");
  goReset();
  if (!ensureArmedIdle(true)) return;
  goReset();
  if (!goRun(ZERO7, 500, true, 0, 150)) return;
  if (!goRun(SPIN7, pulseMs, true, 500, 30)) { ensureArmedIdle(true); return; }
  goRun(ZERO7, 1500, true, 500 + pulseMs, 100);
  goSummary("armtest");
  ensureArmedIdle(true);
}

void cmdKnock2(uint32_t pulseMs, bool nibbles) {
  if (pulseMs < 300) pulseMs = 330;
  if (pulseMs > 500) pulseMs = 500;
  Serial.print(nibbles ? "# nibbleknock (" : "# knock2 (");
  Serial.print(pulseMs); Serial.println(" ms pulse, auto-FAULT80 reset per step)");
  int count = nibbles ? 13 : 7;
  for (int step = 0; step <= count; step++) {
    if (!ensureArmedIdle(false)) { Serial.println("# aborted"); return; }
    uint8_t t[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x10};
    char lab[48];
    if (step == 0) snprintf(lab, sizeof(lab), "REF  11 11 11 11 11 11 10");
    else if (!nibbles) {
      int b = step - 1; t[b] = 0x00;
      snprintf(lab, sizeof(lab), "b%d=0 %02X %02X %02X %02X %02X %02X %02X", b, t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
    } else {
      int nibIdx = step - 1; int b = nibIdx / 2; bool hi = (nibIdx % 2) == 0;
      if (b == 6) { t[6] = 0x00; snprintf(lab, sizeof(lab), "b6hi=0"); }
      else { t[b] &= hi ? 0x0F : 0xF0; snprintf(lab, sizeof(lab), "b%d%s=0", b, hi ? "hi" : "lo"); }
    }
    goReset();
    if (!goRun(t, pulseMs, false, 0, 50)) { ensureArmedIdle(false); return; }
    if (!goRun(ZERO7, 1200, false, 0, 100)) return;
    goSummary(lab);
  }
  ensureArmedIdle(true);
}

void cmdGo(uint32_t ms, const uint8_t *tpl) {
  if (ms > 60000) ms = 60000;
  Serial.print("# go (auto-FAULT80-clear + 500ms 00..00 pre-arm) ");
  Serial.print(ms); Serial.print(" ms data "); printHex(tpl, 7); Serial.println();
  if (!ensureArmedIdle(true)) { Serial.println("# aborted"); return; }
  goReset();
  if (!goRun(ZERO7, 500, true, 0, 200)) { Serial.println("# aborted"); return; }
  bool ok = goRun(tpl, ms, true, 500, ms > 2000 ? 250 : 50);
  Serial.println(ok ? "# command -> 00..00 clean disarm" : "# STOPPED by key -> 00..00 clean disarm");
  goRun(ZERO7, 1500, true, 500 + ms, 100);
  goSummary("go");
  ensureArmedIdle(true);
}

void cmdKnock(uint32_t ms, bool solo, uint8_t val) {
  if (ms < 300) ms = 320;
  if (ms > 500) ms = 500;
  for (int v = solo ? 0 : -1; v < 7; v++) {
    if (!ensureArmedIdle(false)) { Serial.println("# STOPPED"); return; }
    uint8_t t[7];
    for (int i = 0; i < 7; i++) t[i] = solo ? 0 : (i == 6 ? 0x10 : 0x11);
    if (v >= 0) t[v] = solo ? (v == 6 ? (uint8_t)(val & 0xF0) : val) : 0;
    goReset();
    if (!goRun(t, ms, false, 0, 50)) return;
    if (!goRun(ZERO7, 1200, false, 0, 50)) return;
    char lab[40]; snprintf(lab, sizeof(lab), "%02X %02X %02X %02X %02X %02X %02X", t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
    goSummary(lab);
  }
  ensureArmedIdle(true);
}

void cmdLive(uint8_t *t) {
  Serial.print("# live (auto-FAULT80-clear + pre-arm) "); printHex(t, 7); Serial.println();
  if (!ensureArmedIdle(true)) return;
  goReset();
  uint32_t t0 = millis(), tNext = 0, tPrint = 0; CANFD_message_t m; bool dirty = false, run = true; String l;
  while (run && millis() - t0 < 300000UL) {
    if (millis() >= tNext) { goSend(t); tNext = millis() + 10; }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (dirty && millis() - tPrint >= 250) { goLine(millis() - t0); tPrint = millis(); dirty = false; }
    while (run && Serial.available()) {
      char ch = Serial.read();
      if (ch == '\r') continue;
      if (ch != '\n') { l += ch; continue; }
      l.trim(); int sp = l.indexOf(' ');
      int n = (sp == 1 && l[0] >= '0' && l[0] <= '6') ? l[0] - '0' : -1;
      if (n < 0) { run = false; break; }
      t[n] = (uint8_t)strtoul(l.substring(sp + 1).c_str(), nullptr, 16);
      l = "";
    }
  }
  ensureArmedIdle(true);
  goSummary("live");
}

void cmdText17B() {
  char page[32]; bool got[32]; memset(got, 0, sizeof(got));
  uint32_t t0 = millis(); CANFD_message_t m;
  while (millis() - t0 < 4000) {
    if (!fd.read(m) || m.id != 0x17B) continue;
    uint8_t c = m.buf[1] & 0x1F; page[c] = (char)m.buf[0]; got[c] = true;
  }
  Serial.print("# text: ");
  for (uint8_t i = 0; i < 32; i++) Serial.print(got[i] && page[i] >= 32 && page[i] < 127 ? page[i] : '.');
  Serial.println();
}

void cmdSweep(uint32_t id, uint8_t svc, int hi) {
  const uint8_t ext[] = {0x10, 0x03};
  for (int s = 0; s <= 0xFF; s++) {
    if ((s & 0x0F) == 0) udsRequest(id, false, ext, 2, 200);
    uint8_t p[3]; uint8_t n = 0;
    p[n++] = svc; if (hi >= 0) p[n++] = (uint8_t)hi; p[n++] = (uint8_t)s;
    int r = udsRequest(id, false, p, n, 150);
    if (r > 0 && udsBuf[0] != 0x7F) { Serial.print("+ "); Serial.print(s, HEX); printUds(r); }
  }
}

// ---------------------------------------------------------------- CLI
String line;
uint32_t parseNum(const String &s) { return strtoul(s.c_str(), nullptr, 0); }

void help() {
  Serial.println(F(
    "=== M60/1 Standalone Control & Battery Curve Commands ===\n"
    "  status                          decode 0x6B (flags/FAULT80/spd16/cur) + 0x17B (TempC/48V)\n"
    "  fclear                          software CAN fault reset (00 00 04 00 00 00 00)\n"
    "  run                             armed 100Hz console (use 'spd HEX16' for smooth slew throttle!)\n"
    "  sweep16 START END STEP [HOLDMS] map 16-bit LE speed (bytes 2..3) w/ auto-FAULT80 recovery\n"
    "  armtest [MS]                    single armed spin verification (>=300 ms)\n"
    "  go MS B0..B6                    auto-clear fault, pre-arm, stream B0..B6, clean disarm\n"
    "  ovtrip VOLTS                    set overvoltage guard in V (default 54.0, range 50..56)\n"
    "  kwpdtc | kwpclear [reset]       KWP2000 0x7E6 fault check / clear\n"
    "  sniff on|off | stats | clear | err | text | uds ID XX.."));
}

void handle(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;
  Serial.print("> "); Serial.println(cmd);
  String tok[14]; uint8_t nt = 0; int pos = 0;
  while (nt < 14 && pos < (int)cmd.length()) {
    int sp = cmd.indexOf(' ', pos); if (sp < 0) sp = cmd.length();
    if (sp > pos) tok[nt++] = cmd.substring(pos, sp);
    pos = sp + 1;
  }
  String c = tok[0];
  if (c == "help") help();
  else if (c == "status") cmdStatusDecoded();
  else if (c == "fclear") cmdFaultClear();
  else if (c == "kwpdtc") cmdKwpDtc();
  else if (c == "kwpclear") cmdKwpClear(nt >= 2 && tok[1] == "reset");
  else if (c == "armtest") cmdArmTest(nt >= 2 ? parseNum(tok[1]) : 340);
  else if (c == "knock2") cmdKnock2(nt >= 2 ? parseNum(tok[1]) : 330, false);
  else if (c == "nibbleknock") cmdKnock2(nt >= 2 ? parseNum(tok[1]) : 330, true);
  else if (c == "sweep16" && nt >= 4) {
    uint16_t st = (uint16_t)strtoul(tok[1].c_str(), nullptr, 16);
    uint16_t en = (uint16_t)strtoul(tok[2].c_str(), nullptr, 16);
    uint16_t sp = (uint16_t)strtoul(tok[3].c_str(), nullptr, 16);
    uint32_t hm = nt >= 5 ? parseNum(tok[4]) : 1200;
    cmdSweep16(st, en, sp, hm);
  }
  else if (c == "ovtrip" && nt >= 2) {
    float v = tok[1].toFloat();
    if (v >= 50.0f && v <= 56.0f) {
      gOvTripRaw = (uint8_t)(v * 4.0f + 0.5f);
      Serial.print("# ovtrip="); Serial.print(gOvTripRaw * 0.25f, 2); Serial.println("V");
    } else Serial.println("# range 50.0 .. 56.0 V");
  }
  else if (c == "run") cmdRun();
  else if (c == "go" && nt >= 9) { uint8_t t[7]; for (int i = 0; i < 7; i++) t[i] = (uint8_t)strtoul(tok[2 + i].c_str(), nullptr, 16); cmdGo(parseNum(tok[1]), t); }
  else if (c == "live" && nt >= 8) { uint8_t t[7]; for (int i = 0; i < 7; i++) t[i] = (uint8_t)strtoul(tok[1 + i].c_str(), nullptr, 16); cmdLive(t); }
  else if (c == "knock") cmdKnock(nt >= 2 ? parseNum(tok[1]) : 320, false, 0);
  else if (c == "solo" && nt >= 3) cmdKnock(parseNum(tok[1]), true, (uint8_t)strtoul(tok[2].c_str(), nullptr, 16));
  else if (c == "sniff") { sniffing = (nt > 1 && tok[1] == "on"); Serial.println(sniffing ? "sniff on" : "sniff off"); }
  else if (c == "stats") cmdStats();
  else if (c == "clear") { resetStats(); Serial.println("cleared"); }
  else if (c == "err") printErrors();
  else if (c == "text") cmdText17B();
  else if (c == "sweep" && nt >= 3) cmdSweep(parseNum(tok[1]), strtoul(tok[2].c_str(), nullptr, 16), nt >= 4 ? (int)strtoul(tok[3].c_str(), nullptr, 16) : -1);
  else if ((c == "uds" || c == "send") && nt >= 2) {
    uint32_t id = parseNum(tok[1]);
    uint8_t b[8]; uint8_t n = 0;
    for (uint8_t i = 2; i < nt && n < 8; i++) b[n++] = strtoul(tok[i].c_str(), nullptr, 16);
    if (c == "uds") printUds(udsRequest(id, false, b, n, 1000));
    else { uint8_t d[8]; memset(d, PAD, 8); memcpy(d, b, n); sendRaw(id, false, d, 8); Serial.println("sent"); drain(200, true); }
  }
  else Serial.println("unknown command, type help");
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 200) {}
  initCrcTab();
  setRate(curNom, curData);
  Serial.println(F("# m60_crack v2 ready on CAN3 @ 500k. Type 'status', 'fclear', 'run', 'sweep16', or 'help'."));
}

bool wasConnected = false;

void loop() {
  bool c = (bool)Serial;
  if (c && !wasConnected) {
    delay(250);
    Serial.println(F("# M60/1 connected — try: status | fclear | run -> spd 0060 | sweep16 60 120 10 1200"));
  }
  wasConnected = c;
  CANFD_message_t m;
  while (fd.read(m)) { noteFrame(m); if (sniffing) printFrame("RX", m); }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handle(line); line = ""; }
    else if (line.length() < 200) line += ch;
  }
}
