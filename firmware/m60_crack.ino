// m60_crack.ino - Standalone Arming & Throttling Bench Tool for Mercedes M256
// Electric Auxiliary Compressor (M60/1, BorgWarner 48V eBooster, A 256 090 27 00)
//
// Hardware: Teensy 4.1 on Copperhill triple-CAN board, CAN3 (FD port in classic
// 500 kbps mode, pins RX=30 / TX=31) with 120 ohm bench terminator.
//
// KEY FINDINGS IMPLEMENTED HERE (vs earlier m60_probe.ino):
// 1. 0x17B byte 2 (0x3F..0x45 = 63..69) is INVERTER TEMPERATURE (val - 40 C =
//    23..29 C), NOT an arming state gate! Real fault/ready flags live in 0x6B:
//      - 0x6B byte 0: bit6 (0x40)=cmd timeout, bit1 (0x02)=48V UV, bit0 (0x01)=active/coasting
//      - 0x6B byte 1: bit7 (0x80)=LATChED FAULT/ABORT, bit6 (0x40)=no cmd since boot
//      - 0x6B bytes 2..3 (BE): 16-bit rotor speed raw
//      - 0x6B bytes 4..5 (BE): 16-bit current raw (~1 A/LSB)
// 2. Earlier go/live/knock commands sent 11 11 11 11 11 11 10 on frame #0 from
//    cold (no zero/standby pre-arm) AND stopped 0x6D cold-turkey while spinning
//    (causing mid-spin timeout + 54.75V regen overvoltage + 0x6B b1=0x80 fault).
// 3. New commands:
//      status            decode 0x6B flags/speed/current + 0x17B temp(C)/volts
//      kwpdtc            read KWP2000 DTCs via 0x13 / 0x17 / 0x18 (no 0x27 seed/key)
//      kwpclear          clear KWP2000 DTCs via 0x14 + optional 0x11 ECU reset
//      armtest [MS]      test clean zero-prearm -> short spin -> zero-disarm
//                        (tests mod-15, mod-16, and exact cs2->cs3 wakeup sequence)
//      knock2 [MS]       continuous-heartbeat byte knockout (finds required bytes
//                        without ever dropping 0x6D or latching timeout faults)
//      nibbleknock [MS]  nibble-by-nibble knockout on active bytes
//      run               interactive armed console: streams valid 00..00 heartbeat
//                        continuously; set bytes, pulse, or ramp throttle live!
//
// SAFETY:
// - Keep 48V bench supply current-limited to 1.5 - 2.5 A.
// - Set 48V supply to ~46.5 - 48.0 V (instead of 50.0 V) to give regen headroom
//   below the ~54 V LV148 overvoltage trip on a 1-quadrant supply!
// - Clamp compressor housing securely; keep fingers/objects clear of inlet/outlet.
// - Automatic overvoltage guard: any frame with 0x17B V >= 53.5 V forces zero cmd.

#include <FlexCAN_T4.h>

FlexCAN_T4FD<CAN3, RX_SIZE_256, TX_SIZE_16> fd;

// ---------------------------------------------------------------- settings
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
const uint8_t OV_TRIP_RAW = 214; // 214 * 0.25 V = 53.50 V overvoltage ceiling

// Counter wrap modulus for 0x6D byte 6 low nibble (15 = 0..14 default, 16 = 0..15)
uint8_t gCtrMod = 15;
uint8_t csCtr = 0;

// Forward declarations
void cmdText17B();
void cmdCtest();
void cmdCs2(uint8_t layout, uint8_t poly, uint32_t hold, int from, int to);
void cmdCs3(uint8_t layout, uint8_t poly, uint32_t hold, const uint8_t *tpl);
void cmdGo(uint32_t ms, const uint8_t *tpl);
void cmdLive(uint8_t *t);
void cmdKnock(uint32_t ms, bool solo, uint8_t val);
void cmdCrcScan(uint32_t hold);
void cmdSvcScan(uint32_t id);
void cmdBW6D(uint32_t hold);
void cmdP6D(uint8_t idx, uint8_t step, uint32_t hold, uint8_t maxv);
void cmdS6D(uint8_t *d);
void cmdIdScan(uint32_t from, uint32_t to);
void cmdSweep(uint32_t id, uint8_t svc, int hi);
void cmdStatusDecoded();
void cmdKwpDtc();
void cmdKwpClear(bool withReset);
void cmdArmTest(uint32_t pulseMs);
void cmdKnock2(uint32_t pulseMs, bool nibbles);
void cmdRun();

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
  if (esr & ((1UL << 26) | (1UL << 27) | (1UL << 28) | (1UL << 30) | (1UL << 31))) Serial.print(" FD-DATA-PHASE-ERR");
  Serial.println();
}

// ---------------------------------------------------------------- bus setup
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

bool ackProbe() {
  uint8_t tecBefore = FLEXCANb_ECR(CAN3) & 0xFF;
  (void)FLEXCANb_ESR1(CAN3);
  uint8_t d[8] = {0x02, 0x3E, 0x80, PAD, PAD, PAD, PAD, PAD};
  sendRaw(0x7DF, false, d, 8);
  delay(30);
  uint32_t esr = FLEXCANb_ESR1(CAN3);
  uint8_t tecAfter = FLEXCANb_ECR(CAN3) & 0xFF;
  return !(esr & (1UL << 13)) && tecAfter <= tecBefore;
}

// ---------------------------------------------------------------- scan & stats
int bestRate = -1;
uint32_t hitId = 0; bool hitExt = false; bool haveHit = false;

void cmdScan(bool withAck) {
  uint32_t bestFrames = 0; int firstAck = -1;
  Serial.println("# scan: listening 4 s per rate");
  for (uint8_t i = 0; i < NUM_RATES; i++) {
    resetStats();
    bool ok = setRate(SCAN_RATES[i].nom, SCAN_RATES[i].data);
    Serial.print("rate "); Serial.print(SCAN_RATES[i].nom / 1000); Serial.print("k/");
    Serial.print(SCAN_RATES[i].data / 1000); Serial.print("k ");
    if (!ok) { Serial.println("-> timing not possible, skipped"); continue; }
    drain(4000, false);
    uint32_t total = 0;
    for (uint8_t s = 0; s < numStats; s++) total += stats[s].count;
    Serial.print("-> frames="); Serial.print(total);
    Serial.print(" ids="); Serial.print(numStats);
    if (total > bestFrames) { bestFrames = total; bestRate = i; }
    if (withAck) { bool a = ackProbe(); Serial.print(a ? " ACK=yes" : " ACK=no"); if (a && firstAck < 0) firstAck = i; }
    printErrors();
  }
  if (bestFrames == 0 && firstAck >= 0) bestRate = firstAck;
  setRate(500000, 2000000);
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

// ---------------------------------------------------------------- UDS / KWP2000 ISO-TP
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
  Serial.print("  |");
  for (int i = 0; i < n; i++) Serial.print((udsBuf[i] >= 32 && udsBuf[i] < 127) ? (char)udsBuf[i] : '.');
  Serial.println('|');
  if (n >= 3 && udsBuf[0] == 0x7F) { Serial.print("  negative response, NRC 0x"); Serial.println(udsBuf[2], HEX); }
}

void cmdDiagScan() {
  Serial.println("# diagscan: 11-bit 0x600-0x7FF, then 29-bit 0x18DAxxF1 (48V must be OFF)");
  if (!ackProbe()) {
    Serial.println("# nobody ACKed at this rate. Aborting.");
    printErrors();
    setRate(curNom, curData);
    return;
  }
  const uint8_t tp[] = {0x3E, 0x00};
  for (uint32_t id = 0x600; id <= 0x7FF; id++) {
    int n = udsRequest(id, false, tp, 2, 40);
    if (n > 0) { Serial.print("HIT req 0x"); Serial.print(id, HEX); printUds(n);
      if (!haveHit || (hitId == 0x7DF && id != 0x7DF)) { hitId = id; hitExt = false; haveHit = true; } }
  }
  for (uint32_t t = 0; t <= 0xFF; t++) {
    uint32_t id = 0x18DA00F1 | (t << 8);
    int n = udsRequest(id, true, tp, 2, 40);
    if (n > 0) { Serial.print("HIT req 0x"); Serial.print(id, HEX); printUds(n);
      if (!haveHit) { hitId = id; hitExt = true; haveHit = true; } }
  }
  Serial.println("# diagscan done");
}

const uint16_t IDENT_DIDS[] = {0xF186, 0xF187, 0xF188, 0xF189, 0xF18A, 0xF18B, 0xF18C,
                               0xF190, 0xF191, 0xF192, 0xF193, 0xF194, 0xF195, 0xF197,
                               0xF1A0, 0xF100, 0xF111, 0xF121, 0xF150, 0xF151, 0xF153, 0xF154};

void cmdIdent(uint32_t reqId, bool ext) {
  Serial.print("# ident via 0x"); Serial.println(reqId, HEX);
  for (uint8_t i = 0; i < sizeof(IDENT_DIDS) / 2; i++) {
    uint8_t p[3] = {0x22, (uint8_t)(IDENT_DIDS[i] >> 8), (uint8_t)IDENT_DIDS[i]};
    Serial.print("DID "); Serial.print(IDENT_DIDS[i], HEX);
    printUds(udsRequest(reqId, ext, p, 3));
  }
}

void cmdDtc(uint32_t reqId, bool ext) {
  const uint8_t p[] = {0x19, 0x02, 0xFF};
  Serial.println("# UDS ReadDTCByStatusMask(FF) [note: use 'kwpdtc' for M60/1 KWP2000!]");
  printUds(udsRequest(reqId, ext, p, 3, 1000));
}

// ---------------------------------------------------------------- KWP2000 DTC read & clear (0x7E6, NO 0x27 seed/key)
void cmdKwpDtc() {
  Serial.println("# kwpdtc on 0x7E6 (KWP2000 non-intrusive fault queries, no seed/key):");
  struct Q { const char *label; uint8_t len; uint8_t bytes[5]; };
  const Q queries[] = {
    {"10 81 (KWP default session)",     2, {0x10, 0x81, 0, 0, 0}},
    {"13 (ReadDTC bare - Nov28=53FFFF)",1, {0x13, 0, 0, 0, 0}},
    {"13 FF 00 (ReadDTC group all)",    3, {0x13, 0xFF, 0x00, 0, 0}},
    {"13 FF FF (ReadDTC group FFFF)",   3, {0x13, 0xFF, 0xFF, 0, 0}},
    {"17 FF 00 (ReadStatusOfDTC)",      3, {0x17, 0xFF, 0x00, 0, 0}},
    {"17 FF FF (ReadStatusOfDTC FFFF)", 3, {0x17, 0xFF, 0xFF, 0, 0}},
    {"18 00 FF 00 (ReadDTCByStatus)",   4, {0x18, 0x00, 0xFF, 0x00, 0}},
    {"18 02 FF 00 (ReadDTCByStatus 2)", 4, {0x18, 0x02, 0xFF, 0x00, 0}},
    {"10 03 (Extended session)",        2, {0x10, 0x03, 0, 0, 0}},
    {"10 89 (MB KWP diag session)",     2, {0x10, 0x89, 0, 0, 0}},
    {"10 92 (MB KWP supplier session)", 2, {0x10, 0x92, 0, 0, 0}},
    {"13 (ReadDTC in active session)",  1, {0x13, 0, 0, 0, 0}},
    {"17 FF 00 (in active session)",    3, {0x17, 0xFF, 0x00, 0, 0}},
  };
  for (const Q &q : queries) {
    Serial.print("  "); Serial.print(q.label); Serial.print(" -> ");
    printUds(udsRequest(0x7E6, false, q.bytes, q.len, 300));
  }
}

void cmdKwpClear(bool withReset) {
  Serial.println("# kwpclear on 0x7E6: clearing KWP2000 fault memory (0x14)");
  const uint8_t s03[]  = {0x10, 0x03};
  const uint8_t s89[]  = {0x10, 0x89};
  const uint8_t s92[]  = {0x10, 0x92};
  const uint8_t c1[]   = {0x14, 0xFF, 0x00};
  const uint8_t c2[]   = {0x14, 0xFF, 0xFF};
  const uint8_t c3[]   = {0x14, 0xFF, 0xFF, 0xFF};
  const uint8_t c4[]   = {0x14};
  udsRequest(0x7E6, false, s03, 2, 200);
  udsRequest(0x7E6, false, s89, 2, 200);
  udsRequest(0x7E6, false, s92, 2, 200);
  Serial.print("  14 FF 00    -> "); printUds(udsRequest(0x7E6, false, c1, 3, 500));
  Serial.print("  14 FF FF    -> "); printUds(udsRequest(0x7E6, false, c2, 3, 500));
  Serial.print("  14 FF FF FF -> "); printUds(udsRequest(0x7E6, false, c3, 4, 500));
  Serial.print("  14          -> "); printUds(udsRequest(0x7E6, false, c4, 1, 500));
  if (withReset) {
    const uint8_t r1[] = {0x11, 0x01};
    const uint8_t r3[] = {0x11, 0x03};
    Serial.print("  11 01 (ECUReset hard) -> "); printUds(udsRequest(0x7E6, false, r1, 2, 500));
    Serial.print("  11 03 (ECUReset soft) -> "); printUds(udsRequest(0x7E6, false, r3, 2, 500));
    delay(800);
  }
  const uint8_t rdtc[] = {0x13};
  Serial.print("  post-clear 13 -> "); printUds(udsRequest(0x7E6, false, rdtc, 1, 300));
  cmdStatusDecoded();
}

// ---------------------------------------------------------------- bit-width scope
const uint8_t CAN3_RX_PIN = 30;

void cmdBits() {
  Serial.println(F("# bits: measuring raw pulse widths on CAN3 RX (pin 30) for up to 3 s"));
  pinMode(CAN3_RX_PIN, INPUT);
  pinMode(31, OUTPUT); digitalWriteFast(31, HIGH);
  ARM_DEMCR |= ARM_DEMCR_TRCENA; ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
  const uint32_t CPN = F_CPU_ACTUAL / 1000000;
  static uint32_t w[3000]; static uint8_t lvl[3000];
  uint16_t n = 0;
  uint32_t tEnd = millis() + 3000;
  bool last = digitalReadFast(CAN3_RX_PIN);
  uint32_t tEdge = ARM_DWT_CYCCNT;
  while (n < 3000 && millis() < tEnd) {
    bool v = digitalReadFast(CAN3_RX_PIN);
    if (v != last) {
      uint32_t now = ARM_DWT_CYCCNT;
      w[n] = now - tEdge; lvl[n] = last; n++;
      tEdge = now; last = v;
    }
  }
  Serial.print("# edges captured: "); Serial.println(n);
  if (n < 10) { Serial.println(F("# almost no activity on RX")); return; }
  static uint16_t h[400]; memset(h, 0, sizeof(h));
  uint32_t minNs = 0xFFFFFFFF;
  for (uint16_t i = 1; i < n; i++) {
    uint32_t ns = (uint64_t)w[i] * 1000 / CPN;
    if (ns < 20000) { h[ns / 50]++; if (ns < minNs && ns > 80) minNs = ns; }
  }
  Serial.print("# shortest pulse (ns): "); Serial.println(minNs);
  for (uint16_t b = 0; b < 400; b++) {
    if (h[b] >= 3) { Serial.print("  "); Serial.print(b * 50); Serial.print("-"); Serial.print(b * 50 + 49);
      Serial.print(" : "); Serial.println(h[b]); }
  }
}

// ---------------------------------------------------------------- valid 0x6D engine + telemetry
uint8_t gTab[256]; bool gTabOk = false;
uint16_t gPeakSpd16; uint8_t gPeakSpd, gPeakB5, gMinV, gMaxV;
uint8_t gL6[8], gL17[8];
bool gH6 = false, gH17 = false, gOvTripped = false;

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
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};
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
    if (m.buf[3] >= OV_TRIP_RAW && !gOvTripped) {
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
    Serial.println("# status: no 0x6B / 0x17B received in 250 ms (check 12V wake, ground, 120R)");
    printErrors();
    return;
  }
  goLine(0);
}

// Stream tpl (or listen if nullptr) for ms. Returns false if aborted by serial key.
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

void goSummary(const char *label) {
  Serial.print("== "); Serial.print(label);
  Serial.print("  peakSpd16=0x"); Serial.print(gPeakSpd16, HEX);
  Serial.print(" (b3="); Serial.print(gPeakSpd);
  Serial.print(")  peakB5="); Serial.print(gPeakB5);
  Serial.print("  Vmin="); if (gMinV == 255) Serial.print("--"); else Serial.print(gMinV * 0.25f, 2);
  Serial.print("  Vmax="); Serial.print(gMaxV * 0.25f, 2);
  Serial.print("  end6B="); if (gH6) printHex(gL6, 8); else Serial.print("--");
  Serial.println();
}

// ---------------------------------------------------------------- NEW: armtest
// Systematically tests standalone arming hypotheses on the bench without dropping 0x6D:
//   Stage 1: 1000 ms valid 00..00 pre-arm (mod 15) -> pulseMs 11..10 -> 1500 ms valid 00..00 disarm
//   Stage 2: 1000 ms valid 00..00 pre-arm (mod 16, 0..15) -> pulseMs 11..10 -> 1500 ms valid 00..00
//   Stage 3: Exact Dec 7 cs2->cs3 sequence: 500 ms valid 00..00 -> 500 ms bad-CRC wakeup -> pulseMs valid 11..10 -> 1500 ms valid 00..00
//   Stage 4: Mode-step pre-arm: 500 ms 00..00 -> 300 ms 00..00 w/ b6=0x10 -> pulseMs 11..10 -> 1500 ms 00..00
void cmdArmTest(uint32_t pulseMs) {
  if (pulseMs < 30) pulseMs = 30;
  if (pulseMs > 250) pulseMs = 250; // keep short so 2.5A supply doesn't brown out hard
  static const uint8_t ZERO7[7]  = {0, 0, 0, 0, 0, 0, 0};
  static const uint8_t B6PRE7[7] = {0, 0, 0, 0, 0, 0, 0x10};
  static const uint8_t SPIN7[7]  = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x10};

  Serial.print("# armtest (pulse="); Serial.print(pulseMs); Serial.println(" ms, any key aborts)");
  cmdStatusDecoded();
  if (gH6 && (gL6[1] & 0x80)) {
    Serial.println("# NOTE: 0x6B byte1 bit7 (0x80) is currently LATCHED before test.");
    Serial.println("# Watch whether valid 00..00 clears it; if not, run 'kwpclear' or power-cycle 48V+12V for 15 s.");
  }

  // Stage 1: mod 15 zero pre-arm
  Serial.println("\n--- Stage 1: 1000ms valid 00..00 pre-arm (ctr 0..14) -> spin -> clean 00..00 ramp-down ---");
  gCtrMod = 15; csCtr = 0; goReset();
  if (!goRun(ZERO7, 1000, true, 0, 100)) { Serial.println("# aborted"); return; }
  if (!goRun(SPIN7, pulseMs, true, 1000, 10)) { goRun(ZERO7, 1000, false, 0, 100); Serial.println("# aborted"); return; }
  goRun(ZERO7, 1500, true, 1000 + pulseMs, 100);
  goSummary("Stage1_ZeroPrearm_Mod15");
  if (gPeakSpd16 > 0) {
    Serial.println(">>> SUCCESS! Stage 1 SPUN THE COMPRESSOR! Counter mod=15 kept. Ready for 'knock2' or 'run'! <<<");
    return;
  }

  // Stage 2: mod 16 zero pre-arm
  Serial.println("\n--- Stage 2: 1000ms valid 00..00 pre-arm (ctr 0..15) -> spin -> clean 00..00 ramp-down ---");
  gCtrMod = 16; csCtr = 0; goReset();
  if (!goRun(ZERO7, 1000, true, 0, 100)) { gCtrMod = 15; Serial.println("# aborted"); return; }
  if (!goRun(SPIN7, pulseMs, true, 1000, 10)) { goRun(ZERO7, 1000, false, 0, 100); gCtrMod = 15; return; }
  goRun(ZERO7, 1500, true, 1000 + pulseMs, 100);
  goSummary("Stage2_ZeroPrearm_Mod16");
  if (gPeakSpd16 > 0) {
    Serial.println(">>> SUCCESS! Stage 2 SPUN THE COMPRESSOR (needed 0..15 counter)! Ready for 'knock2' or 'run'! <<<");
    return;
  }
  gCtrMod = 15;

  // Stage 3: Exact Dec 7 cs2 -> cs3 sequence
  Serial.println("\n--- Stage 3: Exact Dec 7 replay (400ms valid 00..00 -> 500ms bad-CRC 11..10 -> valid 11..10) ---");
  csCtr = 0; goReset();
  if (!goRun(ZERO7, 400, true, 0, 100)) { Serial.println("# aborted"); return; }
  if (!goRunEx(SPIN7, 500, true, 400, 100, 0x04)) { Serial.println("# aborted"); return; } // init 0x04 = invalid CRC
  if (!goRun(SPIN7, pulseMs, true, 900, 10)) { goRun(ZERO7, 1000, false, 0, 100); return; }
  goRun(ZERO7, 1500, true, 900 + pulseMs, 100);
  goSummary("Stage3_Dec7_ExactReplay");
  if (gPeakSpd16 > 0) {
    Serial.println(">>> SUCCESS! Stage 3 SPUN THE COMPRESSOR! <<<");
    return;
  }

  // Stage 4: Mode-nibble standby step (00..00 -> 00..10 -> 11..10)
  Serial.println("\n--- Stage 4: Two-step pre-arm (500ms 00..00 -> 300ms b6=0x10 standby -> 11..10) ---");
  csCtr = 0; goReset();
  if (!goRun(ZERO7, 500, true, 0, 100)) { Serial.println("# aborted"); return; }
  if (!goRun(B6PRE7, 300, true, 500, 100)) { Serial.println("# aborted"); return; }
  if (!goRun(SPIN7, pulseMs, true, 800, 10)) { goRun(ZERO7, 1000, false, 0, 100); return; }
  goRun(ZERO7, 1500, true, 800 + pulseMs, 100);
  goSummary("Stage4_B6StandbyStep");
  if (gPeakSpd16 > 0) {
    Serial.println(">>> SUCCESS! Stage 4 SPUN THE COMPRESSOR! <<<");
    return;
  }

  Serial.println("\n# All 4 stages stayed at 0 speed. Next checks:");
  Serial.println("#   1) Run 'kwpdtc' then 'kwpclear reset' (clears any NVM fault from the Dec 7 37V/54.7V event)");
  Serial.println("#   2) Power down 48V then 12V for a full 30 seconds (bleeds internal rail caps), power up at 47V, and run 'armtest 80' first thing!");
}

// ---------------------------------------------------------------- NEW: knock2 & nibbleknock
// Continuous-heartbeat knockout: NEVER drops 0x6D between tests, always pre-arms
// and ramps down with valid 00..00 until rotor stops!
void cmdKnock2(uint32_t pulseMs, bool nibbles) {
  if (pulseMs < 30) pulseMs = 30;
  if (pulseMs > 250) pulseMs = 250;
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};

  Serial.print(nibbles ? "# nibbleknock (" : "# knock2 (");
  Serial.print(pulseMs); Serial.println(" ms pulse, continuous 00..00 heartbeat between steps; any key aborts)");

  // Initial 800 ms zero pre-arm
  goReset();
  if (!goRun(ZERO7, 800, false, 0, 100)) { Serial.println("# aborted"); return; }

  int count = nibbles ? 13 : 8; // step 0 = full reference, then 7 bytes or 13 nibbles
  for (int step = 0; step <= count; step++) {
    if (!nibbles && step == 8) break;
    uint8_t t[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x10};
    char lab[48];
    if (step == 0) {
      snprintf(lab, sizeof(lab), "REF  11 11 11 11 11 11 10");
    } else if (!nibbles) {
      int b = step - 1;
      t[b] = 0x00;
      snprintf(lab, sizeof(lab), "b%d=0 %02X %02X %02X %02X %02X %02X %02X",
               b, t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
    } else {
      int nibIdx = step - 1; // 0..12 (bytes 0..5 hi/lo, byte 6 hi)
      int b = nibIdx / 2;
      bool hi = (nibIdx % 2) == 0;
      if (b == 6) { t[6] = 0x00; snprintf(lab, sizeof(lab), "b6hi=0"); }
      else {
        t[b] &= hi ? 0x0F : 0xF0;
        snprintf(lab, sizeof(lab), "b%d%s=0 (%02X %02X %02X %02X %02X %02X %02X)",
                 b, hi ? "hi" : "lo", t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
      }
    }

    // Ensure rotor is at rest & armed in 00..00
    if (!goRun(ZERO7, 600, false, 0, 100)) { Serial.println("# aborted"); return; }
    goReset();
    if (!goRun(t, pulseMs, false, 0, 20)) { goRun(ZERO7, 1000, false, 0, 100); Serial.println("# aborted"); return; }
    // Clean ramp-down with valid 00..00 until rotor stops (up to 3 s)
    if (!goRun(ZERO7, 1200, false, 0, 100)) { Serial.println("# aborted"); return; }
    for (int w = 0; w < 6 && gH6 && (gL6[2] != 0 || gL6[3] != 0); w++) {
      if (!goRun(ZERO7, 400, false, 0, 100)) { Serial.println("# aborted"); return; }
    }
    goSummary(lab);
  }
  Serial.println("# done (bytes/nibbles where peakSpd16==0 are REQUIRED!)");
}

// ---------------------------------------------------------------- NEW: interactive 'run' console
// Keeps valid 00..00 streaming at 100 Hz so the unit stays armed and fault-free!
// Commands inside 'run':
//   0..6 <HEX>              set one byte (byte 6 masks to high nibble)
//   all B0 B1 B2 B3 B4 B5 B6  set all 7 bytes continuously
//   p [MS] B0..B6           pulse B0..B6 for MS ms then auto-return to 00..00
//   z / zero                return immediately to 00..00 (staying armed!)
//   q / stop                cleanly ramp to 00..00 for 1.5 s and exit
void cmdRun() {
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};
  uint8_t cur[7] = {0, 0, 0, 0, 0, 0, 0};
  uint8_t pulse[7] = {0};
  uint32_t pulseEndMs = 0;
  bool inPulse = false;

  Serial.println("# run: ARMED HEARTBEAT CONSOLE (streaming valid 00..00 @ 100 Hz)");
  Serial.println("#   z                       -> set 00 00 00 00 00 00 00 (idle armed)");
  Serial.println("#   <0..6> <HEX>            -> set byte N to HEX (e.g. '2 04')");
  Serial.println("#   all B0 B1 B2 B3 B4 B5 B6-> set all 7 bytes live");
  Serial.println("#   p <MS> B0 B1 B2 B3 B4 B5 B6 -> pulse for MS ms then return to cur");
  Serial.println("#   q                       -> ramp to 00..00 for 1.5 s and exit");

  goReset();
  uint32_t t0 = millis(), tNext = 0, tPrint = 0;
  CANFD_message_t m;
  bool dirty = false, active = true;
  String inLine;

  while (active) {
    uint32_t now = millis();
    if (inPulse && (int32_t)(now - pulseEndMs) >= 0) {
      inPulse = false;
      Serial.println("# pulse ended -> back to holding payload");
    }
    if (now >= tNext) {
      goSend(inPulse ? pulse : cur);
      tNext = now + 10;
    }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (gOvTripped) {
      memset(cur, 0, 7);
      inPulse = false;
      gOvTripped = false; // reset latch after zeroing cur so user stays protected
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
        memset(cur, 0, 7); inPulse = false;
        Serial.println("# holding 00 00 00 00 00 00 00");
      } else if (k == "s") {
        goLine(millis() - t0);
      } else if (k == "all" && nt >= 8) {
        for (int i = 0; i < 7; i++) cur[i] = (uint8_t)strtoul(tok[1 + i].c_str(), nullptr, 16);
        cur[6] &= 0xF0;
        inPulse = false;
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
        Serial.print("# b"); Serial.print(idx); Serial.print(" -> "); printHex(cur, 7); Serial.println();
      } else {
        Serial.println("# unknown run cmd (use: z, <0..6> <HEX>, all B0..B6, p <MS> B0..B6, s, q)");
      }
    }
  }

  Serial.println("# ramping down with valid 00..00 for 1.5 s...");
  goRun(ZERO7, 1500, true, millis() - t0, 100);
  Serial.println("# run exited cleanly.");
}

// ---------------------------------------------------------------- Legacy commands preserved
void cmdGo(uint32_t ms, const uint8_t *tpl) {
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};
  if (ms > 60000) ms = 60000;
  Serial.print("# go (with 600ms 00..00 pre-arm & 1500ms clean ramp-down) ");
  Serial.print(ms); Serial.print(" ms data "); printHex(tpl, 7); Serial.println(" (any key stops)");
  goReset();
  if (!goRun(ZERO7, 600, true, 0, 200)) { Serial.println("# aborted"); return; }
  bool ok = goRun(tpl, ms, true, 600, ms > 2000 ? 250 : 50);
  Serial.println(ok ? "# command -> 00..00 clean disarm" : "# STOPPED by key -> 00..00 clean disarm");
  goRun(ZERO7, 1500, true, 600 + ms, 100);
  goSummary("go");
}

void cmdKnock(uint32_t ms, bool solo, uint8_t val) {
  if (ms > 500) ms = 500;
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};
  goRun(ZERO7, 600, false, 0, 50);
  for (int v = solo ? 0 : -1; v < 7; v++) {
    uint8_t t[7];
    for (int i = 0; i < 7; i++) t[i] = solo ? 0 : (i == 6 ? 0x10 : 0x11);
    if (v >= 0) t[v] = solo ? (v == 6 ? (uint8_t)(val & 0xF0) : val) : 0;
    goReset();
    bool ok = goRun(ZERO7, 500, false, 0, 50);
    if (ok) ok = goRun(t, ms, false, 0, 50);
    if (ok) ok = goRun(ZERO7, 1500, false, ms, 50);
    for (int k = 0; k < 10 && ok && gL6[3] != 0; k++) ok = goRun(ZERO7, 500, false, 0, 50);
    char lab[40]; snprintf(lab, sizeof(lab), "%02X %02X %02X %02X %02X %02X %02X", t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
    goSummary(lab);
    if (!ok) { Serial.println("# STOPPED by key"); return; }
  }
  Serial.println(solo ? "# solo done" : "# knock done");
}

void cmdLive(uint8_t *t) {
  static const uint8_t ZERO7[7] = {0, 0, 0, 0, 0, 0, 0};
  Serial.print("# live (600ms 00..00 pre-arm first) data "); printHex(t, 7);
  Serial.println("  ('N VV' sets a byte, anything else ramps down)");
  goReset();
  if (!goRun(ZERO7, 600, true, 0, 200)) { Serial.println("# aborted"); return; }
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
      Serial.print("# set b"); Serial.print(n); Serial.print(" -> data "); printHex(t, 7); Serial.println();
      l = "";
    }
  }
  Serial.println("# ramping down with valid 00..00...");
  goRun(ZERO7, 1500, true, millis() - t0, 100);
  goSummary("live");
}

// ---------------------------------------------------------------- command line
String line;
uint32_t parseNum(const String &s) { return strtoul(s.c_str(), nullptr, 0); }

void help() {
  Serial.println(F(
    "=== M60/1 Arming & Throttling Commands ===\n"
    "  status            decode 0x6B (flags/fault80/spd16/cur) + 0x17B (tempC/48V)\n"
    "  kwpdtc            read KWP2000 fault codes on 0x7E6 (0x13/0x17/0x18, no seed/key)\n"
    "  kwpclear [reset]  clear KWP2000 fault codes on 0x7E6 (0x14 [+ 0x11 reset])\n"
    "  armtest [MS]      run 4-stage bench arming suite (default 80 ms pulse)\n"
    "  knock2 [MS]       continuous-heartbeat byte knockout (finds active bytes safely)\n"
    "  nibbleknock [MS]  continuous-heartbeat nibble knockout\n"
    "  run               interactive armed console (streams 00..00 @ 100Hz; live throttle!)\n"
    "  ctrmod 15|16      set 0x6D counter modulus (15 = 0..14 default, 16 = 0..15)\n"
    "=== Original m60_probe Commands ===\n"
    "  go MS B0..B6      pre-arm 00..00, stream B0..B6 for MS ms, clean 00..00 disarm\n"
    "  live B0..B6       pre-arm 00..00, stream B0..B6 interactively, clean disarm\n"
    "  knock [MS]        byte knockout | solo MS VV\n"
    "  sniff on|off | stats | clear | err | text | scan [ack] | uds ID XX.."));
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
  else if (c == "kwpdtc") cmdKwpDtc();
  else if (c == "kwpclear") cmdKwpClear(nt >= 2 && tok[1] == "reset");
  else if (c == "armtest") cmdArmTest(nt >= 2 ? parseNum(tok[1]) : 80);
  else if (c == "knock2") cmdKnock2(nt >= 2 ? parseNum(tok[1]) : 80, false);
  else if (c == "nibbleknock") cmdKnock2(nt >= 2 ? parseNum(tok[1]) : 80, true);
  else if (c == "run") cmdRun();
  else if (c == "ctrmod" && nt >= 2) {
    uint8_t m = (uint8_t)parseNum(tok[1]);
    if (m == 15 || m == 16) { gCtrMod = m; Serial.print("# ctrmod="); Serial.println(gCtrMod); }
    else Serial.println("# use 15 or 16");
  }
  else if (c == "scan") cmdScan(nt > 1 && tok[1] == "ack");
  else if (c == "rate" && nt >= 3) {
    bool ok = setRate(parseNum(tok[1]), parseNum(tok[2]));
    Serial.println(ok ? "ok" : "timing not possible");
  }
  else if (c == "sniff") { sniffing = (nt > 1 && tok[1] == "on"); Serial.println(sniffing ? "sniff on" : "sniff off"); }
  else if (c == "stats") cmdStats();
  else if (c == "clear") { resetStats(); Serial.println("cleared"); }
  else if (c == "err") printErrors();
  else if (c == "fdtx") { txAsFD = (nt > 1 && tok[1] == "on"); Serial.println(txAsFD ? "tx as FD" : "tx as classic"); }
  else if (c == "diagscan") cmdDiagScan();
  else if (c == "bits") { cmdBits(); setRate(curNom, curData); }
  else if (c == "text") cmdText17B();
  else if (c == "ctest") cmdCtest();
  else if (c == "cs2" && nt >= 3) cmdCs2(parseNum(tok[1]), strtoul(tok[2].c_str(), nullptr, 16), nt >= 4 ? parseNum(tok[3]) : 400, nt >= 5 ? (int)strtoul(tok[4].c_str(), nullptr, 16) : 0, nt >= 6 ? (int)strtoul(tok[5].c_str(), nullptr, 16) : 255);
  else if (c == "cs3" && nt >= 12) { uint8_t t[8]; for (int i = 0; i < 8; i++) t[i] = (uint8_t)strtoul(tok[4 + i].c_str(), nullptr, 16); cmdCs3(parseNum(tok[1]), strtoul(tok[2].c_str(), nullptr, 16), parseNum(tok[3]), t); }
  else if (c == "go" && nt >= 9) { uint8_t t[7]; for (int i = 0; i < 7; i++) t[i] = (uint8_t)strtoul(tok[2 + i].c_str(), nullptr, 16); cmdGo(parseNum(tok[1]), t); }
  else if (c == "live" && nt >= 8) { uint8_t t[7]; for (int i = 0; i < 7; i++) t[i] = (uint8_t)strtoul(tok[1 + i].c_str(), nullptr, 16); cmdLive(t); }
  else if (c == "knock") cmdKnock(nt >= 2 ? parseNum(tok[1]) : 120, false, 0);
  else if (c == "solo" && nt >= 3) cmdKnock(parseNum(tok[1]), true, (uint8_t)strtoul(tok[2].c_str(), nullptr, 16));
  else if (c == "crcscan") cmdCrcScan(nt >= 2 ? parseNum(tok[1]) : 400);
  else if (c == "svcscan" && nt >= 2) cmdSvcScan(parseNum(tok[1]));
  else if (c == "bw6d") cmdBW6D(nt >= 2 ? parseNum(tok[1]) : 400);
  else if (c == "p6d" && nt >= 2) cmdP6D(parseNum(tok[1]), nt >= 3 ? parseNum(tok[2]) : 8, nt >= 4 ? parseNum(tok[3]) : 500, nt >= 5 ? strtoul(tok[4].c_str(), nullptr, 16) : 0xFF);
  else if (c == "s6d" && nt >= 9) { uint8_t d[8]; for (uint8_t i = 0; i < 8; i++) d[i] = strtoul(tok[1 + i].c_str(), nullptr, 16); cmdS6D(d); }
  else if (c == "idscan") cmdIdScan(nt >= 2 ? parseNum(tok[1]) : 0x001, nt >= 3 ? parseNum(tok[2]) : 0x6FF);
  else if (c == "sweep" && nt >= 3) cmdSweep(parseNum(tok[1]), strtoul(tok[2].c_str(), nullptr, 16), nt >= 4 ? (int)strtoul(tok[3].c_str(), nullptr, 16) : -1);
  else if ((c == "ident" || c == "dtc" || c == "uds" || c == "send") && nt >= 2) {
    uint32_t id = parseNum(tok[1]);
    uint8_t first = 2; bool ext = false;
    if (nt > 2 && tok[2] == "ext") { ext = true; first = 3; }
    if (c == "ident") cmdIdent(id, ext);
    else if (c == "dtc") cmdDtc(id, ext);
    else {
      uint8_t b[8]; uint8_t n = 0;
      for (uint8_t i = first; i < nt && n < 8; i++) b[n++] = strtoul(tok[i].c_str(), nullptr, 16);
      if (c == "uds") printUds(udsRequest(id, ext, b, n, 1000));
      else { uint8_t d[8]; memset(d, PAD, 8); memcpy(d, b, n); sendRaw(id, ext, d, 8); Serial.println("sent"); drain(200, true); }
    }
  }
  else Serial.println("unknown command, type help");
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 200) {}
  initCrcTab();
  bool ok = setRate(curNom, curData);
  Serial.println(F("# m60_crack ready on CAN3 @ 500k classic. Type 'status', 'kwpdtc', 'armtest', or 'help'."));
  if (!ok) Serial.println("# default timing failed?");
}

bool wasConnected = false;

void loop() {
  bool c = (bool)Serial;
  if (c && !wasConnected) {
    delay(300);
    Serial.println("# connected — try: status -> kwpdtc -> armtest 80 -> knock2 80 -> run");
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

// ---------------------------------------------------------------- Remaining legacy helpers
void cmdSweep(uint32_t id, uint8_t svc, int hi) {
  Serial.print("# sweep svc 0x"); Serial.print(svc, HEX);
  if (hi >= 0) { Serial.print(" hi 0x"); Serial.print(hi, HEX); }
  Serial.println();
  const uint8_t ext[] = {0x10, 0x03};
  uint16_t hits = 0;
  for (int s = 0; s <= 0xFF; s++) {
    if ((s & 0x0F) == 0) udsRequest(id, false, ext, 2, 200);
    uint8_t p[3]; uint8_t n = 0;
    p[n++] = svc; if (hi >= 0) p[n++] = (uint8_t)hi; p[n++] = (uint8_t)s;
    int r = udsRequest(id, false, p, n, 150);
    if (r > 0 && udsBuf[0] != 0x7F) { Serial.print("+ "); Serial.print(s, HEX); printUds(r); hits++; }
  }
  Serial.print("# sweep done, hits="); Serial.println(hits);
}

uint8_t base6B[8]; uint8_t base17B2 = 0; bool haveBase = false;

void readBaseline() {
  uint32_t t0 = millis(); CANFD_message_t m; bool g6 = false, g17 = false;
  while (millis() - t0 < 300) {
    if (!fd.read(m)) continue;
    if (m.id == 0x6B) { memcpy(base6B, m.buf, 8); g6 = true; }
    if (m.id == 0x17B) { base17B2 = m.buf[2]; g17 = true; }
  }
  haveBase = g6 && g17;
}

void cmdIdScan(uint32_t from, uint32_t to) {
  readBaseline();
  if (!haveBase) { Serial.println("# no baseline from 0x6B/0x17B"); return; }
  uint16_t hits = 0;
  for (uint32_t id = from; id <= to; id++) {
    if (id == 0x6B || id == 0x17B || id >= 0x700) continue;
    uint8_t d[8] = {0};
    uint32_t t0 = millis(), tNext = 0; uint8_t ctr = 0;
    bool changed = false; CANFD_message_t m; uint32_t newId = 0;
    while (millis() - t0 < 250) {
      if (millis() >= tNext) { d[1] = ctr++ & 0x0F; sendRaw(id, false, d, 8); tNext = millis() + 10; }
      while (fd.read(m)) {
        if (m.id == 0x6B && memcmp(m.buf, base6B, 7) != 0) changed = true;
        else if (m.id != 0x6B && m.id != 0x17B && m.id != id) { changed = true; newId = m.id; }
        if (changed) break;
      }
      if (changed) break;
    }
    if (changed) {
      hits++;
      Serial.print("HIT after id 0x"); Serial.print(id, HEX);
      if (newId) { Serial.print("  new id 0x"); Serial.print(newId, HEX); }
      Serial.print("  last frame: "); printFrame("", m);
      delay(1500);
      readBaseline();
      if (hits > 20) break;
    }
  }
  Serial.print("# idscan done, hits="); Serial.println(hits);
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

uint8_t last6B[8]; uint8_t last17B[8]; bool haveLast = false;

bool statusChanged(const CANFD_message_t &m) {
  if (m.id == 0x6B) {
    if (!haveLast || memcmp(m.buf, last6B, 7) != 0) { memcpy(last6B, m.buf, 8); return true; }
  } else if (m.id == 0x17B) {
    bool ch = !haveLast || memcmp(m.buf + 4, last17B + 4, 4) != 0;
    if (ch) { memcpy(last17B, m.buf, 8); return true; }
  }
  return false;
}

void printState(const char *why) {
  Serial.print(why); Serial.print("  6B="); printHex(last6B, 8);
  Serial.print("  17B="); printHex(last17B, 8); Serial.println();
}

bool stream6D(uint8_t *d, uint32_t ms, uint8_t &ctr, const char *tag) {
  uint32_t t0 = millis(), tNext = 0; CANFD_message_t m;
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); return false; }
    if (millis() >= tNext) {
      d[1] = (d[1] & 0xF0) | (ctr++ & 0x0F);
      sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
    }
    while (fd.read(m)) {
      if (statusChanged(m)) { haveLast = true; printState(tag); }
    }
  }
  return true;
}

void cmdP6D(uint8_t idx, uint8_t step, uint32_t hold, uint8_t maxv) {
  if (idx > 7) return;
  uint8_t d[8] = {0}; uint8_t ctr = 0; haveLast = false;
  if (!stream6D(d, 1000, ctr, "base")) return;
  for (uint16_t v = 0; v <= maxv; v += step) {
    memset(d, 0, 8); d[idx] = (uint8_t)v;
    char tag[24]; snprintf(tag, sizeof(tag), "b%u=%02X", idx, (unsigned)v);
    if (!stream6D(d, hold, ctr, tag)) return;
  }
}

void cmdS6D(uint8_t *d) {
  uint8_t ctr = 0; haveLast = false;
  stream6D(d, 600000, ctr, "s6d");
}

void cmdBW6D(uint32_t hold) {
  uint8_t d[8] = {0}; uint8_t ctr = 0; haveLast = false;
  if (!stream6D(d, 1000, ctr, "base")) return;
  for (uint8_t i = 0; i < 8; i++) {
    for (uint8_t b = 0; b < 8; b++) {
      if (i == 1 && b < 4) continue;
      memset(d, 0, 8); d[i] = (uint8_t)(1 << b);
      char tag[24]; snprintf(tag, sizeof(tag), "b%u bit%u", i, b);
      if (!stream6D(d, hold, ctr, tag)) return;
    }
  }
}

int ctRun(const char *name, uint8_t mode, uint8_t ctrByte, uint8_t ctrShift, uint8_t len, uint16_t period) {
  uint8_t d[8]; uint8_t ctr = 0;
  uint32_t t0 = millis(), tNext = 0; uint32_t seen = 0, missing = 0; CANFD_message_t m;
  while (millis() - t0 < 5000) {
    if (Serial.available()) return -2;
    uint32_t el = millis() - t0;
    if (el < 3000 && mode != 0 && millis() >= tNext) {
      memset(d, 0, 8);
      uint8_t c = ctr;
      if (mode == 1) ctr = (ctr + 1) & 0x0F;
      else if (mode == 2) c = 0;
      else if (mode == 3) c = random(16);
      else if (mode == 4) ctr = (ctr + 2) & 0x0F;
      else if (mode == 5) ctr = (ctr + 1) % 15;
      d[ctrByte] |= (uint8_t)(c << ctrShift);
      CANFD_message_t f; f.id = 0x6D; f.flags.extended = 0; f.edl = 0; f.brs = 0; f.len = len;
      memcpy(f.buf, d, 8); fd.write(f);
      tNext = millis() + period;
    }
    while (fd.read(m)) {
      if (m.id == 0x6B && el >= 1000 && el < 3000) { seen++; if (m.buf[0] & 0x40) missing++; }
    }
  }
  int pct = seen ? (int)(missing * 100 / seen) : -1;
  if (pct >= 0) { Serial.print(pct); Serial.print("%  "); }
  Serial.println(name);
  return pct;
}

void cmdCtest() {
  struct T { const char *n; uint8_t mode, b, sh, len; uint16_t per; };
  const T tests[] = {
    {"no 0x6D", 0, 1, 0, 8, 10},
    {"ctr b1 0-F 10ms", 1, 1, 0, 8, 10},
    {"ctr wraps 0-E", 5, 1, 0, 8, 10},
  };
  for (const T &t : tests) if (ctRun(t.n, t.mode, t.b, t.sh, t.len, t.per) == -2) return;
}

void cmdSvcScan(uint32_t id) {
  const uint8_t ext[] = {0x10, 0x03};
  for (uint16_t sid = 1; sid <= 0xBE; sid++) {
    if (sid == 0x3F) { sid = 0x7F; continue; }
    if (sid == 0x04 || sid == 0x10 || sid == 0x11 || sid == 0x14 || sid == 0x28 || sid == 0x85) continue;
    if ((sid & 7) == 0) udsRequest(id, false, ext, 2, 200);
    uint8_t p[1] = {(uint8_t)sid};
    int r = udsRequest(id, false, p, 1, 150);
    if (r < 0) continue;
    if (r >= 3 && udsBuf[0] == 0x7F && udsBuf[2] == 0x11) continue;
    Serial.print("SID "); printHexByte((uint8_t)sid); printUds(r);
  }
}

uint8_t csBase6B[7]; bool csB2seen[256]; uint8_t csBase17hi[4];

int csStream(const uint8_t *tab, uint8_t init, uint8_t layout, uint32_t ms, bool learn, CANFD_message_t &hitF) {
  uint32_t t0 = millis(), tNext = 0; CANFD_message_t m; int res = 0;
  uint8_t cb = layout == 0 ? 1 : 6, kb = layout == 0 ? 0 : 7;
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); return -1; }
    if (millis() >= tNext) {
      uint8_t d[8] = {0};
      d[cb] = csCtr; csCtr = (csCtr + 1) % 15;
      if (tab) { uint8_t c = init; for (uint8_t i = 0; i < 8; i++) if (i != kb) c = tab[c ^ d[i]]; d[kb] = c; }
      sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
    }
    while (fd.read(m)) {
      bool settle = learn && (millis() - t0 < 600);
      if (m.id == 0x6B) {
        if (learn) memcpy(csBase6B, m.buf, 7);
        else if (memcmp(m.buf, csBase6B, 7) != 0 && !res) { res = 1; hitF = m; }
      } else if (m.id == 0x17B) {
        if (learn) { if (!settle) csB2seen[m.buf[2]] = true; memcpy(csBase17hi, m.buf + 4, 4); }
        else if ((!csB2seen[m.buf[2]] || memcmp(m.buf + 4, csBase17hi, 4) != 0) && !res) { res = 1; hitF = m; }
      } else if (m.id != 0x6D && !learn && !res) { res = 1; hitF = m; }
    }
  }
  return res;
}

void cmdCrcScan(uint32_t hold) {
  const uint8_t polys[] = {0x1D, 0x2F, 0x07};
  static uint8_t tab[256];
  CANFD_message_t hf;
  memset(csB2seen, 0, sizeof(csB2seen));
  if (csStream(nullptr, 0, 0, 3000, true, hf) < 0) return;
  for (uint8_t layout = 0; layout < 2; layout++) {
    for (uint8_t p = 0; p < 3; p++) {
      for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ polys[p]) : (uint8_t)(c << 1); tab[i] = c; }
      for (int init = 0; init < 256; init++) {
        int r = csStream(tab, (uint8_t)init, layout, hold, false, hf);
        if (r < 0) return;
        if (r == 1) {
          Serial.print("HIT layout "); Serial.print(layout); Serial.print(" poly "); Serial.print(polys[p], HEX);
          Serial.print(" init "); Serial.print(init, HEX); printFrame(" -> ", hf);
        }
      }
    }
  }
}

void cmdCs2(uint8_t layout, uint8_t poly, uint32_t hold, int from, int to) {
  static uint8_t tab[256];
  for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1); tab[i] = c; }
  uint8_t l6[8], l17[8]; bool h6 = false, h17 = false; CANFD_message_t m;
  uint8_t cb = layout == 0 ? 1 : 6, kb = layout == 0 ? 0 : 7;
  for (int init = from; init <= to; init++) {
    uint32_t t0 = millis(), tNext = 0;
    while (millis() - t0 < hold) {
      if (Serial.available()) { while (Serial.available()) Serial.read(); return; }
      if (millis() >= tNext) {
        uint8_t d[8] = {0};
        d[cb] = csCtr; csCtr = (csCtr + 1) % 15;
        uint8_t c = (uint8_t)init; for (uint8_t i = 0; i < 8; i++) if (i != kb) c = tab[c ^ d[i]]; d[kb] = c;
        sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
      }
      while (fd.read(m)) {
        if (m.id == 0x6B && (!h6 || memcmp(m.buf, l6, 8) != 0)) { Serial.print("init "); Serial.print(init, HEX); Serial.print(" 6B="); printHex(m.buf, 8); Serial.println(); memcpy(l6, m.buf, 8); h6 = true; }
        else if (m.id == 0x17B && (!h17 || memcmp(m.buf + 2, l17 + 2, 6) != 0)) { memcpy(l17, m.buf, 8); h17 = true; }
      }
    }
  }
}

void cmdCs3(uint8_t layout, uint8_t poly, uint32_t hold, const uint8_t *tpl) {
  static uint8_t tab[256];
  for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1); tab[i] = c; }
  uint8_t l6[8], l17[8]; bool h6 = false, h17 = false; CANFD_message_t m;
  uint8_t cb = layout == 0 ? 1 : 6, kb = layout == 0 ? 0 : 7;
  for (int init = 0; init <= 255; init++) {
    uint32_t t0 = millis(), tNext = 0;
    while (millis() - t0 < hold) {
      if (Serial.available()) { while (Serial.available()) Serial.read(); return; }
      if (millis() >= tNext) {
        uint8_t d[8]; memcpy(d, tpl, 8);
        d[cb] = (uint8_t)((tpl[cb] & 0xF0) | csCtr); csCtr = (csCtr + 1) % 15;
        uint8_t c = (uint8_t)init; for (uint8_t i = 0; i < 8; i++) if (i != kb) c = tab[c ^ d[i]]; d[kb] = c;
        sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
      }
      while (fd.read(m)) {
        if (m.id == 0x6B && (!h6 || memcmp(m.buf, l6, 8) != 0)) { Serial.print("init "); Serial.print(init, HEX); Serial.print(" 6B="); printHex(m.buf, 8); Serial.println(); memcpy(l6, m.buf, 8); h6 = true; }
        else if (m.id == 0x17B && (!h17 || memcmp(m.buf + 2, l17 + 2, 6) != 0)) { memcpy(l17, m.buf, 8); h17 = true; }
      }
    }
  }
}
