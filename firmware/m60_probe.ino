// m60_probe.ino - bench discovery tool for the Mercedes M256 electric
// auxiliary compressor (M60/1) on the Teensy 4.x CAN3 (CAN FD) port.
//
// SAFETY: run this with 12V + CAN ONLY. Keep the 48V feed disconnected.
// Some commands transmit frames, and we don't yet know which IDs the unit
// treats as commands.
//
// Library: FlexCAN_T4 (ships with Teensyduino).
// Serial: 115200 (USB, the baud setting is ignored). Type "help".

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
bool txAsFD = false;      // send our requests as classic frames by default
bool sniffing = false;    // print every received frame
const uint8_t PAD = 0xAA; // ISO-TP padding byte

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
void printHex(const uint8_t *b, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) { if (b[i] < 0x10) Serial.print('0'); Serial.print(b[i], HEX); if (i + 1 < n) Serial.print(' '); }
}

void printFrame(const char *tag, const CANFD_message_t &m) {
  Serial.print(tag); Serial.print(','); Serial.print(millis()); Serial.print(",0x");
  Serial.print(m.id, HEX); Serial.print(m.flags.extended ? ",EXT" : ",STD");
  Serial.print(m.edl ? ",FD" : ",CL"); Serial.print(m.brs ? ",BRS," : ",---,");
  Serial.print(m.len); Serial.print(','); printHex(m.buf, m.len); Serial.println();
}

void printErrors() {
  uint32_t ecr = FLEXCANb_ECR(CAN3);
  uint32_t esr = FLEXCANb_ESR1(CAN3); // error bits clear on read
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
  // Normal mode (not listen-only): on a 2-node bench the unit needs our ACK,
  // otherwise it just retransmits and we never see a complete frame.
  bool ok = fd.setBaudRate(cfg, TX);
  curNom = nom; curData = data;
  (void)FLEXCANb_ESR1(CAN3); // clear latched error bits
  return ok;
}

void drain(uint32_t ms, bool print, const char *tag = "RX") {
  uint32_t t0 = millis();
  CANFD_message_t m;
  while (millis() - t0 < ms) {
    while (fd.read(m)) { noteFrame(m); if (print) printFrame(tag, m); }
  }
}

// ---------------------------------------------------------------- tx helpers
bool sendRaw(uint32_t id, bool ext, const uint8_t *d, uint8_t len) {
  CANFD_message_t m;
  m.id = id; m.flags.extended = ext;
  m.edl = txAsFD; m.brs = txAsFD;
  m.len = len;
  memcpy(m.buf, d, len);
  return fd.write(m);
}

// Did our last frame get ACKed by someone at this bit rate?
// Sends one frame, then checks for ACK errors / rising TX error count.
bool ackProbe() {
  uint8_t tecBefore = FLEXCANb_ECR(CAN3) & 0xFF;
  (void)FLEXCANb_ESR1(CAN3);
  // TesterPresent, suppress-positive-response, to the OBD functional ID.
  // Chosen because it is the least likely payload to mean anything else.
  uint8_t d[8] = {0x02, 0x3E, 0x80, PAD, PAD, PAD, PAD, PAD};
  sendRaw(0x7DF, false, d, 8);
  delay(30);
  uint32_t esr = FLEXCANb_ESR1(CAN3);
  uint8_t tecAfter = FLEXCANb_ECR(CAN3) & 0xFF;
  return !(esr & (1UL << 13)) && tecAfter <= tecBefore;
}

// ---------------------------------------------------------------- scan
int bestRate = -1;   // filled by cmdScan
uint32_t hitId = 0; bool hitExt = false; bool haveHit = false;

void cmdScan(bool withAck) {
  uint32_t bestFrames = 0; int firstAck = -1;
  Serial.println("# scan: listening 4 s per rate (normal/ACK mode, no TX unless 'scan ack')");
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
  Serial.println("# scan done. Rates with frames>0 (or ACK=yes) are candidates. Use: rate <nom> <data>");
  setRate(500000, 2000000);
}

// ---------------------------------------------------------------- stats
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

// ---------------------------------------------------------------- UDS / ISO-TP
uint8_t udsBuf[512];
int udsLen = 0;
uint32_t udsRespId = 0;

// Single-frame request, single or multi-frame response. Returns response length or -1.
int udsRequest(uint32_t reqId, bool ext, const uint8_t *p, uint8_t plen, uint32_t timeoutMs = 300) {
  if (plen > 7) return -1;
  uint8_t d[8]; memset(d, PAD, 8);
  d[0] = plen; memcpy(d + 1, p, plen);
  CANFD_message_t m;
  while (fd.read(m)) noteFrame(m); // flush
  sendRaw(reqId, ext, d, 8);

  uint32_t t0 = millis();
  int total = -1; udsLen = 0; uint8_t nextSeq = 1;
  while (millis() - t0 < timeoutMs) {
    if (!fd.read(m)) continue;
    noteFrame(m);
    if (m.id == reqId || m.len < 2) continue;
    uint8_t pci = m.buf[0] >> 4;
    if (total < 0) {
      if (pci == 0 && (m.buf[0] & 0xF) > 0) {              // single frame
        uint8_t n = m.buf[0] & 0xF;
        if (n > m.len - 1) continue;
        // 7F xx 78 = response pending: keep waiting
        if (n >= 3 && m.buf[1] == 0x7F && m.buf[3] == 0x78) { t0 = millis(); timeoutMs = 2000; continue; }
        if (m.buf[1] != (p[0] + 0x40) && m.buf[1] != 0x7F) continue; // not ours
        memcpy(udsBuf, m.buf + 1, n); udsLen = n; udsRespId = m.id;
        return n;
      }
      if (pci == 1) {                                         // first frame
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

// Scan for the diagnostic address: TesterPresent (with response) to every ID in a range.
void cmdDiagScan() {
  Serial.println("# diagscan: 11-bit 0x600-0x7FF, then 29-bit 0x18DAxxF1 (48V must be OFF)");
  if (!ackProbe()) {
    Serial.println("# nobody ACKed at this rate - unit asleep, wrong rate, or wiring/termination. Aborting.");
    printErrors();
    setRate(curNom, curData); // clear the stuck retransmission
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
  Serial.println("# ReadDTCByStatusMask(FF)");
  printUds(udsRequest(reqId, ext, p, 3, 1000));
}


// ---------------------------------------------------------------- bit-width scope
// Reads the CAN3 transceiver RX pin directly (Teensy 4.x pin 30) and measures
// pulse widths. The shortest common pulse = one bit time = the real bit rate,
// no guessing. CAN controller is not attached while this runs (no ACKs sent).
const uint8_t CAN3_RX_PIN = 30;

void cmdBits() {
  Serial.println(F("# bits: measuring raw pulse widths on CAN3 RX (pin 30) for up to 3 s"));
  pinMode(CAN3_RX_PIN, INPUT);
  pinMode(31, OUTPUT); digitalWriteFast(31, HIGH); // hold our TX recessive: only the unit can drive the bus
  ARM_DEMCR |= ARM_DEMCR_TRCENA; ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
  const uint32_t CPN = F_CPU_ACTUAL / 1000000; // cycles per microsecond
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
  if (n < 10) { Serial.println(F("# almost no activity on RX: unit silent (or RX pin not 30)")); return; }
  // histogram of pulse widths below 20 us, 50 ns buckets
  static uint16_t h[400]; memset(h, 0, sizeof(h));
  uint32_t minNs = 0xFFFFFFFF;
  for (uint16_t i = 1; i < n; i++) {
    uint32_t ns = (uint64_t)w[i] * 1000 / CPN;
    if (ns < 20000) { h[ns / 50]++; if (ns < minNs && ns > 80) minNs = ns; }
  }
  Serial.print("# shortest pulse (ns): "); Serial.println(minNs);
  Serial.println(F("# width_ns : count  (top buckets)"));
  for (uint16_t b = 0; b < 400; b++) {
    if (h[b] >= 3) { Serial.print("  "); Serial.print(b * 50); Serial.print("-"); Serial.print(b * 50 + 49);
      Serial.print(" : "); Serial.println(h[b]); }
  }
  Serial.println(F("# first 120 pulses (level:ns):"));
  for (uint16_t i = 1; i < n && i < 121; i++) {
    Serial.print(lvl[i]); Serial.print(':'); Serial.print((uint32_t)((uint64_t)w[i] * 1000 / CPN));
    Serial.print(i % 12 == 0 ? "\n" : "  ");
  }
  Serial.println();
}

// ---------------------------------------------------------------- command line
String line;

uint32_t parseNum(const String &s) { return strtoul(s.c_str(), nullptr, 0); }

void help() {
  Serial.println(F(
    "commands (48V OFF for anything that transmits):\n"
    "  scan              listen at each bit rate pair, report frames/errors (no TX)\n"
    "  scan ack          same, plus one TesterPresent per rate to test for an ACK\n"
    "  rate N D          set nominal/data rate, e.g. rate 500000 2000000\n"
    "  sniff on|off      print every frame: RX,ms,id,STD/EXT,FD/CL,BRS,len,data\n"
    "  stats             per-ID count, average interval, last data\n"
    "  clear             reset stats\n"
    "  err               print error counters/flags\n"
    "  fdtx on|off       send our requests as FD frames (default classic)\n"
    "  bits              measure raw bit widths on the RX pin (true bit rate)\n"
    "  diagscan          find the diagnostic request ID (TesterPresent sweep)\n"
    "  ident ID [ext]    read identification DIDs, e.g. ident 0x7E5\n"
    "  dtc ID [ext]      read stored fault codes\n"
    "  uds ID [ext] XX.. send raw UDS service bytes, e.g. uds 0x7E5 22 F1 87\n"
    "  sweep ID SVC [HI] try SVC [HI] 00..FF, print positive answers only\n"
    "  send ID [ext] XX.. send one raw 8-byte frame (padded with AA)"));
}

void handle(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;
  Serial.print("> "); Serial.println(cmd);
  // split
  String tok[12]; uint8_t nt = 0; int pos = 0;
  while (nt < 12 && pos < (int)cmd.length()) {
    int sp = cmd.indexOf(' ', pos); if (sp < 0) sp = cmd.length();
    if (sp > pos) tok[nt++] = cmd.substring(pos, sp);
    pos = sp + 1;
  }
  String c = tok[0];
  if (c == "help") help();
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
  while (!Serial && millis() - t0 < 100) {}
  bool ok = setRate(curNom, curData);
  Serial.println(F("# m60_probe ready on CAN3 @ 500k/2M. 12V + CAN only, 48V OFF. Type help."));
  if (!ok) Serial.println("# default timing failed?");
}

// Runs the whole discovery sequence each time a serial monitor connects,
// so no typing is needed.
void autoRun() {
  Serial.println(F("\n######## M60/1 AUTO PROBE ########"));
  resetStats(); bestRate = -1; haveHit = false;
  cmdBits();
  cmdBits();
  cmdScan(false);
  if (bestRate < 0) cmdScan(true);
  if (bestRate < 0) {
    Serial.println(F("# RESULT: no traffic and no ACK at any rate. Unit asleep, or CAN H/L, ground or termination problem."));
    return;
  }
  setRate(SCAN_RATES[bestRate].nom, SCAN_RATES[bestRate].data);
  Serial.print("# using rate "); Serial.print(curNom); Serial.print("/"); Serial.println(curData);
  Serial.println(F("# first 40 frames:"));
  resetStats();
  uint32_t t0 = millis(); uint16_t shown = 0; CANFD_message_t m;
  while (millis() - t0 < 10000) {
    while (fd.read(m)) { noteFrame(m); if (shown < 40) { printFrame("RX", m); shown++; } }
  }
  Serial.println(F("# 10 s stats:"));
  cmdStats();
  printErrors();
  cmdDiagScan();
  if (haveHit) {
    cmdIdent(hitId, hitExt);
    cmdDtc(hitId, hitExt);
    const uint8_t ses[] = {0x10, 0x03};
    Serial.println("# extended session test"); printUds(udsRequest(hitId, hitExt, ses, 2, 1000));
  }
  Serial.println(F("######## AUTO PROBE DONE ########"));
}

bool wasConnected = false;

void loop() {
  bool c = (bool)Serial;
  if (c && !wasConnected) { delay(500); Serial.println("# connected, autorun off"); }
  wasConnected = c;
  CANFD_message_t m;
  while (fd.read(m)) { noteFrame(m); if (sniffing) printFrame("RX", m); }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handle(line); line = ""; }
    else if (line.length() < 200) line += ch;
  }
}

// ---------------------------------------------------------------- service sweep
// sweep ID SVC      -> tries SVC 00..FF (e.g. 1A = KWP read ECU id, 21 = KWP read local id)
// sweep ID SVC HI   -> tries SVC HI 00..FF (e.g. 22 F1 = UDS DIDs F100-F1FF)
// Prints only positive answers. Re-enters extended session every 16 requests.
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

// ---------------------------------------------------------------- command-ID search
// idscan [from] [to] : for each 11-bit ID, send an 8-byte frame every 10 ms for
// 250 ms (byte1 = rolling counter 00-0F, rest 00) and watch the compressor's own
// status. Prints any ID after which 0x6B changes, 0x17B byte 2 changes, or a
// new ID appears. Skips 0x6B, 0x17B and the diagnostic range >= 0x700.
// Run with the 48V current limit LOW (1-2 A).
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
  if (!haveBase) { Serial.println("# no baseline from 0x6B/0x17B - is the unit powered?"); return; }
  Serial.print("# idscan 0x"); Serial.print(from, HEX); Serial.print("-0x"); Serial.print(to, HEX);
  Serial.print("  baseline 0x6B="); printHex(base6B, 8);
  Serial.print("  0x17B b2="); Serial.println(base17B2, HEX);
  uint16_t hits = 0;
  for (uint32_t id = from; id <= to; id++) {
    if (id == 0x6B || id == 0x17B || id >= 0x700) continue;
    if ((id & 0x3F) == 0) { Serial.print(". 0x"); Serial.println(id, HEX); }
    uint8_t d[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t t0 = millis(), tNext = 0; uint8_t ctr = 0;
    bool changed = false; CANFD_message_t m; uint32_t newId = 0;
    while (millis() - t0 < 250) {
      if (millis() >= tNext) { d[1] = ctr++ & 0x0F; sendRaw(id, false, d, 8); tNext = millis() + 10; }
      while (fd.read(m)) {
        if (m.id == 0x6B && memcmp(m.buf, base6B, 7) != 0) changed = true;
        else if (m.id == 0x17B && (m.buf[2] & 0xFE) != (base17B2 & 0xFE)) changed = true;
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
      // let it settle back before continuing
      delay(1500);
      readBaseline();
      Serial.print("  new baseline 0x6B="); printHex(base6B, 8);
      Serial.print("  0x17B b2="); Serial.println(base17B2, HEX);
      if (hits > 20) { Serial.println("# too many hits, stopping"); break; }
    }
  }
  Serial.print("# idscan done, hits="); Serial.println(hits);
}

// ---------------------------------------------------------------- 0x17B text decode
// 0x17B byte0 carries one character per counter value (byte1). Collect a full
// cycle and print it as text.
void cmdText17B() {
  char page[32]; bool got[32]; memset(got, 0, sizeof(got));
  uint32_t t0 = millis(); CANFD_message_t m;
  while (millis() - t0 < 4000) {
    if (!fd.read(m) || m.id != 0x17B) continue;
    uint8_t c = m.buf[1] & 0x1F; page[c] = (char)m.buf[0]; got[c] = true;
  }
  Serial.println("# 0x17B byte0 by counter (hex / char):");
  for (uint8_t i = 0; i < 32; i++) {
    Serial.print(i < 0x10 ? " 0" : " "); Serial.print(i, HEX); Serial.print(':');
    if (!got[i]) { Serial.print("--  "); continue; }
    uint8_t b = (uint8_t)page[i];
    if (b < 0x10) Serial.print('0');
    Serial.print(b, HEX);
    Serial.print((b >= 32 && b < 127) ? (char)b : '.'); Serial.print(' ');
    if ((i & 7) == 7) Serial.println();
  }
  Serial.print("# text: ");
  for (uint8_t i = 0; i < 32; i++) Serial.print(got[i] && page[i] >= 32 && page[i] < 127 ? page[i] : '.');
  Serial.println();
}

// ---------------------------------------------------------------- 0x6D payload probe
// p6d IDX [STEP] [HOLD_MS] [MAX] : stream 0x6D every 10 ms (byte1 low nibble =
// counter), stepping byte IDX from 0 to MAX. Prints every change in the
// compressor's status. Any serial input aborts. Default step 8, hold 500, max FF.
// s6d B0..B7 : stream one fixed payload (counter added into byte1 low nibble)
// until any serial input, printing status changes.
uint8_t last6B[8]; uint8_t last17B[8]; bool haveLast = false;

bool statusChanged(const CANFD_message_t &m) {
  if (m.id == 0x6B) {
    if (!haveLast || memcmp(m.buf, last6B, 7) != 0) { memcpy(last6B, m.buf, 8); return true; }
  } else if (m.id == 0x17B) {
    // compare byte2 (minus flicker bit) and bytes 4-7; ignore text, counter, voltage
    bool ch = !haveLast || ((m.buf[2] & 0xFE) != (last17B[2] & 0xFE)) || memcmp(m.buf + 4, last17B + 4, 4) != 0;
    if (ch) { memcpy(last17B, m.buf, 8); return true; }
  }
  return false;
}

void printState(const char *why) {
  Serial.print(why); Serial.print("  6B="); printHex(last6B, 8);
  Serial.print("  17B="); printHex(last17B, 8); Serial.println();
}

// stream for ms, return false if aborted by serial input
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
  if (idx > 7) { Serial.println("idx 0-7"); return; }
  Serial.print("# p6d byte "); Serial.print(idx); Serial.print(" step "); Serial.print(step);
  Serial.print(" hold "); Serial.print(hold); Serial.print(" max "); Serial.println(maxv, HEX);
  Serial.println("# any key aborts");
  uint8_t d[8] = {0}; uint8_t ctr = 0; haveLast = false;
  if (!stream6D(d, 1000, ctr, "base")) { Serial.println("# aborted"); return; }
  printState("# baseline (all zero)");
  for (uint16_t v = 0; v <= maxv; v += step) {
    memset(d, 0, 8); d[idx] = (uint8_t)v;
    char tag[24]; snprintf(tag, sizeof(tag), "b%u=%02X", idx, (unsigned)v);
    if (!stream6D(d, hold, ctr, tag)) { Serial.println("# aborted"); return; }
  }
  memset(d, 0, 8);
  stream6D(d, 500, ctr, "back to 0");
  Serial.println("# p6d done");
}

void cmdS6D(uint8_t *d) {
  Serial.print("# s6d streaming "); printHex(d, 8); Serial.println("  (any key stops)");
  uint8_t ctr = 0; haveLast = false;
  stream6D(d, 600000, ctr, "s6d");
  Serial.println("# s6d stopped");
}

// bw6d [HOLD_MS] : walk a single set bit through all 64 bit positions of 0x6D
// (byte1 bits 0-3 are the counter, so those 4 are skipped). Any key aborts.
void cmdBW6D(uint32_t hold) {
  Serial.println("# bw6d: single-bit walk through 0x6D (any key aborts)");
  uint8_t d[8] = {0}; uint8_t ctr = 0; haveLast = false;
  if (!stream6D(d, 1000, ctr, "base")) { Serial.println("# aborted"); return; }
  printState("# baseline (all zero)");
  for (uint8_t i = 0; i < 8; i++) {
    for (uint8_t b = 0; b < 8; b++) {
      if (i == 1 && b < 4) continue;
      memset(d, 0, 8); d[i] = (uint8_t)(1 << b);
      char tag[24]; snprintf(tag, sizeof(tag), "b%u bit%u (%02X)", i, b, d[i]);
      if (!stream6D(d, hold, ctr, tag)) { Serial.println("# aborted"); return; }
    }
  }
  memset(d, 0, 8);
  stream6D(d, 500, ctr, "back to 0");
  Serial.println("# bw6d done");
}

// ---------------------------------------------------------------- 0x6D acceptance tests
// ctest : streams 0x6D variants (all data zero) and reports how often the
// compressor's "command missing" flag (0x6B byte0 bit6) is set. 100% = rejected
// or not seen, 0% = accepted. Each variant: 3 s streaming (last 2 s measured),
// then 2 s silence so the flag can come back. Any key aborts.
// mode: 0 none, 1 normal ctr, 2 frozen, 3 random, 4 step 2, 5 wrap 0-14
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
  Serial.print(pct < 0 ? "  -- " : (pct < 10 ? "   " : (pct < 100 ? "  " : " ")));
  if (pct >= 0) { Serial.print(pct); Serial.print("%"); }
  Serial.print("  missing   "); Serial.println(name);
  return pct;
}

void cmdCtest() {
  Serial.println("# ctest: % of time 0x6B says 'command missing' (0% = accepted, 100% = not)");
  struct T { const char *n; uint8_t mode, b, sh, len; uint16_t per; };
  const T tests[] = {
    {"no 0x6D at all (reference)",            0, 1, 0, 8, 10},
    {"ctr b1 low nibble, 0-F, 10 ms (baseline)", 1, 1, 0, 8, 10},
    {"counter frozen at 0",                   2, 1, 0, 8, 10},
    {"counter random",                        3, 1, 0, 8, 10},
    {"counter steps by 2",                    4, 1, 0, 8, 10},
    {"counter wraps 0-E (AUTOSAR P1 style)",  5, 1, 0, 8, 10},
    {"ctr b1 HIGH nibble",                    1, 1, 4, 8, 10},
    {"ctr b0 low nibble",                     1, 0, 0, 8, 10},
    {"ctr b2 low nibble",                     1, 2, 0, 8, 10},
    {"ctr b7 low nibble",                     1, 7, 0, 8, 10},
    {"length 7",                              1, 1, 0, 7, 10},
    {"length 6",                              1, 1, 0, 6, 10},
    {"length 4",                              1, 1, 0, 4, 10},
    {"period 20 ms",                          1, 1, 0, 8, 20},
    {"period 50 ms",                          1, 1, 0, 8, 50},
    {"period 100 ms",                         1, 1, 0, 8, 100},
    {"period 200 ms",                         1, 1, 0, 8, 200},
    {"period 500 ms",                         1, 1, 0, 8, 500},
  };
  for (const T &t : tests) {
    if (ctRun(t.n, t.mode, t.b, t.sh, t.len, t.per) == -2) { while (Serial.available()) Serial.read(); Serial.println("# aborted"); return; }
  }
  Serial.println("# ctest done");
}

// ---------------------------------------------------------------- diagnostic service scan
// svcscan ID : sends each diagnostic service ID with no parameters (extended
// session) and lists every service that answers anything other than
// "service not supported" (NRC 0x11). Nothing is executed: a bare service ID is
// rejected for length/sub-function before it can act. Services that could act
// with no parameters (04, 11, 14, 28, 85) are skipped.
void cmdSvcScan(uint32_t id) {
  Serial.println("# svcscan: services that exist (anything but NRC 0x11)");
  const uint8_t ext[] = {0x10, 0x03};
  uint16_t n11 = 0, silent = 0, found = 0;
  for (uint16_t sid = 1; sid <= 0xBE; sid++) {
    if (sid == 0x3F) { sid = 0x7F; continue; }
    if (sid == 0x04 || sid == 0x10 || sid == 0x11 || sid == 0x14 || sid == 0x28 || sid == 0x85) continue;
    if ((sid & 7) == 0) udsRequest(id, false, ext, 2, 200);
    uint8_t p[1] = {(uint8_t)sid};
    int r = udsRequest(id, false, p, 1, 150);
    if (r < 0) { silent++; continue; }
    if (r >= 3 && udsBuf[0] == 0x7F && udsBuf[2] == 0x11) { n11++; continue; }
    found++;
    Serial.print("SID "); if (sid < 0x10) Serial.print('0'); Serial.print(sid, HEX); printUds(r);
  }
  Serial.print("# svcscan done: exist="); Serial.print(found);
  Serial.print(" not-supported="); Serial.print(n11);
  Serial.print(" silent="); Serial.println(silent);
}

// ---------------------------------------------------------------- 0x6D checksum search
// crcscan [HOLD_MS] : streams all-zero 0x6D frames (counter 0-14) with a CRC-8
// byte, trying every start value 00-FF for polys 1D / 2F / 07 in two layouts:
//   layout 0: CRC in byte 0, counter in byte 1 low nibble, CRC over bytes 1-7
//   layout 1: CRC in byte 7, counter in byte 6 low nibble, CRC over bytes 0-6
// (Any hidden Data ID, init or final XOR is equivalent to one of the 256 start
// values.) Reports any candidate after which the compressor's status differs
// from the baseline learned with a zero checksum. Data is always zero = zero
// request. Any key aborts.
uint8_t csBase6B[7]; bool csB2seen[256]; uint8_t csBase17hi[4]; uint8_t csCtr = 0;

// returns 0 ok, 1 hit, -1 aborted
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
  CANFD_message_t hf; uint16_t hits = 0;
  Serial.println("# crcscan: zero-data 0x6D with every CRC-8 start value (any key aborts)");
  memset(csB2seen, 0, sizeof(csB2seen));
  if (csStream(nullptr, 0, 0, 3000, true, hf) < 0) { Serial.println("# aborted"); return; }
  Serial.print("# baseline 6B="); printHex(csBase6B, 7); Serial.print("  17B b2 seen:");
  for (int i = 0; i < 256; i++) if (csB2seen[i]) { Serial.print(' '); Serial.print(i, HEX); }
  Serial.println();
  for (uint8_t layout = 0; layout < 2; layout++) {
    for (uint8_t p = 0; p < 3; p++) {
      for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ polys[p]) : (uint8_t)(c << 1); tab[i] = c; }
      Serial.print(". layout "); Serial.print(layout); Serial.print(" poly "); Serial.println(polys[p], HEX);
      for (int init = 0; init < 256; init++) {
        if ((init & 0x0F) == 0) { Serial.print(". init "); Serial.println(init, HEX); }
        int r = csStream(tab, (uint8_t)init, layout, hold, false, hf);
        if (r < 0) { Serial.print("# ABORTED at layout "); Serial.print(layout); Serial.print(" poly "); Serial.print(polys[p], HEX); Serial.print(" init "); Serial.print(init, HEX); Serial.print("  t="); Serial.print(millis() / 1000); Serial.println(" s"); return; }
        if (r == 1) {
          hits++;
          Serial.print("HIT layout "); Serial.print(layout); Serial.print(" poly "); Serial.print(polys[p], HEX);
          Serial.print(" init "); Serial.print(init, HEX); Serial.print("  -> "); printFrame("", hf);
          if (hits >= 40) { Serial.println("# too many hits, stopping"); return; }
          if (csStream(nullptr, 0, 0, 1500, true, hf) < 0) { Serial.println("# aborted"); return; }
        }
      }
    }
  }
  Serial.print("# crcscan done, hits="); Serial.println(hits);
}

// ---------------------------------------------------------------- narrowed checksum rerun
// cs2 LAYOUT POLYHEX [HOLD_MS] [FROM] [TO] : like crcscan for one layout/poly,
// but prints EVERY change in the status frames (all 8 bytes of 0x6B, bytes 2-7
// of 0x17B) tagged with the start value being sent. Any key aborts.
void cmdCs2(uint8_t layout, uint8_t poly, uint32_t hold, int from, int to) {
  static uint8_t tab[256];
  for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1); tab[i] = c; }
  uint8_t l6[8], l17[8]; bool h6 = false, h17 = false; CANFD_message_t m;
  uint8_t cb = layout == 0 ? 1 : 6, kb = layout == 0 ? 0 : 7;
  Serial.print("# cs2 layout "); Serial.print(layout); Serial.print(" poly "); Serial.print(poly, HEX);
  Serial.print(" init "); Serial.print(from, HEX); Serial.print("-"); Serial.println(to, HEX);
  for (int init = from; init <= to; init++) {
    if ((init & 0x0F) == 0) { Serial.print(". init "); Serial.println(init, HEX); }
    uint32_t t0 = millis(), tNext = 0;
    while (millis() - t0 < hold) {
      if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.print("# aborted at init "); Serial.println(init, HEX); return; }
      if (millis() >= tNext) {
        uint8_t d[8] = {0};
        d[cb] = csCtr; csCtr = (csCtr + 1) % 15;
        uint8_t c = (uint8_t)init; for (uint8_t i = 0; i < 8; i++) if (i != kb) c = tab[c ^ d[i]]; d[kb] = c;
        sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
      }
      while (fd.read(m)) {
        if (m.id == 0x6B) {
          if (!h6 || memcmp(m.buf, l6, 8) != 0) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  6B="); printHex(m.buf, 8); Serial.println(); memcpy(l6, m.buf, 8); h6 = true; }
        } else if (m.id == 0x17B) {
          if (!h17 || memcmp(m.buf + 2, l17 + 2, 6) != 0) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  17B="); printHex(m.buf, 8); Serial.println(); memcpy(l17, m.buf, 8); h17 = true; }
        } else if (m.id != 0x6D) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  NEW "); printFrame("", m); }
      }
    }
  }
  Serial.println("# cs2 done");
}

// cs3 LAYOUT POLYHEX HOLD_MS B0..B7 : cs2 with a non-zero data template (counter nibble and CRC byte are overwritten).
void cmdCs3(uint8_t layout, uint8_t poly, uint32_t hold, const uint8_t *tpl) {
  static uint8_t tab[256];
  for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1); tab[i] = c; }
  uint8_t l6[8], l17[8]; bool h6 = false, h17 = false; CANFD_message_t m;
  uint8_t cb = layout == 0 ? 1 : 6, kb = layout == 0 ? 0 : 7;
  Serial.print("# cs3 data "); printHex(tpl, 8); Serial.print(" layout "); Serial.print(layout); Serial.print(" poly "); Serial.print(poly, HEX);
  Serial.println();
  for (int init = 0; init <= 255; init++) {
    if ((init & 0x0F) == 0) { Serial.print(". init "); Serial.println(init, HEX); }
    uint32_t t0 = millis(), tNext = 0;
    while (millis() - t0 < hold) {
      if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.print("# aborted at init "); Serial.println(init, HEX); return; }
      if (millis() >= tNext) {
        uint8_t d[8]; memcpy(d, tpl, 8);
        d[cb] = (uint8_t)((tpl[cb] & 0xF0) | csCtr); csCtr = (csCtr + 1) % 15;
        uint8_t c = (uint8_t)init; for (uint8_t i = 0; i < 8; i++) if (i != kb) c = tab[c ^ d[i]]; d[kb] = c;
        sendRaw(0x6D, false, d, 8); tNext = millis() + 10;
      }
      while (fd.read(m)) {
        if (m.id == 0x6B) {
          if (!h6 || memcmp(m.buf, l6, 8) != 0) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  6B="); printHex(m.buf, 8); Serial.println(); memcpy(l6, m.buf, 8); h6 = true; }
        } else if (m.id == 0x17B) {
          if (!h17 || memcmp(m.buf + 2, l17 + 2, 6) != 0) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  17B="); printHex(m.buf, 8); Serial.println(); memcpy(l17, m.buf, 8); h17 = true; }
        } else if (m.id != 0x6D) { Serial.print("init "); Serial.print(init, HEX); Serial.print("  NEW "); printFrame("", m); }
      }
    }
  }
  Serial.println("# cs3 done");
}

// ---------------------------------------------------------------- valid 0x6D command (found Dec 7)
// Byte 7 = CRC-8 (poly 1D, start 05) over bytes 0-6; byte 6 low nibble = counter 0-14.
// Templates below are 7 bytes: data bytes 0-5, then byte 6 (only its high nibble is used).
uint8_t gTab[256]; bool gTabOk = false;
uint8_t gPeakSpd, gPeakB5, gMinV, gMaxV, gL6[8], gL17[8]; bool gH6, gH17;

void goSend(const uint8_t *tpl) {
  if (!gTabOk) { for (int i = 0; i < 256; i++) { uint8_t c = i; for (uint8_t k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x1D) : (uint8_t)(c << 1); gTab[i] = c; } gTabOk = true; }
  uint8_t d[8]; memcpy(d, tpl, 6);
  d[6] = (uint8_t)((tpl[6] & 0xF0) | csCtr); csCtr = (csCtr + 1) % 15;
  uint8_t c = 0x05; for (uint8_t i = 0; i < 7; i++) c = gTab[c ^ d[i]]; d[7] = c;
  sendRaw(0x6D, false, d, 8);
}

void goLine(uint32_t t) {
  Serial.print("t="); Serial.print(t); Serial.print(" 6B="); if (gH6) printHex(gL6, 8); else Serial.print("--");
  if (gH17) { Serial.print("  st="); Serial.print(gL17[2], HEX); Serial.print(" V="); Serial.print(gL17[3] * 0.25f, 2); Serial.print(" 17B4-7="); printHex(gL17 + 4, 4); }
  Serial.println();
}

void goReset() { gPeakSpd = 0; gPeakB5 = 0; gMinV = 255; gMaxV = 0; gH6 = false; gH17 = false; }

// Records a received status frame; returns true if it differs from the last one.
bool goTrack(const CANFD_message_t &m) {
  bool ch = false;
  if (m.id == 0x6B) { ch = !gH6 || memcmp(m.buf, gL6, 8) != 0; memcpy(gL6, m.buf, 8); gH6 = true; if (m.buf[3] > gPeakSpd) gPeakSpd = m.buf[3]; if (m.buf[5] > gPeakB5) gPeakB5 = m.buf[5]; }
  else if (m.id == 0x17B) { ch = !gH17 || memcmp(m.buf + 2, gL17 + 2, 6) != 0; memcpy(gL17, m.buf, 8); gH17 = true; if (m.buf[3] < gMinV) gMinV = m.buf[3]; if (m.buf[3] > gMaxV) gMaxV = m.buf[3]; }
  return ch;
}

// Streams tpl for ms; tpl == nullptr just listens. Returns false if a key was pressed.
// verbose: prints a status line when the status changes, at most one per gapMs.
bool goRun(const uint8_t *tpl, uint32_t ms, bool verbose, uint32_t tOff, uint32_t gapMs) {
  uint32_t t0 = millis(), tNext = 0, tPrint = 0; CANFD_message_t m; bool dirty = false;
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); return false; }
    if (tpl && millis() >= tNext) { goSend(tpl); tNext = millis() + 10; }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (verbose && dirty && millis() - tPrint >= gapMs) { goLine(tOff + millis() - t0); tPrint = millis(); dirty = false; }
  }
  if (verbose && dirty) goLine(tOff + ms);
  return true;
}

void goSummary(const char *label) {
  Serial.print("== "); Serial.print(label); Serial.print("  peakSpd="); Serial.print(gPeakSpd, HEX); Serial.print(" ("); Serial.print(gPeakSpd); Serial.print(")  peakB5="); Serial.print(gPeakB5, HEX);
  Serial.print("  Vmin="); if (gMinV == 255) Serial.print("--"); else Serial.print(gMinV * 0.25f, 2);
  Serial.print("  Vmax="); Serial.print(gMaxV * 0.25f, 2);
  Serial.print("  end6B="); printHex(gL6, 8); Serial.println();
}

// go MS B0 B1 B2 B3 B4 B5 B6 : stream one valid command for MS ms (max 60000), then listen 2.5 s. Any key stops.
void cmdGo(uint32_t ms, const uint8_t *tpl) {
  if (ms > 60000) ms = 60000;
  Serial.print("# go "); Serial.print(ms); Serial.print(" ms data "); printHex(tpl, 7); Serial.println(" (any key stops)");
  goReset();
  bool ok = goRun(tpl, ms, true, 0, ms > 2000 ? 250 : 50);
  Serial.println(ok ? "# command off, listening" : "# STOPPED by key, listening");
  goRun(nullptr, 2500, true, ms, 100);
  goSummary("go");
}

// knock MS    : pattern 11 in every byte spins the unit; zero one byte at a time to see which ones it needs.
// solo MS VV  : only one byte set to VV, the rest zero.
void cmdKnock(uint32_t ms, bool solo, uint8_t val) {
  if (ms > 500) ms = 500;
  for (int v = solo ? 0 : -1; v < 7; v++) {
    uint8_t t[7];
    for (int i = 0; i < 7; i++) t[i] = solo ? 0 : (i == 6 ? 0x10 : 0x11);
    if (v >= 0) t[v] = solo ? (v == 6 ? (uint8_t)(val & 0xF0) : val) : 0;
    goReset();
    bool ok = goRun(t, ms, false, 0, 50);
    if (ok) ok = goRun(nullptr, 2500, false, ms, 50);
    for (int k = 0; k < 10 && ok && gL6[3] != 0; k++) ok = goRun(nullptr, 500, false, 0, 50);
    char lab[40]; snprintf(lab, sizeof(lab), "%02X %02X %02X %02X %02X %02X %02X", t[0], t[1], t[2], t[3], t[4], t[5], t[6]);
    goSummary(lab);
    if (!ok) { Serial.println("# STOPPED by key"); return; }
  }
  Serial.println(solo ? "# solo done" : "# knock done");
}

// live B0..B6 : stream a valid command until stopped (auto-stops after 5 minutes).
// While running, type "N VV" to set byte N (0-6) to hex VV. Anything else stops it.
void cmdLive(uint8_t *t) {
  Serial.print("# live data "); printHex(t, 7); Serial.println("  ('N VV' sets a byte, anything else stops)");
  goReset();
  uint32_t t0 = millis(), tNext = 0, tPrint = 0; CANFD_message_t m; bool dirty = false, run = true; String line;
  while (run && millis() - t0 < 300000UL) {
    if (millis() >= tNext) { goSend(t); tNext = millis() + 10; }
    while (fd.read(m)) if (goTrack(m)) dirty = true;
    if (dirty && millis() - tPrint >= 250) { goLine(millis() - t0); tPrint = millis(); dirty = false; }
    while (run && Serial.available()) {
      char ch = Serial.read();
      if (ch == '\r') continue;
      if (ch != '\n') { line += ch; continue; }
      line.trim(); int sp = line.indexOf(' ');
      int n = (sp == 1 && line[0] >= '0' && line[0] <= '6') ? line[0] - '0' : -1;
      if (n < 0) { run = false; break; }
      t[n] = (uint8_t)strtoul(line.substring(sp + 1).c_str(), nullptr, 16);
      Serial.print("# set b"); Serial.print(n); Serial.print(" -> data "); printHex(t, 7); Serial.println();
      line = "";
    }
  }
  Serial.println(run ? "# live timeout, command off" : "# live STOPPED, command off");
  goRun(nullptr, 2500, true, millis() - t0, 100);
  goSummary("live");
}
