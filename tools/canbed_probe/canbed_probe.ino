// CANBed RP2040 passive CAN probe.
//
// Listens on one classic CAN bus (listen-only, never acknowledges or
// transmits), stamps every received frame with the RP2040 microsecond clock
// and a running counter, and streams fixed-size binary records over USB CDC
// to the host logger (tools/can_analysis/can_mcap/canbed_log.py). Record
// layout: record.h.
//
// Core 1 drains the MCP2515 (poll CANINTF over SPI, or wait on the interrupt
// pin when PROBE_INT_PIN is set) into a lock-free queue. Core 0 writes the
// queue to USB and answers the text commands ("?" handshake, "S" start,
// "X" stop). Build with PROBE_BUS set to motor or imu (bare token, no quotes):
//
//   arduino-cli compile --fqbn longan-rp2040:longan-rp2040:canbed2040 \
//     --build-property compiler.cpp.extra_flags=-DPROBE_BUS=imu tools/canbed_probe
//
// Library: mcp_can by coryjfowler (Library Manager name "mcp_can"), chosen
// over Longan's own because it exposes listen-only mode and the crystal
// setting.

#include <SPI.h>
#include <mcp_can.h>
#include "record.h"

#ifndef PROBE_BUS
#define PROBE_BUS imu
#endif
#define PROBE_STR_(x) #x
#define PROBE_STR(x) PROBE_STR_(x)
#define PROBE_BUS_LABEL PROBE_STR(PROBE_BUS)
#ifndef PROBE_CS_PIN
#define PROBE_CS_PIN 9          // CANBed 2040: MCP2515 chip select on GP9 (Pico variant, pin N = GPn)
#endif
#ifndef PROBE_INT_PIN
#define PROBE_INT_PIN -1        // MCP2515 INT; not documented for this board, -1 = poll CANINTF
#endif
#ifndef PROBE_CRYSTAL_HZ
#define PROBE_CRYSTAL_HZ 16000000  // the library's bit timing tables assume 16 MHz; set 8000000 if frames do not arrive
#endif
#define PROBE_BITRATE 1000000
#define PROBE_FW_VERSION "0.1.0"
#define QUEUE_LEN 256           // records; ~90 ms of the motor bus

#if PROBE_CRYSTAL_HZ == 16000000
#define PROBE_MCP_CLOCK MCP_16MHZ
#elif PROBE_CRYSTAL_HZ == 8000000
#define PROBE_MCP_CLOCK MCP_8MHZ
#else
#error "PROBE_CRYSTAL_HZ must be 16000000 or 8000000"
#endif

MCP_CAN CAN(PROBE_CS_PIN);

// --- single-producer single-consumer queue, core 1 -> core 0 ---------------
static ProbeRecord queueBuf[QUEUE_LEN];
static volatile uint32_t qHead = 0;   // written by core 1
static volatile uint32_t qTail = 0;   // written by core 0

static volatile bool streaming = false;
static volatile uint32_t frameCounter = 0;
static volatile uint32_t statusCounter = 0;
static volatile uint16_t rxOverflow = 0;
static volatile uint16_t hostDrop = 0;
static volatile uint8_t lastEflg = 0;
static volatile uint8_t lastRec = 0, lastTec = 0;
static volatile bool canReady = false;

static inline bool queuePush(const ProbeRecord &r) {
  uint32_t h = qHead, n = (h + 1) % QUEUE_LEN;
  if (n == qTail) return false;
  queueBuf[h] = r;
  __sync_synchronize();
  qHead = n;
  return true;
}

static inline bool queuePop(ProbeRecord &r) {
  uint32_t t = qTail;
  if (t == qHead) return false;
  __sync_synchronize();
  r = queueBuf[t];
  qTail = (t + 1) % QUEUE_LEN;
  return true;
}

// --- MCP2515 register access the library does not expose ------------------
// Direct SPI for EFLG: READ (0x03) and BIT MODIFY (0x05). The library leaves
// CS high between calls, so a transaction here cannot interleave with one of
// its own on the same core; both run on core 1 only.
static uint8_t eflgReadAndClearOverflow() {
  SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PROBE_CS_PIN, LOW);
  SPI.transfer(0x03); SPI.transfer(MCP_EFLG);
  uint8_t eflg = SPI.transfer(0x00);
  digitalWrite(PROBE_CS_PIN, HIGH);
  if (eflg & (MCP_EFLG_RX0OVR | MCP_EFLG_RX1OVR)) {
    digitalWrite(PROBE_CS_PIN, LOW);
    SPI.transfer(0x05); SPI.transfer(MCP_EFLG);
    SPI.transfer(MCP_EFLG_RX0OVR | MCP_EFLG_RX1OVR); SPI.transfer(0x00);
    digitalWrite(PROBE_CS_PIN, HIGH);
  }
  SPI.endTransaction();
  return eflg;
}

// --- core 1: bus side -------------------------------------------------------
void setup1() {
  while (!canReady) delay(1);
}

static void drainController() {
  while (CAN.checkReceive() == CAN_MSGAVAIL) {
    ProbeRecord r;
    uint32_t id = 0; uint8_t ext = 0, len = 0;
    r.micros = micros();
    CAN.readMsgBuf((INT32U *)&id, &ext, &len, r.data);
    if (len > 8) len = 8;
    for (uint8_t i = len; i < 8; i++) r.data[i] = 0;
    r.sync = PROBE_SYNC;
    r.type = PROBE_TYPE_FRAME;
    r.flags = (len & PROBE_FLAG_DLC_MASK)
            | ((ext || (id & 0x80000000)) ? PROBE_FLAG_EXT : 0)
            | ((id & 0x40000000) ? PROBE_FLAG_RTR : 0);
    r.id = id & 0x1FFFFFFF;
    r.counter = frameCounter++;
    r.crc8 = probe_record_crc(&r);
    if (streaming && !queuePush(r)) hostDrop++;
  }
}

void loop1() {
#if PROBE_INT_PIN >= 0
  if (digitalRead(PROBE_INT_PIN) == HIGH) { tight_loop_contents(); return; }
#endif
  drainController();
  static uint32_t lastStatusUs = 0;
  uint32_t now = micros();
  if (now - lastStatusUs >= 1000000) {
    lastStatusUs = now;
    uint8_t eflg = eflgReadAndClearOverflow();
    if (eflg & MCP_EFLG_RX0OVR) rxOverflow++;
    if (eflg & MCP_EFLG_RX1OVR) rxOverflow++;
    lastEflg = eflg;
    lastRec = CAN.errorCountRX();
    lastTec = CAN.errorCountTX();
    if (streaming) {
      ProbeRecord s;
      s.sync = PROBE_SYNC; s.type = PROBE_TYPE_STATUS; s.flags = 0;
      s.counter = statusCounter++; s.micros = now; s.id = 0;
      ProbeStatus st = { rxOverflow, hostDrop, eflg, lastRec, lastTec, (uint8_t)(streaming ? 1 : 0) };
      memcpy(s.data, &st, sizeof st);
      s.crc8 = probe_record_crc(&s);
      if (!queuePush(s)) hostDrop++;
    }
  }
}

// --- core 0: USB side -------------------------------------------------------
void setup() {
  Serial.begin(115200);       // baud is ignored on USB CDC
  pinMode(PROBE_CS_PIN, OUTPUT);
  digitalWrite(PROBE_CS_PIN, HIGH);
#if PROBE_INT_PIN >= 0
  pinMode(PROBE_INT_PIN, INPUT_PULLUP);
#endif
  while (CAN.begin(MCP_ANY, CAN_1000KBPS, PROBE_MCP_CLOCK) != CAN_OK) delay(100);
  CAN.setMode(MCP_LISTENONLY);
  canReady = true;
}

static void handleCommand(char c) {
  switch (c) {
    case '?':
      Serial.print("CANBED-PROBE "); Serial.print(PROBE_PROTOCOL_VERSION);
      Serial.print(" bus=" PROBE_BUS_LABEL " bitrate="); Serial.print(PROBE_BITRATE);
      Serial.print(" crystal="); Serial.print(PROBE_CRYSTAL_HZ);
      Serial.print(" fw=" PROBE_FW_VERSION "\n");
      break;
    case 'S':
      qTail = qHead;          // discard anything queued while idle
      streaming = true;
      break;
    case 'X':
      streaming = false;
      break;
    default:
      break;                  // newlines and unknown bytes
  }
}

void loop() {
  while (Serial.available() > 0) handleCommand((char)Serial.read());
  if (streaming) {
    ProbeRecord r;
    static uint8_t out[PROBE_RECORD_SIZE * 16];
    int n = 0;
    while (n + PROBE_RECORD_SIZE <= (int)sizeof out && queuePop(r)) {
      memcpy(out + n, &r, PROBE_RECORD_SIZE);
      n += PROBE_RECORD_SIZE;
    }
    if (n) Serial.write(out, n);
  }
}
