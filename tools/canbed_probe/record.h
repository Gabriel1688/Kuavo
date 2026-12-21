// Probe record layout shared by the CANBed firmware and the host logger
// (tools/can_analysis/can_mcap/canbed_record.py decodes exactly this).
//
// One record per received CAN frame, or one status record per second.
// 24 bytes, little-endian, fixed size so the host can resynchronise on
// the sync byte and CRC after a dropped USB packet.
//
//   off  size  field
//   0    1     sync       always 0xAA
//   1    1     type       1 = CAN frame, 2 = status
//   2    1     flags      bit7 extended id, bit6 remote frame, bits0-3 DLC
//   3    1     crc8       CRC-8 (poly 0x07, init 0x00) over bytes 0-2 and 4-23
//   4    4     counter    frames: running count of received frames (wraps at 2^32)
//                         status: running count of status records
//   8    4     micros     RP2040 microsecond clock at reception (wraps at 2^32,
//                         the host unwraps)
//   12   4     id         frames: CAN identifier (11 or 29 bit)
//                         status: 0
//   16   8     data       frames: payload, zero padded to 8 bytes
//                         status: see ProbeStatus below
//
// Status payload (type 2), little-endian:
//   off  size  field
//   16   2     rx_overflow   controller RX0OVR/RX1OVR events since boot
//   18   2     host_drop     frames dropped because the USB queue was full
//   20   1     eflg          last EFLG register value
//   21   1     rx_err_count  controller receive error counter (REC)
//   22   1     tx_err_count  controller transmit error counter (TEC)
//   23   1     mode          0 idle, 1 streaming
//
// Text protocol before streaming (newline terminated, ASCII):
//   host -> probe  "?"   probe answers one line:
//                        "CANBED-PROBE 1 bus=<label> bitrate=<bps> crystal=<hz>"
//   host -> probe  "S"   start streaming binary records
//   host -> probe  "X"   stop streaming (the probe keeps listening on the bus)

#pragma once
#include <stdint.h>

#define PROBE_SYNC 0xAA
#define PROBE_TYPE_FRAME 1
#define PROBE_TYPE_STATUS 2
#define PROBE_FLAG_EXT 0x80
#define PROBE_FLAG_RTR 0x40
#define PROBE_FLAG_DLC_MASK 0x0F
#define PROBE_RECORD_SIZE 24
#define PROBE_PROTOCOL_VERSION 1

struct __attribute__((packed)) ProbeRecord {
  uint8_t sync;
  uint8_t type;
  uint8_t flags;
  uint8_t crc8;
  uint32_t counter;
  uint32_t micros;
  uint32_t id;
  uint8_t data[8];
};

struct __attribute__((packed)) ProbeStatus {
  uint16_t rx_overflow;
  uint16_t host_drop;
  uint8_t eflg;
  uint8_t rx_err_count;
  uint8_t tx_err_count;
  uint8_t mode;
};

static inline uint8_t probe_crc8(const uint8_t *p, int n, uint8_t crc) {
  for (int i = 0; i < n; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

// CRC over the record with the crc8 byte itself excluded.
static inline uint8_t probe_record_crc(const ProbeRecord *r) {
  const uint8_t *p = (const uint8_t *)r;
  uint8_t crc = probe_crc8(p, 3, 0x00);
  return probe_crc8(p + 4, PROBE_RECORD_SIZE - 4, crc);
}
