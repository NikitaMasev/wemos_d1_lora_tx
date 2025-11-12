#pragma once
#include <Arduino.h>

// HEADER V1 (11B, AAD):
// MAGIC(2)=B1 E3 | VER(1)=0x02 | SRC_ID(1) | DST_ID(1) | TYPE(1) | CNT32(4,BE) | PL_LEN(1)
static const uint8_t MAGIC0 = 0xB1;
static const uint8_t MAGIC1 = 0xE3;
static const uint8_t VER = 0x01;

static const uint8_t HEADER_LEN = 11;
static const uint8_t NONCE_LEN = 12;  // NONCE = SRC_ID(1) | CNT32(4,BE) | BOOT_SALT(7)
static const uint8_t TAG_LEN = 16;    // ChaCha20-Poly1305 tag

enum TypeDevice : uint8_t {
  SENSOR_SPIDER = 0x30,
};

#pragma pack(push, 1)
struct SpiderPayload {
  float temperature;
  float humidity;
  float temperatureExt;
};
#pragma pack(pop)
static_assert(sizeof(SpiderPayload) == 12, "SpiderPayload must be 12 bytes");

inline void write_be32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}

inline void buildHeaderV1(uint8_t* hdr,
                          uint8_t srcId, uint8_t dstId,
                          uint8_t type, uint32_t cnt32, uint8_t pl_len) {
  hdr[0] = MAGIC0;
  hdr[1] = MAGIC1;
  hdr[2] = VER;
  hdr[3] = srcId;
  hdr[4] = dstId;
  hdr[5] = type;
  write_be32(&hdr[6], cnt32);
  hdr[10] = pl_len;
}

// NONCE = SRC_ID | CNT32 | SALT7
inline void buildNonce12(uint8_t* n12, uint8_t srcId, uint32_t cnt32, const uint8_t salt7[7]) {
  n12[0] = srcId;
  write_be32(&n12[1], cnt32);
  memcpy(&n12[5], salt7, 7);
}
