// ---------- TX: E32-433T30D-V8 + Wemos D1 mini ----------
#include <Arduino.h>
#include "LoRa_E32.h"
#include <Wire.h>
#include <Adafruit_SHT4x.h>
#include <OneWire.h>
#include <EEPROM.h>

#include "config.h"
#include "protocol_v1.h"
#include "aead.h"

#define DS18b20_CALIBRATE 0.7f
#define SHT40_H_CALIBRATE 0.75f
#define PIN_DS D4

// EEPROM layout
#define EE_SIZE 64
#define EE_MAGIC_ADDR 0
#define EE_SALT_ADDR 1  // 7 байт
#define EE_CNT_ADDR 8   // 4 байта BE
#define EE_MAGIC_VAL 0x42

// Узловые параметры
static uint8_t SELF_ID = SELF_ID_DEFAULT;  // пример: 0x03
static uint8_t DST_ID = DST_ID_DEFAULT;    // ID шлюза

uint8_t g_salt7[7];
uint32_t g_cnt32 = 1;

OneWire ds(PIN_DS);
unsigned long dsConvStartMs = 0;
const unsigned long DS_CONV_MS = 750;
float dsLastTempC = NAN;

//RX, TX, AUX
LoRa_E32 e32(D7, D5, D6);

Adafruit_SHT4x sht40 = Adafruit_SHT4x();

unsigned long lastSendMs = 0;

static uint8_t randByteFromNoise() {
  // Простой источник энтропии: несколько чтений аналогового входа на «воздухе»
  uint8_t r = 0;
  for (uint8_t i = 0; i < 8; i++) {
    r ^= (uint8_t)(analogRead(A0) & 0xFF);
    delay(1);
  }
  r ^= (uint8_t)micros();
  return r;
}

void eepromInitOrLoad() {
  EEPROM.begin(EE_SIZE);
  uint8_t magic = EEPROM.read(EE_MAGIC_ADDR);
  if (magic != EE_MAGIC_VAL) {
    // Инициализируем SALT и CNT32
    for (uint8_t i = 0; i < 7; i++) {
      uint8_t rb = randByteFromNoise();
      g_salt7[i] = rb ? rb : (i + 1);  // не оставлять нули
      EEPROM.write(EE_SALT_ADDR + i, g_salt7[i]);
    }
    g_cnt32 = 1;  // старт с 1
    // пишем CNT32 big-endian
    EEPROM.write(EE_CNT_ADDR + 0, (uint8_t)(g_cnt32 >> 24));
    EEPROM.write(EE_CNT_ADDR + 1, (uint8_t)(g_cnt32 >> 16));
    EEPROM.write(EE_CNT_ADDR + 2, (uint8_t)(g_cnt32 >> 8));
    EEPROM.write(EE_CNT_ADDR + 3, (uint8_t)(g_cnt32));
    EEPROM.write(EE_MAGIC_ADDR, EE_MAGIC_VAL);
    EEPROM.commit();  // на AVR не обязателен, но не мешает
  } else {
    // Читаем SALT и CNT32
    for (uint8_t i = 0; i < 7; i++) {
      g_salt7[i] = EEPROM.read(EE_SALT_ADDR + i);
    }

    uint8_t b0 = EEPROM.read(EE_CNT_ADDR + 0);
    uint8_t b1 = EEPROM.read(EE_CNT_ADDR + 1);
    uint8_t b2 = EEPROM.read(EE_CNT_ADDR + 2);
    uint8_t b3 = EEPROM.read(EE_CNT_ADDR + 3);

    g_cnt32 = ((uint32_t)b0 << 24) | ((uint32_t)b1 << 16) | ((uint32_t)b2 << 8) | b3;

    if (g_cnt32 == 0) {
      g_cnt32 = 1;
    }
  }
}

void eepromStoreCnt(uint32_t v) {
  EEPROM.write(EE_CNT_ADDR + 0, (uint8_t)(v >> 24));
  EEPROM.write(EE_CNT_ADDR + 1, (uint8_t)(v >> 16));
  EEPROM.write(EE_CNT_ADDR + 2, (uint8_t)(v >> 8));
  EEPROM.write(EE_CNT_ADDR + 3, (uint8_t)(v));
  EEPROM.commit();
}

void setup() {
  Serial.begin(115200);
  pinMode(A0, INPUT);
  eepromInitOrLoad();
  delay(200);

  //SHT40
  Wire.begin(D2, D1);

  if (!sht40.begin()) {
    Serial.println("Couldn't find SHT40");
    while (1) delay(10);
  } else {
    sht40.setPrecision(SHT4X_HIGH_PRECISION);
    sht40.setHeater(SHT4X_NO_HEATER);
    Serial.println(F("SHT4x ready"));
  }

  dsStartConversion();
  e32.begin();
}

void loop() {
  dsReadIfReady();

  unsigned long now = millis();

  if (now - lastSendMs >= REPORT_INTERVAL_MS) {
    lastSendMs = now;

    SpiderPayload spData;
    fillSpiderPayload(spData);

    uint8_t spDataLength = sizeof(spData);

    uint8_t header[HEADER_LEN];
    buildHeaderV1(header, SELF_ID, DST_ID, SENSOR_SPIDER, g_cnt32, spDataLength);

    uint8_t nonce[NONCE_LEN];
    buildNonce12(nonce, SELF_ID, g_cnt32, g_salt7);

    uint8_t ct[spDataLength];  //cipher text
    memcpy(ct, &spData, spDataLength);
    uint8_t tag[TAG_LEN];
    aead_encrypt(AEAD_KEY, nonce, header, sizeof(header), ct, sizeof(ct), tag);

    uint8_t frame[HEADER_LEN + NONCE_LEN + spDataLength + TAG_LEN];

    size_t offset = 0;
    memcpy(frame + offset, header, HEADER_LEN);
    offset += HEADER_LEN;
    memcpy(frame + offset, nonce, NONCE_LEN);
    offset += NONCE_LEN;
    memcpy(frame + offset, ct, spDataLength);
    offset += spDataLength;
    memcpy(frame + offset, tag, TAG_LEN);
    offset += TAG_LEN;

    printSensorData(spData);
    ResponseStatus rs = e32.sendMessage(frame, offset);

    Serial.print(F("RESPONSE STATUS: "));
    Serial.println(rs.getResponseDescription());

    g_cnt32++;

    if (!g_cnt32) {
      g_cnt32 = 1;
    }

    eepromStoreCnt(g_cnt32);
  } else {
    yield();
  }
}

void fillSpiderPayload(SpiderPayload &spData) {
  float t = 0.0f;
  float h = 0.0f;
  bool ok = readSHT40(t, h);

  spData.temperature = ok ? t : 0.0f;
  spData.humidity = ok ? (h * SHT40_H_CALIBRATE) : 0.0f;
  spData.temperatureExt = isnan(dsLastTempC) ? 0.0f : (dsLastTempC + DS18b20_CALIBRATE);
}

void dsStartConversion() {
  ds.reset();
  ds.skip();
  ds.write(0x44, 1);
  dsConvStartMs = millis();
}

bool dsReadIfReady() {
  if (millis() - dsConvStartMs < DS_CONV_MS) return false;

  ds.reset();
  ds.skip();
  ds.write(0xBE);
  byte l = ds.read();
  byte h = ds.read();
  int16_t raw = (h << 8) | l;
  dsLastTempC = raw / 16.0f;

  dsStartConversion();  // запускаем следующую
  return true;
}

void printSensorData(const SpiderPayload &p) {
  Serial.print(F("TX -> "));
  Serial.print(p.temperature, 2);
  Serial.print(F(" *C, "));
  Serial.print(p.humidity, 1);
  Serial.print(F(" | "));
  Serial.print(p.temperatureExt, 2);
  Serial.print(F(" *C, "));
  Serial.println();
}

bool readSHT40(float &t, float &h) {
  sensors_event_t hum, temp;
  if (!sht40.getEvent(&hum, &temp)) {
    return false;
  }
  t = temp.temperature;
  h = hum.relative_humidity;
  return true;
}
