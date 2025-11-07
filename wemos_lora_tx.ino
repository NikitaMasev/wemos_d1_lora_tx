// ---------- TX: E32-433T30D-V8 + Wemos D1 mini ----------
#include <Arduino.h>
#include "LoRa_E32.h"
#include <Wire.h>
#include <Adafruit_SHT4x.h>
#include <OneWire.h>

#define SEND_INTERVAL_MS 2000
#define DS18b20_CALIBRATE 0.7f
#define SHT40_H_CALIBRATE 0.75f
#define PIN_DS D4

OneWire ds(PIN_DS);
unsigned long dsConvStartMs = 0;
const unsigned long DS_CONV_MS = 750;
float dsLastTempC = NAN;

//RX, TX, AUX, M0, M1
LoRa_E32 e32(D7, D5, D6);

Adafruit_SHT4x sht40 = Adafruit_SHT4x();

unsigned long lastSendMs = 0;

#pragma pack(push, 1)
struct Payload {
  float temperature;
  float humidity;
  float bottomTemp;
  bool sht_ok;
};
#pragma pack(pop)
static_assert(sizeof(Payload) == 13, "Payload must be 13 bytes");

void setup() {
  Serial.begin(115200);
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

  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;

    float t = 0.0f, h = 0.0f;
    bool ok = readSHT40(t, h);

    Payload p;
    p.temperature = ok ? t : 0.0f;
    p.humidity = ok ? (h * SHT40_H_CALIBRATE) : 0.0f;
    p.bottomTemp = isnan(dsLastTempC) ? 0.0f : (dsLastTempC + DS18b20_CALIBRATE);
    p.sht_ok = ok;

    sendPayload(p);
  }

  yield();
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

void sendPayload(const Payload &p) {
  ResponseStatus rs = e32.sendMessage((void *)&p, sizeof(p));
  Serial.print(F("TX -> "));
  Serial.print(p.temperature, 2);
  Serial.print(F(" *C, "));
  Serial.print(p.humidity, 1);
  Serial.print(F(" %, ok="));
  Serial.print(p.sht_ok ? "1" : "0");
  Serial.print(F(" | "));
  Serial.print(p.bottomTemp, 2);
  Serial.print(F(" *C, "));
  Serial.print(F(" | "));
  Serial.println(rs.getResponseDescription());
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
