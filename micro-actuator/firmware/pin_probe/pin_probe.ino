#include <Arduino.h>
#include <SPI.h>

// Safe read-only hardware probe for ESP32 FOC board 5437314A_P888_260708.
// Keeps gate-driver enable (GPIO 4) LOW so motor phases remain disabled.

static const int CANDIDATE_CS[] = {13, 15, 21, 22, 2, 5, 14, 27, 26, 25, 32, 33};
static const int ADC1_PINS[] = {32, 33, 34, 35, 36, 39};

struct SpiBusCand {
  const char *name;
  int sck;
  int miso;
  int mosi;
};

static const SpiBusCand SPI_BUSES[] = {
  {"VSPI(18,19,23)", 18, 19, 23},
  {"HSPI(14,12,13)", 14, 12, 13},
  {"ALT1(18,21,23)", 18, 21, 23},
  {"ALT2(18,19,21)", 18, 19, 21},
  {"ALT3(22,19,23)", 22, 19, 23},
};

uint16_t readAS5047(SPIClass &spi, int cs, uint16_t reg) {
  uint16_t cmd = 0x4000 | (reg & 0x3FFF);
  uint16_t p = cmd;
  p ^= p >> 8; p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
  if (p & 1) cmd |= 0x8000;

  spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(cs, LOW);
  delayMicroseconds(2);
  spi.transfer16(cmd);
  digitalWrite(cs, HIGH);
  delayMicroseconds(2);
  digitalWrite(cs, LOW);
  delayMicroseconds(2);
  uint16_t resp = spi.transfer16(0xC000);
  digitalWrite(cs, HIGH);
  spi.endTransaction();
  return resp;
}

bool validParity(uint16_t v) {
  uint16_t p = v;
  p ^= p >> 8; p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
  return (p & 1) == 0;
}

void runProbe() {
  Serial.println("=== ESP32 FOC PIN PROBE ===");
  Serial.printf("Chip: %s rev %d, CPU %d MHz\n", ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz());

  Serial.print("ADC1 mV: ");
  for (int i = 0; i < 6; i++) {
    int pin = ADC1_PINS[i];
    Serial.printf("GPIO%d=%d ", pin, analogReadMilliVolts(pin));
  }
  Serial.println();

  for (int b = 0; b < (int)(sizeof(SPI_BUSES) / sizeof(SPI_BUSES[0])); b++) {
    const SpiBusCand &bus = SPI_BUSES[b];
    SPI.begin(bus.sck, bus.miso, bus.mosi, -1);
    for (int i = 0; i < (int)(sizeof(CANDIDATE_CS) / sizeof(int)); i++) {
      int cs = CANDIDATE_CS[i];
      if (cs == bus.sck || cs == bus.miso || cs == bus.mosi) continue;
      pinMode(cs, OUTPUT);
      digitalWrite(cs, HIGH);
    }
    for (int i = 0; i < (int)(sizeof(CANDIDATE_CS) / sizeof(int)); i++) {
      int cs = CANDIDATE_CS[i];
      if (cs == bus.sck || cs == bus.miso || cs == bus.mosi) continue;
      uint16_t r = readAS5047(SPI, cs, 0x3FFF);
      uint16_t raw = r & 0x3FFF;
      if (r != 0x0000 && r != 0xFFFF) {
        Serial.printf("FOUND %s CS=GPIO%d -> 0x%04X (raw=%u, deg=%.2f, parity=%s, ef=%d)\n",
                      bus.name, cs, r, raw, raw * 360.0f / 16384.0f, validParity(r) ? "OK" : "BAD", (r >> 14) & 1);
      }
    }
    SPI.end();
  }
  Serial.println("Probe cycle done.");
}

void setup() {
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);
  Serial.begin(115200);
  delay(400);
  runProbe();
}

void loop() {
  delay(2000);
  runProbe();
}
