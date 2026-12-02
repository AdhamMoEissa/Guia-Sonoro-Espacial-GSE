/*
  vl53l5cx_diag.ino — isolate why the VL53L5CX fails behind the TCA9548A.

  Board: ESP32-C6-DevKitC-1
  Prints, in order:
    1. every device that ACKs on every mux channel
    2. the raw WHO_AM_I / revision registers of the L5CX (0xF0 / 0x02 expected)
    3. the library's real error code instead of a bare [FAIL]

  Read the output like this:
    - no 0x29 on the target channel ........ electrical: power, SDA/SCL, LPn, dead part
    - 0x29 ACKs but ID != 0xF0 ............. wrong part / damaged part
    - ID ok, error = I2C_INITIALIZATION .... the zero-length ACK probe failed
    - ID ok, error = DEVICE_INITIALIZATION . firmware upload failed (try 100 kHz)
    - ID ok, error = INVALID_DEVICE ........ library ID check failed
*/

#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

// ---- configure ------------------------------------------------------------
#define I2C_SDA     23
#define I2C_SCL     22
#define TCA_ADDR    0x70
#define TARGET_CH   0        // <-- the mux channel your L5CX is physically on
#define L5CX_ADDR   0x29     // fixed; do not change
#define I2C_CLOCK   400000   // drop to 100000 to test signal integrity

// ---- helpers --------------------------------------------------------------
void tca(uint8_t ch) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1u << ch));
  if (Wire.endTransmission() != 0)
    Serial.println("  !! mux did not ACK — check VIN/GND/SDA/SCL/RST/A0-A2");
}

void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

bool ack(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

uint8_t readReg8(uint16_t reg) {
  Wire.beginTransmission(L5CX_ADDR);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) return 0xFF;   // repeated start
  if (Wire.requestFrom((uint8_t)L5CX_ADDR, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}

void selectPage(uint8_t page) {
  Wire.beginTransmission(L5CX_ADDR);
  Wire.write((uint8_t)0x7F);
  Wire.write((uint8_t)0xFF);
  Wire.write(page);
  Wire.endTransmission();
}

void onError(SF_VL53L5CX_ERROR_TYPE code, uint32_t value) {
  Serial.printf("  [lib] error code %u, value 0x%08lX\n",
                (unsigned)code, (unsigned long)value);
}

// ---- setup ----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_CLOCK);

  Serial.println("\n=== VL53L5CX diagnostic ===");
  Serial.printf("I2C %u kHz, SDA=%d SCL=%d, mux 0x%02X, target CH%u\n\n",
                (unsigned)(I2C_CLOCK / 1000), I2C_SDA, I2C_SCL,
                TCA_ADDR, TARGET_CH);

  // 1) scan every channel on the mux
  Serial.println("-- channel scan --");
  for (uint8_t ch = 0; ch < 8; ch++) {
    tca(ch);
    delay(5);
    Serial.printf("CH%u:", ch);
    bool any = false;
    for (uint8_t a = 0x08; a < 0x78; a++) {
      if (ack(a)) { Serial.printf(" 0x%02X", a); any = true; }
    }
    if (!any) Serial.print(" (empty)");
    Serial.println();
  }

  // 2) raw registers on the target channel
  Serial.printf("\n-- raw probe CH%u @0x%02X --\n", TARGET_CH, L5CX_ADDR);
  tca(TARGET_CH);
  delay(10);

  if (!ack(L5CX_ADDR)) {
    Serial.println("  no ACK at 0x29 => the bus never reaches the sensor.");
    Serial.println("  Check in this order: 3V3 at the sensor, GND, SDA/SCL");
    Serial.println("  swap, LPn tied high, 100nF present, sensor not damaged.");
    Serial.println("  A DMM should read ~3.3V on SDA and SCL at idle.");
    return;   // nothing more to learn from the library
  }

  selectPage(0);
  uint8_t id  = readReg8(0x00);
  uint8_t rev = readReg8(0x01);
  Serial.printf("  WHO_AM_I = 0x%02X (expect 0xF0)\n", id);
  Serial.printf("  revision = 0x%02X (expect 0x02)\n", rev);
  if (id != 0xF0)
    Serial.println("  !! not a VL53L5CX, or the part is damaged.");

  // 3) run the real init and print the actual error
  Serial.println("\n-- library init --");
  SparkFun_VL53L5CX sensor;
  sensor.setErrorCallback(onError);

  tca(TARGET_CH);
  bool ok = sensor.begin();
  Serial.printf("  begin() -> %s\n", ok ? "true" : "false");
  Serial.printf("  lastErrorCode = %u, lastErrorValue = 0x%08lX\n",
                (unsigned)sensor.lastError.lastErrorCode,
                (unsigned long)sensor.lastError.lastErrorValue);

  if (!ok) {
    Serial.println("\n  Retrying once at 100 kHz in 2 s...");
    delay(2000);
    Wire.setClock(100000);
    tca(TARGET_CH);
    ok = sensor.begin();
    Serial.printf("  begin() @100kHz -> %s\n", ok ? "true" : "false");
    Serial.printf("  lastErrorCode = %u, lastErrorValue = 0x%08lX\n",
                  (unsigned)sensor.lastError.lastErrorCode,
                  (unsigned long)sensor.lastError.lastErrorValue);
    if (ok)
      Serial.println("  => init works at 100 kHz: signal integrity / lead length.");
  }

  tcaOff();
  Serial.println("\nDone. Power-cycle the sensor between experiments.");
}

void loop() {
  delay(1000);
}
