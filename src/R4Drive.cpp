// R4 commissioning target. No Mega peripherals or flywheel pins are initialized.
#include <BB8Bno086.h>
#include "BalanceGate.h"

namespace {
BB8Bno086 imu;
BalanceGate gate;
bool requested = false;
uint32_t lastTick, lastPrint, lastReset;
}

void setup() {
  Serial.begin(115200);
  imu.begin();
}

void loop() {
  // Check age before servicing I2C so a late report cannot hide a gap.
  if (!imu.fresh() || millis() - lastTick >= 50) requested = false;
  imu.task();
  const uint32_t now = millis();
  lastTick = now;
  if (!imu.fresh() || lastReset != imu.resets) requested = false;
  lastReset = imu.resets;

  // USB commands exercise the interlock only. They never energize motors.
  if (Serial.available()) {
    const int c = Serial.read();
    if (c == '0') requested = false;
    if (c == '1' && imu.fresh()) requested = true;
  }
  const bool ready = gate.poll(now, imu.fresh(), requested);
  if (now - lastPrint < 100 || !Serial) return;
  lastPrint = now;
  Serial.print("BENCH outputs=OFF samples="); Serial.print(imu.samples);
  Serial.print(" resets="); Serial.print(imu.resets);
  if (!imu.fresh()) {
    Serial.println(" STALE");
    return;
  }
  Serial.print(ready ? " READY" : " DISARMED");
  Serial.print(" pitch="); Serial.print(imu.data.pitch);
  Serial.print(" roll="); Serial.println(imu.data.roll);
}
