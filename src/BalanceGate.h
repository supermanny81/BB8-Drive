#pragma once
#include <stdint.h>

// Never resume an interrupted run just because data starts arriving again.
struct BalanceGate {
  bool armed = false;
  bool previousRequest = false;
  uint32_t last = 0;

  bool poll(uint32_t now, bool fresh, bool request) {
    const bool rising = request && !previousRequest;
    previousRequest = request;
    const bool paused = uint32_t(now - last) >= 50;
    last = now;
    if (!fresh || !request || paused) armed = false;
    else if (rising) armed = true;
    return armed;
  }
};
