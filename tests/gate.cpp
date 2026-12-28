#include "BalanceGate.h"
#include <cassert>

int main() {
  BalanceGate gate;
  assert(!gate.poll(0, false, false));
  assert(!gate.poll(1, false, true));
  assert(!gate.poll(2, true, true));
  assert(!gate.poll(3, true, false));
  assert(gate.poll(4, true, true));
  assert(!gate.poll(54, true, true));
  assert(!gate.poll(55, true, true));
  assert(!gate.poll(56, true, false));
  assert(gate.poll(57, true, true));
  assert(!gate.poll(58, false, true));
  assert(!gate.poll(59, true, true));
  assert(!gate.poll(UINT32_MAX - 1, true, false));
  assert(gate.poll(2, true, true));
}
