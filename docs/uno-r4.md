# UNO R4 WiFi commissioning

Build with `pio run -e uno_r4_wifi`. This is a sensor and interlock check for
the no-flywheel drive. It never initializes actuator pins. Keep motor power
disconnected. The legacy Mega build remains separate and is not a fallback
pin mapping for the R4.

Connect the SparkFun SEN-22857 directly to Qwiic (3.3 V Wire1, 0x4B).
The pinned BB8-IMU library requests game rotation vectors every 10 ms and
converts them to pitch and roll in degrees. No Serial2 bridge is required.

1. Watch USB at 115200. Verify the level, pitch and roll signs against the
   installed tray. Check for about 100 samples per second and no resets.
2. Send 1 to exercise the readiness latch and 0 to clear it. Outputs stay off.
3. Check missing reports, sensor reset and a paused loop. A gap of 50 ms
   invalidates readiness. After recovery a new request is required.
4. Before connecting actuators trace BBFX BODY against the actual shield.
   Verify voltage levels, SyRen mode and stop behavior, Maestro serial mode,
   channel map, joint limits, encoder pins and emergency disable. A software
   timeout cannot stop an actuator during a blocked bus or crashed loop.

Host test from the repository root:

    c++ -std=c++11 -Isrc tests/gate.cpp -o /tmp/bb8-gate && /tmp/bb8-gate
