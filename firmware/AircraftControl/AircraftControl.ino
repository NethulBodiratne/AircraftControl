// AircraftControl - autonomous flight software for a small 3D-printed plane.
//
// Open this folder in the Arduino IDE (or use arduino-cli / PlatformIO).
// All code lives in src/:
//   src/core/  flight logic (identical to what runs in the PC simulator)
//   src/hal/   sensor, servo, RC and storage drivers
//   src/app.cpp  setup()/loop(), console, logging
//   src/board_config.h  pin maps for each supported board
//
// Before flying anything, run the simulator and the bench checklist in
// docs/flight-test-plan.md.
#include "src/board_config.h"
