#pragma once

#include <cstdint>

enum class FlightStage : uint32_t;

namespace board {

// Select real hardware or HIL and prepare board services.
// The main sketch still owns boot checks and every flight decision.
void begin();

// Process HIL communication once per loop. Returns immediately in real mode.
void poll();

// Return the mode selected by begin().
bool usingHil();

// Read and clear one pending start request.
// The sketch decides whether the current flight stage allows it.
bool takeStartRequest();

// Read and clear a ground-station abort request. The sketch owns the abort action.
bool takeAbortRequest();

// Store the sketch's flight stage and elapsed burn time for telemetry.
void reportFlightStatus(FlightStage stage, uint32_t burnElapsedMs);

}
