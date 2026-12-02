#pragma once
#include <cstdint>
enum class FlightStage : uint32_t;
namespace board {
// Platform services only; the Arduino sketch owns every flight decision.
void begin();
void poll();
bool usingHil();
bool takeStartRequest(); // Consume one external request; this does not start an engine.
void setEngineThrust(float newtons); // Publish the sketch's requested actuator output.
void reportFlightStatus(FlightStage stage, uint32_t burnElapsedMs);
}
