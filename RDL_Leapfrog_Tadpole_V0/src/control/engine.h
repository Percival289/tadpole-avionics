#pragma once

namespace engine {

// Rated thrust used by the current ideal HIL conversion.
inline constexpr float RATED_THRUST_N = 2224.11f;

// Request a fraction of rated thrust: 0.0 is off, 1.0 is full throttle.
// Values outside this range are limited; non-finite requests command off.
// Flight stages and burn timing remain in the main sketch.
void setThrottle(float requestedThrottle);

}
