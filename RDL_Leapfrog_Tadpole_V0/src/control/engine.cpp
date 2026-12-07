#include "engine.h"
#include "../platform/engine_output.h"

#include <algorithm>
#include <cmath>

namespace engine {

void setThrottle(float requestedThrottle) {

    if (!std::isfinite(requestedThrottle)) {
        requestedThrottle = 0;
    }

    requestedThrottle = std::clamp(requestedThrottle, 0.0f, 1.0f);

    // The current HIL model accepts ideal thrust in newtons. Valve calibration
    // and real engine control belong here when they are implemented later.
    const float thrustNewtons = requestedThrottle * RATED_THRUST_N;

    engine_output::writeThrust(thrustNewtons);
}

}
