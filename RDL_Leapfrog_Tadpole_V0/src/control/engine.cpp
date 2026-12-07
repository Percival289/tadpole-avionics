#include "engine.h"
#include "../platform/engine_output.h"

namespace engine {

void setThrust(float newtons) {

    // Keep engine-specific control here as it is added. Valve and TVC modules
    // can remain separate; this module does not own flight stages or telemetry.
    engine_output::writeThrust(newtons);
}

}
