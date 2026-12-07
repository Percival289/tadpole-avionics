#pragma once

namespace engine_output {

// Output adapter for the engine module. HIL sends the existing thrust command.
// Real engine hardware output is not implemented yet.
void writeThrust(float newtons);

}
