#pragma once

namespace engine {

// Apply the thrust requested by the sketch, in newtons.
// Flight stages and burn timing remain in the main sketch.
void setThrust(float newtons);

}
