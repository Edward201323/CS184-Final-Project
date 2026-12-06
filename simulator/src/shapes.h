// Meshes made in code: the platform the arm sits on and the ground plane.
#pragma once

#include "stl.h"

// A slab with rounded corners and a bevelled top edge. Its top face is at
// z = 0 and centred on the origin; it is `width` along X, `depth` along Y and
// `height` thick, all in metres.
Mesh makeSlab(double width, double depth, double height, double cornerRadius, double bevel);

// A flat square facing up, at z = 0, reaching `halfSize` metres from the origin each way.
Mesh makeGround(double halfSize);

// A ball of this radius, in metres, centred on the origin.
Mesh makeSphere(double radius);
