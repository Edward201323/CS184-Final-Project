// STL triangle-mesh loader (binary and ASCII).
#pragma once

#include <string>
#include <vector>

#include "math3d.h"

struct Mesh {
    // Six floats per vertex (position, then normal), three vertices per triangle.
    std::vector<float> vertices;
    Vec3 low, high;  // bounding box

    size_t triangleCount() const { return vertices.size() / 18; }
};

// Returns false and fills `error` if the file cannot be read as an STL.
// Every triangle comes out flat: its three corners share the triangle's normal.
bool loadStl(const std::string& path, Mesh& mesh, std::string& error);

// Makes curved surfaces look curved. Where triangles meet at a corner at less
// than `creaseDegrees` to each other, the corner's normal becomes their
// average, so light changes smoothly across them; sharper edges stay sharp.
void smoothNormals(Mesh& mesh, double creaseDegrees);
