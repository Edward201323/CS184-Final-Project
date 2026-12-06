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

// The corners of a mesh's outline: for each of `directions` directions spread
// evenly round a sphere, the vertex that sticks out furthest that way. Enough
// of them stand in for the whole mesh when the question is whether any of it
// has gone past a flat surface, such as a table: the first point of a solid
// to cross a plane is always one that sticks out furthest towards it.
std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions);
