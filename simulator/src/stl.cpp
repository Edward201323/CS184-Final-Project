#include "stl.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <unordered_map>

namespace {

// Adds one triangle. Its normal comes from the corner order (counter-clockwise
// seen from outside); the normal stored in the file is used only when the
// triangle has no area.
void addTriangle(Mesh& mesh, const Vec3 corners[3], Vec3 fileNormal) {
    Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    normal = length(normal) > 0 ? normalize(normal) : normalize(fileNormal);
    for (int i = 0; i < 3; ++i) {
        const Vec3& p = corners[i];
        if (mesh.vertices.empty()) mesh.low = mesh.high = p;
        mesh.low = {std::min(mesh.low.x, p.x), std::min(mesh.low.y, p.y), std::min(mesh.low.z, p.z)};
        mesh.high = {std::max(mesh.high.x, p.x), std::max(mesh.high.y, p.y), std::max(mesh.high.z, p.z)};
        for (double value : {p.x, p.y, p.z, normal.x, normal.y, normal.z}) {
            mesh.vertices.push_back(static_cast<float>(value));
        }
    }
}

float readFloat(const char* bytes) {
    float value;
    std::memcpy(&value, bytes, sizeof value);  // STL floats are little-endian, like this machine
    return value;
}

Vec3 readVec3(const char* bytes) {
    return {readFloat(bytes), readFloat(bytes + 4), readFloat(bytes + 8)};
}

// Binary layout: 80-byte header, a 32-bit triangle count, then 50 bytes per
// triangle: normal, three corners (twelve 32-bit floats) and two unused bytes.
const size_t kHeaderBytes = 84, kTriangleBytes = 50;

void parseBinary(const std::string& data, uint32_t count, Mesh& mesh) {
    mesh.vertices.reserve(static_cast<size_t>(count) * 18);
    for (uint32_t i = 0; i < count; ++i) {
        const char* record = data.data() + kHeaderBytes + i * kTriangleBytes;
        Vec3 corners[3] = {readVec3(record + 12), readVec3(record + 24), readVec3(record + 36)};
        addTriangle(mesh, corners, readVec3(record));
    }
}

// ASCII layout: "facet normal x y z", then three "vertex x y z" lines per triangle.
bool parseAscii(const std::string& data, Mesh& mesh) {
    std::istringstream in(data);
    std::string word;
    Vec3 normal, corners[3];
    int corner = 0;
    while (in >> word) {
        if (word == "normal") {
            in >> normal.x >> normal.y >> normal.z;
        } else if (word == "vertex") {
            in >> corners[corner].x >> corners[corner].y >> corners[corner].z;
            if (++corner == 3) {
                addTriangle(mesh, corners, normal);
                corner = 0;
            }
        }
        if (!in) return false;
    }
    return corner == 0;
}

}  // namespace

void smoothNormals(Mesh& mesh, double creaseDegrees) {
    const size_t corners = mesh.vertices.size() / 6;
    const float* data = mesh.vertices.data();
    auto position = [&](size_t corner) { return Vec3{data[corner * 6], data[corner * 6 + 1], data[corner * 6 + 2]}; };
    auto normal = [&](size_t corner) { return Vec3{data[corner * 6 + 3], data[corner * 6 + 4], data[corner * 6 + 5]}; };

    // An STL repeats a shared point in every triangle that uses it, bit for
    // bit, so corners at the same place can be found by their exact bytes.
    struct Place {
        float x, y, z;
        bool operator==(const Place& other) const { return x == other.x && y == other.y && z == other.z; }
    };
    struct PlaceHash {
        size_t operator()(const Place& p) const {
            uint32_t bits[3];
            std::memcpy(bits, &p, sizeof bits);
            return (bits[0] * 73856093u) ^ (bits[1] * 19349663u) ^ (bits[2] * 83492791u);
        }
    };
    std::unordered_map<Place, std::vector<uint32_t>, PlaceHash> cornersAt;
    cornersAt.reserve(corners / 4);
    // Each triangle counts in proportion to the angle it has at the corner,
    // which keeps long thin triangles from pulling the average their way.
    std::vector<Vec3> weighted(corners);
    for (size_t corner = 0; corner < corners; ++corner) {
        const size_t first = corner - corner % 3;
        const Vec3 here = position(corner);
        const Vec3 a = normalize(position(first + (corner + 1) % 3) - here);
        const Vec3 b = normalize(position(first + (corner + 2) % 3) - here);
        weighted[corner] = normal(corner) * std::acos(std::max(-1.0, std::min(1.0, dot(a, b))));
        cornersAt[{data[corner * 6], data[corner * 6 + 1], data[corner * 6 + 2]}].push_back(static_cast<uint32_t>(corner));
    }

    const double cosCrease = std::cos(creaseDegrees * 3.14159265358979323846 / 180);
    std::vector<float> smoothed(mesh.vertices);
    for (const auto& [place, group] : cornersAt) {
        for (uint32_t corner : group) {
            const Vec3 own = normal(corner);
            Vec3 sum;
            for (uint32_t other : group) {
                if (dot(own, normal(other)) >= cosCrease) sum = sum + weighted[other];
            }
            const Vec3 average = length(sum) > 0 ? normalize(sum) : own;
            smoothed[corner * 6 + 3] = static_cast<float>(average.x);
            smoothed[corner * 6 + 4] = static_cast<float>(average.y);
            smoothed[corner * 6 + 5] = static_cast<float>(average.z);
        }
    }
    mesh.vertices.swap(smoothed);
}

bool loadStl(const std::string& path, Mesh& mesh, std::string& error) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        error = "cannot open " + path;
        return false;
    }
    std::string data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    mesh = Mesh();

    // A binary file's size is fixed by its triangle count. Checking that is
    // more reliable than looking for "solid", which binary headers may contain.
    uint32_t count = 0;
    if (data.size() >= kHeaderBytes) std::memcpy(&count, data.data() + 80, sizeof count);
    if (data.size() >= kHeaderBytes && data.size() == kHeaderBytes + count * kTriangleBytes) {
        parseBinary(data, count, mesh);
    } else if (data.compare(0, 5, "solid") != 0 || !parseAscii(data, mesh)) {
        error = path + " is not a valid STL file";
        return false;
    }
    if (mesh.vertices.empty()) {
        error = path + " has no triangles";
        return false;
    }
    return true;
}

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions) {
    const double kPi = 3.14159265358979323846;
    // Directions wound round the sphere in a spiral, each turned from the last by the golden angle.
    std::vector<Vec3> ways;
    for (int i = 0; i < directions; ++i) {
        const double z = 1 - 2 * (i + 0.5) / directions, r = std::sqrt(1 - z * z), turn = i * kPi * (3 - std::sqrt(5.0));
        ways.push_back({r * std::cos(turn), r * std::sin(turn), z});
    }
    std::vector<size_t> furthest(ways.size(), 0);
    std::vector<double> reach(ways.size(), -1e300);
    const size_t count = mesh.vertices.size() / 6;
    for (size_t v = 0; v < count; ++v) {
        const Vec3 p{mesh.vertices[v * 6], mesh.vertices[v * 6 + 1], mesh.vertices[v * 6 + 2]};
        for (size_t w = 0; w < ways.size(); ++w) {
            const double along = dot(p, ways[w]);
            if (along > reach[w]) reach[w] = along, furthest[w] = v;
        }
    }
    // Many directions pick the same corner; keep each once.
    std::sort(furthest.begin(), furthest.end());
    furthest.erase(std::unique(furthest.begin(), furthest.end()), furthest.end());
    std::vector<Vec3> points;
    if (!count) return points;
    for (size_t v : furthest) points.push_back({mesh.vertices[v * 6], mesh.vertices[v * 6 + 1], mesh.vertices[v * 6 + 2]});
    return points;
}
