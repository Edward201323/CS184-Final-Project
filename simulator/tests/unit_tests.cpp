// Unit tests for the simulator's own code that needs no window: the vector
// and matrix helpers, the STL and URDF loaders, forward and inverse
// kinematics, the check that keeps the arm out of itself, the joint map, the
// UDP receiver, the PNG writer, the meshes made in code, and the class that
// runs the streamer's scripts.
//
//     cmake --build simulator/build --target simulator_tests
//     simulator/build/simulator_tests
//
// No test library: CHECK counts what holds and what does not, every test
// prints one line, a check that fails prints what it got, and the program
// exits with 1 if anything failed. Nothing here opens a window, reads the
// arm or starts any of the streamer's scripts. Files it needs are written
// to a temporary folder and removed at the end.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "ik.h"
#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "png.h"
#include "process.h"
#include "selfcollision.h"
#include "shapes.h"
#include "stl.h"
#include "udp.h"
#include "urdf.h"

namespace {

const double kPi = 3.14159265358979323846;
const double kDegrees = kPi / 180;

// ---------------------------------------------------------------- the harness

int g_checks = 0, g_failures = 0;      // over the whole run
int g_testChecks = 0, g_testFailures = 0;  // in the test that is running
int g_tests = 0, g_testsFailed = 0;
std::string g_test;

void endTest() {
    if (g_test.empty()) return;
    std::printf("%s  %s (%d checks)\n", g_testFailures ? "FAIL" : "ok  ", g_test.c_str(), g_testChecks);
    std::fflush(stdout);
    ++g_tests;
    if (g_testFailures) ++g_testsFailed;
    g_test.clear();
}

// Starts a test: every CHECK until the next one belongs to it.
void test(const std::string& name) {
    endTest();
    g_test = name;
    g_testChecks = g_testFailures = 0;
}

void check(bool ok, const char* what, int line, const std::string& detail = "") {
    ++g_checks;
    ++g_testChecks;
    if (ok) return;
    ++g_failures;
    ++g_testFailures;
    // The first few failures of a test say what went wrong; a loop that fails a thousand times does not fill the screen.
    if (g_testFailures <= 4) {
        std::printf("FAIL    %s: line %d: %s%s%s\n", g_test.c_str(), line, what, detail.empty() ? "" : " | ", detail.c_str());
    }
}

std::string number(double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.9g", value);
    return text;
}

std::string words(Vec3 v) {
    return "(" + number(v.x) + ", " + number(v.y) + ", " + number(v.z) + ")";
}

void checkNear(double got, double expected, double tolerance, const char* what, int line) {
    check(std::fabs(got - expected) <= tolerance, what, line,
          "got " + number(got) + ", expected " + number(expected) + " within " + number(tolerance));
}

void checkVec(Vec3 got, Vec3 expected, double tolerance, const char* what, int line) {
    check(length(got - expected) <= tolerance, what, line,
          "got " + words(got) + ", expected " + words(expected) + " within " + number(tolerance));
}

#define CHECK(condition) check((condition), #condition, __LINE__)
#define CHECK_MSG(condition, detail) check((condition), #condition, __LINE__, (detail))
#define CHECK_NEAR(got, expected, tolerance) checkNear((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)
#define CHECK_VEC(got, expected, tolerance) checkVec((got), (expected), (tolerance), #got " ~ " #expected, __LINE__)

// The same numbers every run.
struct Random {
    unsigned long long state;
    explicit Random(unsigned long long seed) : state(seed) {}
    double next() {  // 0 up to, not including, 1
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11) / 9007199254740992.0;
    }
    double between(double low, double high) { return low + next() * (high - low); }
    Vec3 direction() {  // a point on the unit sphere
        const double z = between(-1, 1), turn = between(0, 2 * kPi), r = std::sqrt(1 - z * z);
        return {r * std::cos(turn), r * std::sin(turn), z};
    }
};

void writeFile(const std::string& path, const std::string& contents) {
    std::ofstream file(path, std::ios::binary);
    file.write(contents.data(), static_cast<std::streamsize>(contents.size()));
}

std::string readFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

double secondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Calls `done` every few milliseconds until it says yes or `seconds` have gone by. Returns what it said last.
bool waitUntil(const std::function<bool()>& done, double seconds) {
    const auto start = std::chrono::steady_clock::now();
    while (true) {
        if (done()) return true;
        if (secondsSince(start) > seconds) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
}

Vec3 positionOf(const Mat4& m) {
    return {m.at(0, 3), m.at(1, 3), m.at(2, 3)};
}

// A direction turned by a transform: its rotation without its translation.
Vec3 turned(const Mat4& m, Vec3 v) {
    return transformPoint(m, v) - positionOf(m);
}

// How far a matrix is from another, as the largest difference between two of their sixteen numbers.
double apart(const Mat4& a, const Mat4& b) {
    double most = 0;
    for (int i = 0; i < 16; ++i) most = std::max(most, std::fabs(a.m[i] - b.m[i]));
    return most;
}

// True if the rotation part of a transform keeps lengths and angles and does not mirror.
bool isRigid(const Mat4& m, double tolerance = 1e-9) {
    const Vec3 x = turned(m, {1, 0, 0}), y = turned(m, {0, 1, 0}), z = turned(m, {0, 0, 1});
    return std::fabs(length(x) - 1) < tolerance && std::fabs(length(y) - 1) < tolerance && std::fabs(length(z) - 1) < tolerance &&
           std::fabs(dot(x, y)) < tolerance && std::fabs(dot(y, z)) < tolerance && std::fabs(dot(x, z)) < tolerance &&
           length(cross(x, y) - z) < tolerance && m.at(3, 0) == 0 && m.at(3, 1) == 0 && m.at(3, 2) == 0 && m.at(3, 3) == 1;
}

// ---------------------------------------------------------------- shapes to test with

using Triangle = std::array<Vec3, 3>;

// The twelve triangles of a box, each listed counter-clockwise seen from outside.
std::vector<Triangle> boxTriangles(Vec3 low, Vec3 high) {
    Vec3 c[8];
    for (int i = 0; i < 8; ++i) c[i] = {i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z};
    const int faces[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
    std::vector<Triangle> triangles;
    for (const auto& f : faces) {
        triangles.push_back({c[f[0]], c[f[1]], c[f[2]]});
        triangles.push_back({c[f[0]], c[f[2]], c[f[3]]});
    }
    return triangles;
}

Vec3 asFloats(Vec3 p) {  // what a point becomes once it has been through an STL file's 32-bit numbers
    return {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
}

// A ball made of flat triangles. Triangles that meet at a point use exactly
// the same numbers for it, as an STL file's do.
std::vector<Triangle> ballTriangles(double radius, int rings, int slices) {
    auto point = [&](int ring, int slice) {
        if (ring == 0) return Vec3{0, 0, radius};
        if (ring == rings) return Vec3{0, 0, -radius};
        const double polar = kPi * ring / rings, around = 2 * kPi * (slice % slices) / slices;
        return asFloats({radius * std::sin(polar) * std::cos(around), radius * std::sin(polar) * std::sin(around),
                         radius * std::cos(polar)});
    };
    std::vector<Triangle> triangles;
    for (int ring = 0; ring < rings; ++ring) {
        for (int slice = 0; slice < slices; ++slice) {
            const Vec3 a = point(ring, slice), b = point(ring + 1, slice), c = point(ring + 1, slice + 1), d = point(ring, slice + 1);
            if (ring + 1 < rings) triangles.push_back({a, b, c});  // at the bottom b and c are the same point
            if (ring > 0) triangles.push_back({a, c, d});          // at the top a and d are
        }
    }
    return triangles;
}

// A cylinder standing on z = 0: a round wall with a flat cap at each end.
std::vector<Triangle> cylinderTriangles(double radius, double height, int sides) {
    auto rim = [&](int side, double z) {
        const double around = 2 * kPi * (side % sides) / sides;
        return asFloats({radius * std::cos(around), radius * std::sin(around), z});
    };
    std::vector<Triangle> triangles;
    for (int side = 0; side < sides; ++side) {
        const Vec3 b0 = rim(side, 0), b1 = rim(side + 1, 0), t0 = rim(side, height), t1 = rim(side + 1, height);
        triangles.push_back({b0, b1, t1});
        triangles.push_back({b0, t1, t0});
        triangles.push_back({Vec3{0, 0, height}, t0, t1});
        triangles.push_back({Vec3{0, 0, 0}, b1, b0});
    }
    return triangles;
}

Vec3 normalOf(const Triangle& t) {
    return normalize(cross(t[1] - t[0], t[2] - t[0]));
}

// The bytes of a binary STL file holding these triangles.
std::string binaryStl(const std::vector<Triangle>& triangles, const std::string& header = "made by unit_tests.cpp") {
    std::string data(80, '\0');
    std::copy(header.begin(), header.begin() + std::min<size_t>(header.size(), 80), data.begin());
    const uint32_t count = static_cast<uint32_t>(triangles.size());
    data.append(reinterpret_cast<const char*>(&count), 4);
    for (const Triangle& t : triangles) {
        const Vec3 n = normalOf(t);
        for (Vec3 v : {n, t[0], t[1], t[2]}) {
            const float numbers[3] = {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
            data.append(reinterpret_cast<const char*>(numbers), 12);
        }
        data.append(2, '\0');
    }
    return data;
}

// The same triangles as the text kind of STL file.
std::string asciiStl(const std::vector<Triangle>& triangles) {
    std::ostringstream out;
    out.precision(9);
    out << "solid test\n";
    for (const Triangle& t : triangles) {
        const Vec3 n = normalOf(t);
        out << "  facet normal " << n.x << " " << n.y << " " << n.z << "\n    outer loop\n";
        for (const Vec3& v : t) out << "      vertex " << v.x << " " << v.y << " " << v.z << "\n";
        out << "    endloop\n  endfacet\n";
    }
    out << "endsolid test\n";
    return out.str();
}

Vec3 cornerPosition(const Mesh& mesh, size_t corner) {
    return {mesh.vertices[corner * 6], mesh.vertices[corner * 6 + 1], mesh.vertices[corner * 6 + 2]};
}

Vec3 cornerNormal(const Mesh& mesh, size_t corner) {
    return {mesh.vertices[corner * 6 + 3], mesh.vertices[corner * 6 + 4], mesh.vertices[corner * 6 + 5]};
}

Mesh meshOf(const std::vector<Triangle>& triangles, const std::string& folder) {
    const std::string path = folder + "/mesh-of.stl";
    writeFile(path, binaryStl(triangles));
    Mesh mesh;
    std::string error;
    loadStl(path, mesh, error);
    return mesh;
}

// How far a set of points reaches in a direction.
double reachOf(const std::vector<Vec3>& points, Vec3 direction) {
    double most = -1e300;
    for (const Vec3& p : points) most = std::max(most, dot(p, direction));
    return most;
}

std::vector<Vec3> allCorners(const Mesh& mesh) {
    std::vector<Vec3> points;
    for (size_t corner = 0; corner < mesh.vertices.size() / 6; ++corner) points.push_back(cornerPosition(mesh, corner));
    return points;
}

// ---------------------------------------------------------------- math3d.h

// A point through all four rows of a matrix, then divided by w, as the graphics card does it.
Vec3 projected(const Mat4& m, Vec3 p, double* wOut = nullptr) {
    double out[4];
    for (int row = 0; row < 4; ++row) out[row] = m.at(row, 0) * p.x + m.at(row, 1) * p.y + m.at(row, 2) * p.z + m.at(row, 3);
    if (wOut) *wOut = out[3];
    return {out[0] / out[3], out[1] / out[3], out[2] / out[3]};
}

void testMath() {
    test("math3d: vectors");
    CHECK_VEC(Vec3({1, 2, 3}) + Vec3({4, 5, 6}), Vec3({5, 7, 9}), 0);
    CHECK_VEC(Vec3({1, 2, 3}) - Vec3({4, 5, 6}), Vec3({-3, -3, -3}), 0);
    CHECK_VEC(Vec3({1, 2, 3}) * 2, Vec3({2, 4, 6}), 0);
    CHECK_NEAR(dot({1, 2, 3}, {4, 5, 6}), 32, 0);
    CHECK_VEC(cross({1, 0, 0}, {0, 1, 0}), Vec3({0, 0, 1}), 0);
    CHECK_VEC(cross({0, 1, 0}, {0, 0, 1}), Vec3({1, 0, 0}), 0);
    CHECK_VEC(cross({2, 3, 4}, {2, 3, 4}), Vec3({0, 0, 0}), 0);
    CHECK_NEAR(length({3, 4, 12}), 13, 1e-12);
    CHECK_NEAR(length(normalize({3, 4, 12})), 1, 1e-12);
    CHECK_VEC(normalize({0, 0, 0}), Vec3({0, 0, 0}), 0);  // nothing to divide by: left as it is, not turned into NaN

    test("math3d: a new matrix changes nothing, and (row, column) is where OpenGL expects it");
    const Mat4 identity;
    CHECK_VEC(transformPoint(identity, {1, 2, 3}), Vec3({1, 2, 3}), 0);
    const Mat4 moved = translation({7, 8, 9});
    CHECK(moved.m[12] == 7 && moved.m[13] == 8 && moved.m[14] == 9);
    CHECK(moved.at(0, 3) == 7 && moved.at(1, 3) == 8 && moved.at(2, 3) == 9);
    CHECK_VEC(transformPoint(moved, {1, 2, 3}), Vec3({8, 10, 12}), 0);
    CHECK_VEC(transformPoint(scaling({2, 3, 4}), {1, 2, 3}), Vec3({2, 6, 12}), 0);

    test("math3d: rotationAboutAxis at known angles");
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, kPi / 2), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({1, 0, 0}, kPi / 2), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 1, 0}, kPi / 2), {0, 0, 1}), Vec3({1, 0, 0}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, kPi), {1, 2, 3}), Vec3({-1, -2, 3}), 1e-12);
    CHECK_VEC(transformPoint(rotationAboutAxis({0, 0, 1}, -kPi / 2), {1, 0, 0}), Vec3({0, -1, 0}), 1e-12);
    CHECK_NEAR(apart(rotationAboutAxis({0.3, -0.5, 0.8}, 0), identity), 0, 1e-15);
    CHECK_NEAR(apart(rotationAboutAxis({0, 0, 1}, 2 * kPi), identity), 0, 1e-12);
    // A third of a turn about the long diagonal sends x to y, y to z and z to x.
    const Mat4 diagonal = rotationAboutAxis({1, 1, 1}, 2 * kPi / 3);
    CHECK_VEC(transformPoint(diagonal, {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    CHECK_VEC(transformPoint(diagonal, {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);

    test("math3d: rotationAboutAxis for any axis and angle");
    Random random(1);
    for (int trial = 0; trial < 200; ++trial) {
        const Vec3 axis = random.direction();
        const double angle = random.between(-2 * kPi, 2 * kPi), other = random.between(-kPi, kPi);
        const Mat4 r = rotationAboutAxis(axis, angle);
        CHECK(isRigid(r));
        CHECK_VEC(transformPoint(r, axis), axis, 1e-12);  // the axis itself stays put
        // An axis of any length means the same turn.
        CHECK_NEAR(apart(rotationAboutAxis(axis * random.between(0.1, 9), angle), r), 0, 1e-12);
        // Two turns about one axis add up, and turning back undoes it.
        CHECK_NEAR(apart(r * rotationAboutAxis(axis, other), rotationAboutAxis(axis, angle + other)), 0, 1e-12);
        CHECK_NEAR(apart(r * rotationAboutAxis(axis, -angle), identity), 0, 1e-12);
        // A point at right angles to the axis ends up `angle` away from where it was.
        const Vec3 side = normalize(cross(axis, std::fabs(axis.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
        CHECK_NEAR(dot(transformPoint(r, side), side), std::cos(angle), 1e-12);
        CHECK_NEAR(dot(transformPoint(r, side), cross(axis, side)), std::sin(angle), 1e-12);  // right-handed
    }

    test("math3d: matrices multiply right to left");
    const Mat4 quarter = rotationAboutAxis({0, 0, 1}, kPi / 2), along = translation({1, 0, 0});
    CHECK_VEC(transformPoint(along * quarter, {1, 0, 0}), Vec3({1, 1, 0}), 1e-12);  // turned, then moved
    CHECK_VEC(transformPoint(quarter * along, {1, 0, 0}), Vec3({0, 2, 0}), 1e-12);  // moved, then turned
    for (int trial = 0; trial < 50; ++trial) {
        const Mat4 a = translation(random.direction()) * rotationAboutAxis(random.direction(), random.between(-3, 3));
        const Mat4 b = translation(random.direction()) * rotationAboutAxis(random.direction(), random.between(-3, 3));
        const Mat4 c = scaling({random.between(0.5, 2), random.between(0.5, 2), random.between(0.5, 2)});
        const Vec3 p = random.direction() * 3;
        CHECK_VEC(transformPoint(a * b, p), transformPoint(a, transformPoint(b, p)), 1e-12);
        CHECK_NEAR(apart((a * b) * c, a * (b * c)), 0, 1e-12);
        CHECK_NEAR(apart(a * identity, a), 0, 0);
        CHECK_NEAR(apart(identity * a, a), 0, 0);
    }

    test("math3d: rotationFromRpy is roll about X, then pitch about Y, then yaw about Z");
    CHECK_VEC(transformPoint(rotationFromRpy(kPi / 2, 0, 0), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(0, kPi / 2, 0), {1, 0, 0}), Vec3({0, 0, -1}), 1e-12);
    CHECK_VEC(transformPoint(rotationFromRpy(0, 0, kPi / 2), {1, 0, 0}), Vec3({0, 1, 0}), 1e-12);
    // Roll first: y goes up to z, and the yaw that follows leaves z alone. The other order would give -x.
    CHECK_VEC(transformPoint(rotationFromRpy(kPi / 2, 0, kPi / 2), {0, 1, 0}), Vec3({0, 0, 1}), 1e-12);
    // Pitch before yaw: x goes down to -z and stays there. The other order would send it to y first.
    CHECK_VEC(transformPoint(rotationFromRpy(0, kPi / 2, kPi / 2), {1, 0, 0}), Vec3({0, 0, -1}), 1e-12);
    for (int trial = 0; trial < 50; ++trial) {
        const double roll = random.between(-3, 3), pitch = random.between(-1.5, 1.5), yaw = random.between(-3, 3);
        const Mat4 expected = rotationAboutAxis({0, 0, 1}, yaw) * rotationAboutAxis({0, 1, 0}, pitch) * rotationAboutAxis({1, 0, 0}, roll);
        CHECK_NEAR(apart(rotationFromRpy(roll, pitch, yaw), expected), 0, 1e-12);
        CHECK(isRigid(rotationFromRpy(roll, pitch, yaw)));
    }

    test("math3d: perspective puts the near plane at -1, the far plane at +1 and the edges of the view at +-1");
    {
        const double fov = 90 * kDegrees, aspect = 2, near = 1, far = 10;
        const Mat4 p = perspective(fov, aspect, near, far);
        double w = 0;
        CHECK_VEC(projected(p, {0, 0, -near}, &w), Vec3({0, 0, -1}), 1e-12);
        CHECK_NEAR(w, near, 1e-12);  // w is the distance in front of the camera
        CHECK_VEC(projected(p, {0, 0, -far}, &w), Vec3({0, 0, 1}), 1e-12);
        CHECK_NEAR(w, far, 1e-12);
        // A quarter turn of view: at distance d the picture is d high above the middle and 2d wide of it.
        CHECK_VEC(projected(p, {2, 1, -1}), Vec3({1, 1, -1}), 1e-12);
        CHECK_VEC(projected(p, {-10, -5, -5}), Vec3({-1, -1, projected(p, {0, 0, -5}).z}), 1e-12);
        CHECK(projected(p, {0, 0, -3}).z > projected(p, {0, 0, -2}).z);  // further away is deeper
        const Mat4 narrow = perspective(38 * kDegrees, 980.0 / 800, 0.03, 400);  // the simulator's own view
        CHECK_NEAR(projected(narrow, {0, std::tan(19 * kDegrees) * 2, -2}).y, 1, 1e-12);
        CHECK_NEAR(projected(narrow, {std::tan(19 * kDegrees) * 2 * 980.0 / 800, 0, -2}).x, 1, 1e-12);
    }

    test("math3d: orthographic maps its box onto the cube from -1 to 1");
    {
        const Mat4 o = orthographic(-2, 6, -1, 3, 0.5, 20.5);
        CHECK_VEC(transformPoint(o, {-2, -1, -0.5}), Vec3({-1, -1, -1}), 1e-12);
        CHECK_VEC(transformPoint(o, {6, 3, -20.5}), Vec3({1, 1, 1}), 1e-12);
        CHECK_VEC(transformPoint(o, {2, 1, -10.5}), Vec3({0, 0, 0}), 1e-12);
        CHECK(o.at(3, 3) == 1 && o.at(3, 2) == 0);  // no perspective: w stays 1
    }

    test("math3d: lookAt puts the eye at the origin looking down -Z with up as +Y");
    for (int trial = 0; trial < 100; ++trial) {
        const Vec3 eye = random.direction() * random.between(0.2, 5);
        Vec3 target = eye + random.direction() * random.between(0.2, 5);
        if (std::fabs(normalize(target - eye).z) > 0.98) target.x += 1;  // not straight up or down: there "up" means nothing
        const Mat4 view = lookAt(eye, target, {0, 0, 1});
        const double distance = length(target - eye);
        CHECK(isRigid(view));
        CHECK_VEC(transformPoint(view, eye), Vec3({0, 0, 0}), 1e-12);
        CHECK_VEC(transformPoint(view, target), Vec3({0, 0, -distance}), 1e-11);
        // A point straight above the eye in the world is in the upper half of the picture, and not to either side.
        const Vec3 above = transformPoint(view, eye + Vec3{0, 0, 1});
        CHECK(above.y > 0);
        CHECK_NEAR(above.x, 0, 1e-12);
        // What is to the right of the line of sight comes out at +X.
        const Vec3 right = normalize(cross(target - eye, {0, 0, 1}));
        CHECK_VEC(transformPoint(view, eye + right), Vec3({1, 0, 0}), 1e-12);
    }
}

// ---------------------------------------------------------------- stl.cpp

void testStl(const std::string& folder) {
    const Vec3 low{-0.5, 1, 2}, high{1.5, 2, 5};
    const std::vector<Triangle> box = boxTriangles(low, high);
    std::string error;

    test("stl: a binary file loads");
    Mesh binary;
    writeFile(folder + "/box-binary.stl", binaryStl(box));
    CHECK(loadStl(folder + "/box-binary.stl", binary, error));
    CHECK(binary.triangleCount() == 12);
    CHECK(binary.vertices.size() == 12 * 18);
    CHECK_VEC(binary.low, low, 1e-6);
    CHECK_VEC(binary.high, high, 1e-6);
    for (size_t t = 0; t < binary.triangleCount(); ++t) {
        for (int k = 0; k < 3; ++k) {
            CHECK_VEC(cornerPosition(binary, t * 3 + k), box[t][k], 1e-6);  // same corners, same order
            CHECK_VEC(cornerNormal(binary, t * 3 + k), normalOf(box[t]), 1e-6);  // flat: all three share the triangle's normal
        }
        // And that normal points out of the box.
        const Vec3 middle = (box[t][0] + box[t][1] + box[t][2]) * (1.0 / 3);
        CHECK(dot(cornerNormal(binary, t * 3), middle - (low + high) * 0.5) > 0);
        CHECK_NEAR(length(cornerNormal(binary, t * 3)), 1, 1e-6);
    }

    test("stl: the text kind of file gives the same mesh as the binary kind");
    Mesh ascii;
    writeFile(folder + "/box-ascii.stl", asciiStl(box));
    CHECK(loadStl(folder + "/box-ascii.stl", ascii, error));
    CHECK(ascii.triangleCount() == 12);
    CHECK(ascii.vertices == binary.vertices);
    CHECK_VEC(ascii.low, binary.low, 0);
    CHECK_VEC(ascii.high, binary.high, 0);

    test("stl: a binary file whose header starts with \"solid\" is still read as binary");
    Mesh named;
    writeFile(folder + "/box-solid.stl", binaryStl(box, "solid but really binary"));
    CHECK(loadStl(folder + "/box-solid.stl", named, error));
    CHECK(named.vertices == binary.vertices);

    test("stl: normals come from the corners; the file's normal is used only for a triangle with no area");
    {
        // One good triangle whose stored normal is wrong, and one squashed flat to a line whose stored normal is all there is.
        std::string data(80, '\0');
        const uint32_t count = 2;
        data.append(reinterpret_cast<const char*>(&count), 4);
        const float good[12] = {0, 0, -1, /* really faces +z: */ 0, 0, 0, 1, 0, 0, 0, 1, 0};
        const float flat[12] = {0, 1, 0, /* a line: */ 0, 0, 0, 1, 0, 0, 2, 0, 0};
        data.append(reinterpret_cast<const char*>(good), 48).append(2, '\0');
        data.append(reinterpret_cast<const char*>(flat), 48).append(2, '\0');
        writeFile(folder + "/normals.stl", data);
        Mesh mesh;
        CHECK(loadStl(folder + "/normals.stl", mesh, error));
        CHECK(mesh.triangleCount() == 2);
        CHECK_VEC(cornerNormal(mesh, 0), Vec3({0, 0, 1}), 1e-6);
        CHECK_VEC(cornerNormal(mesh, 3), Vec3({0, 1, 0}), 1e-6);
    }

    test("stl: loading replaces what the mesh held before");
    {
        Mesh mesh = binary;
        const std::vector<Triangle> small = boxTriangles({0, 0, 0}, {1, 1, 1});
        writeFile(folder + "/small.stl", binaryStl({small[0]}));
        CHECK(loadStl(folder + "/small.stl", mesh, error));
        CHECK(mesh.triangleCount() == 1);
        CHECK_VEC(mesh.low, Vec3({0, 0, 0}), 0);
    }

    test("stl: files that are not STL are refused, with a reason");
    {
        Mesh mesh;
        auto refused = [&](const std::string& name, const std::string& contents, bool write = true) {
            if (write) writeFile(folder + "/" + name, contents);
            std::string why;
            const bool loaded = loadStl(folder + "/" + name, mesh, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(!why.empty(), name + " gave no reason");
            CHECK_MSG(why.find(name) != std::string::npos, "the reason does not name the file: " + why);
        };
        refused("missing.stl", "", false);
        refused("empty.stl", "");
        refused("garbage.stl", "this is not a mesh at all, just some words in a file");
        const std::string whole = binaryStl(box);
        refused("truncated.stl", whole.substr(0, whole.size() - 10));
        refused("too-long.stl", whole + "extra");
        refused("header-only.stl", whole.substr(0, 84).replace(80, 4, std::string(4, '\0')));  // a binary file that says it has no triangles
        refused("solid-no-triangles.stl", "solid nothing\nendsolid nothing\n");
        refused("solid-two-corners.stl", "solid broken\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nendloop\nendfacet\nendsolid\n");
        refused("solid-not-numbers.stl", "solid broken\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex one 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid\n");
    }

    test("stl: every mesh of the real arm loads");
    {
        Robot robot;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        std::set<std::string> files;
        for (const Link& link : robot.links) {
            for (const Visual& visual : link.visuals) files.insert(visual.meshPath);
        }
        CHECK(files.size() == 13);
        for (const std::string& file : files) {
            Mesh mesh;
            CHECK_MSG(loadStl(file, mesh, error), error);
            CHECK(mesh.triangleCount() > 10);
            // Parts of a desk-top arm, in metres: none is as much as half a metre across.
            CHECK(length(mesh.high - mesh.low) > 0.005 && length(mesh.high - mesh.low) < 0.5);
            bool unit = true;
            for (size_t corner = 0; corner < mesh.vertices.size() / 6; ++corner) {
                unit = unit && std::fabs(length(cornerNormal(mesh, corner)) - 1) < 1e-3;
            }
            CHECK_MSG(unit, file + " has a normal that is not of length 1");
        }
    }

    test("smoothNormals: a box keeps its hard edges");
    {
        Mesh smoothed = binary;
        smoothNormals(smoothed, 35);
        CHECK(smoothed.vertices.size() == binary.vertices.size());
        double worst = 0;
        for (size_t i = 0; i < binary.vertices.size(); ++i) worst = std::max<double>(worst, std::fabs(smoothed.vertices[i] - binary.vertices[i]));
        CHECK_NEAR(worst, 0, 1e-6);  // faces meet at 90 degrees, more than 35: nothing is averaged
    }

    test("smoothNormals: with the limit above 90 degrees a box's corners are rounded off");
    {
        Mesh smoothed = binary;
        smoothNormals(smoothed, 100);
        const Vec3 middle = (low + high) * 0.5;
        for (size_t corner = 0; corner < smoothed.vertices.size() / 6; ++corner) {
            // Every corner's normal now points along the box's diagonal through that corner: the three faces count equally.
            const Vec3 from = cornerPosition(smoothed, corner) - middle;
            const Vec3 expected = normalize({from.x > 0 ? 1.0 : -1.0, from.y > 0 ? 1.0 : -1.0, from.z > 0 ? 1.0 : -1.0});
            CHECK_VEC(cornerNormal(smoothed, corner), expected, 1e-5);
            CHECK_VEC(cornerPosition(smoothed, corner), cornerPosition(binary, corner), 0);  // only normals change
        }
    }

    test("smoothNormals: a ball of flat triangles gets one normal per point, pointing outwards");
    {
        const double radius = 0.04;
        Mesh ball = meshOf(ballTriangles(radius, 24, 48), folder);
        CHECK(ball.triangleCount() == 2 * 24 * 48 - 2 * 48);
        const Mesh flat = ball;
        smoothNormals(ball, 35);
        // Corners at the same place, by their exact numbers.
        std::vector<size_t> order(ball.vertices.size() / 6);
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        auto place = [&](size_t corner) {
            return std::make_tuple(ball.vertices[corner * 6], ball.vertices[corner * 6 + 1], ball.vertices[corner * 6 + 2]);
        };
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return place(a) < place(b); });
        int places = 0, differedBefore = 0;
        for (size_t i = 0; i < order.size(); ++i) {
            const size_t corner = order[i];
            CHECK_NEAR(length(cornerNormal(ball, corner)), 1, 1e-5);
            // Within three degrees of straight out from the middle.
            CHECK(dot(cornerNormal(ball, corner), normalize(cornerPosition(ball, corner))) > std::cos(3 * kDegrees));
            if (i == 0 || place(order[i - 1]) != place(corner)) {
                ++places;
            } else {
                CHECK_VEC(cornerNormal(ball, corner), cornerNormal(ball, order[i - 1]), 1e-6);  // shared with its neighbours
                if (length(cornerNormal(flat, corner) - cornerNormal(flat, order[i - 1])) > 1e-3) ++differedBefore;
            }
        }
        CHECK(places == 23 * 48 + 2);
        CHECK(differedBefore > 1000);  // before smoothing, the triangles round a point each had their own
    }

    test("smoothNormals: a cylinder's wall is smoothed and its caps stay flat");
    {
        const double radius = 0.02, height = 0.05;
        Mesh cylinder = meshOf(cylinderTriangles(radius, height, 32), folder);
        CHECK(cylinder.triangleCount() == 4 * 32);
        const Mesh flat = cylinder;
        smoothNormals(cylinder, 35);
        for (size_t corner = 0; corner < cylinder.vertices.size() / 6; ++corner) {
            const Vec3 p = cornerPosition(cylinder, corner), before = cornerNormal(flat, corner), after = cornerNormal(cylinder, corner);
            if (std::fabs(before.z) > 0.5) {
                CHECK_VEC(after, before, 1e-6);  // a cap: still straight up or straight down
            } else {
                CHECK_VEC(after, normalize({p.x, p.y, 0}), 1e-4);  // the wall: straight out from the axis
            }
        }
    }

    test("smoothNormals: an empty mesh is left empty");
    {
        Mesh nothing;
        smoothNormals(nothing, 35);
        CHECK(nothing.vertices.empty());
    }

    test("outermostPoints: a box gives exactly its eight corners");
    {
        std::vector<Vec3> points = outermostPoints(binary, 160);
        CHECK(points.size() == 8);
        std::set<std::tuple<double, double, double>> found, expected;
        for (const Vec3& p : points) found.insert({p.x, p.y, p.z});
        for (int i = 0; i < 8; ++i) {
            const Vec3 corner = asFloats({i & 1 ? high.x : low.x, i & 2 ? high.y : low.y, i & 4 ? high.z : low.z});
            expected.insert({corner.x, corner.y, corner.z});
        }
        CHECK(found == expected);
        // So in any direction they reach exactly as far as the whole mesh does.
        Random random(2);
        for (int trial = 0; trial < 200; ++trial) {
            const Vec3 way = random.direction();
            CHECK_NEAR(reachOf(points, way), reachOf(allCorners(binary), way), 0);
        }
    }

    test("outermostPoints: every point is a corner of the mesh, and none is given twice");
    {
        const Mesh ball = meshOf(ballTriangles(0.04, 24, 48), folder);
        const std::vector<Vec3> every = allCorners(ball);
        std::set<std::tuple<double, double, double>> corners, seen;
        for (const Vec3& p : every) corners.insert({p.x, p.y, p.z});
        for (int directions : {1, 7, 160, 1000}) {
            const std::vector<Vec3> points = outermostPoints(ball, directions);
            CHECK(!points.empty() && static_cast<int>(points.size()) <= directions);
            seen.clear();
            for (const Vec3& p : points) {
                CHECK(corners.count({p.x, p.y, p.z}) == 1);
                CHECK(seen.insert({p.x, p.y, p.z}).second);
            }
        }
        CHECK(outermostPoints(ball, 0).empty());
        CHECK(outermostPoints(Mesh(), 160).empty());
        // Asking again gives the same answer.
        const std::vector<Vec3> once = outermostPoints(ball, 160), again = outermostPoints(ball, 160);
        CHECK(once.size() == again.size());
        for (size_t i = 0; i < once.size() && i < again.size(); ++i) CHECK_VEC(once[i], again[i], 0);
    }

    test("outermostPoints: on a ball the points reach nearly as far as the ball in every direction");
    {
        const double radius = 0.04;
        const Mesh ball = meshOf(ballTriangles(radius, 24, 48), folder);
        Random random(3);
        // With the 160 directions the simulator asks for, and with many more.
        const std::vector<Vec3> few = outermostPoints(ball, 160), many = outermostPoints(ball, 2000);
        double shortestFew = 1e300, shortestMany = 1e300;
        for (int trial = 0; trial < 2000; ++trial) {
            const Vec3 way = random.direction();
            CHECK(reachOf(few, way) <= radius * (1 + 1e-6));  // never further than the ball itself
            shortestFew = std::min(shortestFew, reachOf(few, way));
            shortestMany = std::min(shortestMany, reachOf(many, way));
        }
        CHECK_MSG(shortestFew >= 0.95 * radius, "160 directions: least reach " + number(shortestFew / radius) + " of the radius");
        CHECK_MSG(shortestMany >= 0.98 * radius, "2000 directions: least reach " + number(shortestMany / radius) + " of the radius");
        CHECK(shortestMany >= shortestFew);
    }

    test("outermostPoints: on the real arm's parts, 160 directions miss the true outline by under a millimetre and a half");
    {
        Robot robot;
        CHECK(loadUrdf(TEST_URDF, robot, error));
        std::set<std::string> files;
        for (const Link& link : robot.links) {
            for (const Visual& visual : link.visuals) files.insert(visual.meshPath);
        }
        Random random(4);
        double worst = 0;
        std::string worstFile;
        for (const std::string& file : files) {
            Mesh mesh;
            if (!loadStl(file, mesh, error)) continue;
            const std::vector<Vec3> points = outermostPoints(mesh, 160), every = allCorners(mesh);
            CHECK(points.size() <= 160 && points.size() >= 8);
            for (int trial = 0; trial < 60; ++trial) {
                const Vec3 way = random.direction();
                const double shortfall = reachOf(every, way) - reachOf(points, way);
                CHECK(shortfall >= 0);
                if (shortfall > worst) worst = shortfall, worstFile = file;
            }
        }
        // This is how far a part could sink into the table before the table check noticed.
        CHECK_MSG(worst < 0.0015, "worst shortfall " + number(worst * 1000) + " mm, in " + worstFile);
    }
}

// ---------------------------------------------------------------- urdf.cpp

const char* const kStreamJoints[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};

int linkNamed(const Robot& robot, const std::string& name) {
    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (robot.links[i].name == name) return static_cast<int>(i);
    }
    return -1;
}

// True if every joint's parent link is the root or the child of an earlier joint, and every other link is the child of just one joint.
bool parentsComeFirst(const Robot& robot) {
    std::vector<int> placed(robot.links.size(), 0);
    if (robot.root < 0) return false;
    placed[robot.root] = 1;
    for (const Joint& joint : robot.joints) {
        if (!placed[joint.parent] || placed[joint.child]) return false;
        placed[joint.child] = 1;
    }
    return std::count(placed.begin(), placed.end(), 1) == static_cast<long>(robot.links.size());
}

const char* const kTestUrdf = R"(<?xml version="1.0"?>
<robot name="testbot">
  <material name="blue"><color rgba="0.1 0.2 0.9 1"/></material>
  <link name="base">
    <visual>
      <origin xyz="0 0 0.5" rpy="0 0 0"/>
      <geometry><mesh filename="meshes/part.stl" scale="2 3 4"/></geometry>
      <material name="blue"/>
    </visual>
    <visual><geometry><box size="1 1 1"/></geometry></visual>
    <visual>
      <geometry><mesh filename="/somewhere/else/other.stl"/></geometry>
      <material name="red"><color rgba="1 0 0 1"/></material>
    </visual>
  </link>
  <link name="arm"/>
  <link name="slider"/>
  <link name="tool"/>
  <link name="wheel"/>
  <!-- Listed from the tip inwards, to check that the loader puts them in order. -->
  <joint name="tool_mount" type="fixed">
    <parent link="slider"/><child link="tool"/><origin xyz="0 0 0.1"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="arm"/><child link="slider"/><origin xyz="1 0 0"/><axis xyz="0 0 2"/><limit lower="-0.05" upper="0.25"/>
  </joint>
  <joint name="spin" type="continuous">
    <parent link="base"/><child link="wheel"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="swing" type="revolute">
    <parent link="base"/><child link="arm"/><origin xyz="0 0 1" rpy="0 0 1.5707963267948966"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="2"/>
  </joint>
</robot>
)";

void testUrdf(const std::string& folder) {
    std::string error;

    test("urdf: the real arm's description loads");
    Robot robot;
    CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
    CHECK(robot.name == "so101_new_calib");
    CHECK(robot.links.size() == 8);
    CHECK(robot.joints.size() == 7);
    for (const char* name : {"base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link",
                             "gripper_frame_link", "moving_jaw_so101_v1_link"}) {
        CHECK_MSG(linkNamed(robot, name) >= 0, std::string("no link named ") + name);
    }
    CHECK(robot.root == linkNamed(robot, "base_link"));
    CHECK(parentsComeFirst(robot));

    test("urdf: the six joints the streamer sends are there, with the file's limits");
    {
        const double limits[6][2] = {{-1.91986, 1.91986}, {-1.74533, 1.74533}, {-1.69, 1.69},
                                     {-1.65806, 1.65806}, {-2.74385, 2.84121}, {-0.174533, 1.74533}};
        const char* const parents[6] = {"base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link"};
        const char* const children[6] = {"shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link",
                                         "moving_jaw_so101_v1_link"};
        for (int k = 0; k < 6; ++k) {
            const int index = robot.findJoint(kStreamJoints[k]);
            CHECK_MSG(index >= 0, std::string("no joint named ") + kStreamJoints[k]);
            if (index < 0) continue;
            const Joint& joint = robot.joints[index];
            CHECK(joint.type == JointType::Revolute);
            CHECK_NEAR(joint.lower, limits[k][0], 1e-9);
            CHECK_NEAR(joint.upper, limits[k][1], 1e-9);
            CHECK_VEC(joint.axis, Vec3({0, 0, 1}), 0);
            CHECK(robot.links[joint.parent].name == parents[k]);
            CHECK(robot.links[joint.child].name == children[k]);
            CHECK(isRigid(joint.origin));
        }
        const int frame = robot.findJoint("gripper_frame_joint");
        CHECK(frame >= 0 && robot.joints[frame].type == JointType::Fixed);
        CHECK(frame >= 0 && robot.links[robot.joints[frame].child].name == "gripper_frame_link");
        CHECK(robot.findJoint("no_such_joint") == -1);
        CHECK(robot.findJoint("") == -1);
        CHECK(robot.findJoint("Shoulder_Pan") == -1);  // names are matched exactly
    }

    test("urdf: the real arm's meshes, colours and materials");
    {
        size_t visuals = 0;
        std::set<std::string> files, materials;
        for (const Link& link : robot.links) {
            for (const Visual& visual : link.visuals) {
                ++visuals;
                files.insert(visual.meshPath);
                materials.insert(visual.material);
                CHECK_MSG(std::filesystem::exists(visual.meshPath), visual.meshPath + " is not on disk");
                CHECK(visual.meshPath[0] == '/');  // made absolute from the URDF's own folder
                CHECK(visual.color.x >= 0 && visual.color.x <= 1 && visual.color.y >= 0 && visual.color.y <= 1 &&
                      visual.color.z >= 0 && visual.color.z <= 1);
                // Black servos, off-white printed parts.
                if (visual.material == "sts3215") CHECK_VEC(visual.color, Vec3({0.10, 0.10, 0.10}), 1e-9);
                if (visual.material == "3d_printed") CHECK_VEC(visual.color, Vec3({0.90, 0.90, 0.88}), 1e-9);
            }
        }
        CHECK(visuals == 17);
        CHECK(files.size() == 13);
        CHECK(materials == std::set<std::string>({"3d_printed", "3d_printed_white", "sts3215"}));
        CHECK(robot.links[linkNamed(robot, "gripper_frame_link")].visuals.empty());  // a marker, with nothing to draw
        CHECK(!robot.links[robot.root].visuals.empty());
    }

    test("urdf: a small description written here, with every kind of joint");
    {
        const std::string path = folder + "/testbot.urdf";
        writeFile(path, kTestUrdf);
        Robot bot;
        CHECK_MSG(loadUrdf(path, bot, error), error);
        CHECK(bot.name == "testbot");
        CHECK(bot.links.size() == 5 && bot.joints.size() == 4);
        CHECK(bot.root == linkNamed(bot, "base"));
        CHECK(parentsComeFirst(bot));
        // Outwards from the root, joints with the same parent in the order the file has them.
        const char* const order[4] = {"spin", "swing", "slide", "tool_mount"};
        for (int i = 0; i < 4 && i < static_cast<int>(bot.joints.size()); ++i) CHECK_MSG(bot.joints[i].name == order[i], bot.joints[i].name);

        const Joint& swing = bot.joints[bot.findJoint("swing")];
        CHECK(swing.type == JointType::Revolute);
        CHECK_NEAR(swing.lower, -1, 0);
        CHECK_NEAR(swing.upper, 2, 0);
        CHECK(bot.links[swing.parent].name == "base" && bot.links[swing.child].name == "arm");
        CHECK_VEC(transformPoint(swing.origin, {1, 0, 0}), Vec3({0, 1, 1}), 1e-12);  // moved up one, turned a quarter about Z

        const Joint& spin = bot.joints[bot.findJoint("spin")];
        CHECK(spin.type == JointType::Revolute);  // "continuous" is a revolute joint without limits
        CHECK(spin.lower == 0 && spin.upper == 0);
        CHECK_VEC(spin.axis, Vec3({0, 1, 0}), 0);
        CHECK_NEAR(apart(spin.origin, Mat4()), 0, 0);  // no <origin>: none

        const Joint& slide = bot.joints[bot.findJoint("slide")];
        CHECK(slide.type == JointType::Prismatic);
        CHECK_VEC(slide.axis, Vec3({0, 0, 2}), 0);  // kept as written; kinematics makes it length 1
        CHECK_NEAR(slide.lower, -0.05, 0);
        CHECK_NEAR(slide.upper, 0.25, 0);

        const Joint& mount = bot.joints[bot.findJoint("tool_mount")];
        CHECK(mount.type == JointType::Fixed);
        CHECK_VEC(mount.axis, Vec3({1, 0, 0}), 0);  // no <axis>: the URDF default
        CHECK_VEC(positionOf(mount.origin), Vec3({0, 0, 0.1}), 0);

        const Link& base = bot.links[bot.root];
        CHECK(base.visuals.size() == 2);  // the box is not a mesh, so it is not drawn
        if (base.visuals.size() == 2) {
            CHECK(base.visuals[0].meshPath == folder + "/meshes/part.stl");  // relative to the URDF's folder
            CHECK(base.visuals[0].material == "blue");
            CHECK_VEC(base.visuals[0].color, Vec3({0.1, 0.2, 0.9}), 0);  // looked up among the materials at the top
            CHECK_VEC(transformPoint(base.visuals[0].origin, {1, 1, 1}), Vec3({2, 3, 4.5}), 1e-12);  // scaled, then moved
            CHECK(base.visuals[1].meshPath == "/somewhere/else/other.stl");  // an absolute name is kept
            CHECK(base.visuals[1].material == "red");
            CHECK_VEC(base.visuals[1].color, Vec3({1, 0, 0}), 0);  // its own colour, given on the spot
            CHECK_NEAR(apart(base.visuals[1].origin, Mat4()), 0, 0);
        }
        CHECK(bot.links[linkNamed(bot, "arm")].visuals.empty());
    }

    test("urdf: loading replaces what the robot held before");
    {
        Robot bot = robot;
        CHECK(loadUrdf(folder + "/testbot.urdf", bot, error));
        CHECK(bot.links.size() == 5 && bot.joints.size() == 4 && bot.name == "testbot");
    }

    test("urdf: descriptions that cannot be used are refused, with a reason");
    {
        auto refused = [&](const std::string& name, const std::string& contents, const std::string& mentions, bool write = true) {
            const std::string path = folder + "/" + name;
            if (write) writeFile(path, contents);
            Robot bot;
            std::string why;
            const bool loaded = loadUrdf(path, bot, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(why.find(mentions) != std::string::npos, name + ": the reason \"" + why + "\" does not mention \"" + mentions + "\"");
        };
        const std::string links = "<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>";
        auto joint = [](const std::string& name, const std::string& type, const std::string& parent, const std::string& child) {
            return "<joint name=\"" + name + "\" type=\"" + type + "\"><parent link=\"" + parent + "\"/><child link=\"" + child + "\"/></joint>";
        };
        refused("missing.urdf", "", "missing.urdf", false);
        refused("not-xml.urdf", "<robot name=\"broken\"><link name=\"a\">", "not-xml.urdf");
        refused("empty.urdf", "", "empty.urdf");
        refused("no-robot.urdf", "<machine><link name=\"a\"/></machine>", "<robot>");
        refused("no-links.urdf", "<robot name=\"r\"></robot>", "no links");
        refused("unnamed-link.urdf", "<robot><link/></robot>", "no name");
        refused("twin-links.urdf", "<robot><link name=\"a\"/><link name=\"a\"/></robot>", "'a'");
        refused("odd-joint.urdf", "<robot>" + links + joint("j", "floating", "a", "b") + "</robot>", "floating");
        refused("no-type.urdf", "<robot>" + links + "<joint name=\"j\"><parent link=\"a\"/><child link=\"b\"/></joint></robot>", "unsupported type");
        refused("unknown-link.urdf", "<robot>" + links + joint("j", "fixed", "a", "nowhere") + "</robot>", "'j'");
        refused("no-child.urdf", "<robot>" + links + "<joint name=\"j\" type=\"fixed\"><parent link=\"a\"/></joint></robot>", "'j'");
        refused("two-parents.urdf", "<robot>" + links + joint("j1", "fixed", "a", "c") + joint("j2", "fixed", "b", "c") + "</robot>",
                "child of two joints");
        refused("two-roots.urdf", "<robot>" + links + joint("j1", "fixed", "a", "b") + "</robot>", "both roots");
        refused("loop.urdf", "<robot>" + links + joint("j1", "fixed", "a", "b") + joint("j2", "fixed", "b", "c") + joint("j3", "fixed", "c", "a") +
                                 "</robot>", "loop");
        refused("island.urdf", "<robot>" + links + "<link name=\"d\"/>" + joint("j1", "fixed", "a", "b") + joint("j2", "fixed", "c", "d") +
                                   joint("j3", "fixed", "d", "c") + "</robot>", "not connected");
    }

    test("urdf: one link and no joints is a robot");
    {
        writeFile(folder + "/lump.urdf", "<robot name=\"lump\"><link name=\"only\"/></robot>");
        Robot bot;
        CHECK_MSG(loadUrdf(folder + "/lump.urdf", bot, error), error);
        CHECK(bot.links.size() == 1 && bot.joints.empty() && bot.root == 0);
        const std::vector<Mat4> world = forwardKinematics(bot, {});
        CHECK(world.size() == 1 && apart(world[0], Mat4()) == 0);
    }
}

// ---------------------------------------------------------------- kinematics.cpp

void testKinematics(const std::string& folder) {
    std::string error;

    test("kinematics: a two-link arm in a plane matches the textbook formula");
    {
        const double first = 0.3, second = 0.2;
        writeFile(folder + "/planar.urdf",
                  "<robot name=\"planar\"><link name=\"base\"/><link name=\"upper\"/><link name=\"fore\"/><link name=\"tip\"/>"
                  "<joint name=\"shoulder\" type=\"revolute\"><parent link=\"base\"/><child link=\"upper\"/><axis xyz=\"0 0 1\"/></joint>"
                  "<joint name=\"elbow\" type=\"revolute\"><parent link=\"upper\"/><child link=\"fore\"/><origin xyz=\"0.3 0 0\"/>"
                  "<axis xyz=\"0 0 1\"/></joint>"
                  "<joint name=\"end\" type=\"fixed\"><parent link=\"fore\"/><child link=\"tip\"/><origin xyz=\"0.2 0 0\"/></joint></robot>");
        Robot planar;
        CHECK_MSG(loadUrdf(folder + "/planar.urdf", planar, error), error);
        const int shoulder = planar.findJoint("shoulder"), elbow = planar.findJoint("elbow"), tip = linkNamed(planar, "tip");
        const int fore = linkNamed(planar, "fore");
        Random random(5);
        for (int trial = 0; trial < 200; ++trial) {
            // A few angles everyone can check by hand, then any.
            const double known[5][2] = {{0, 0}, {kPi / 2, 0}, {0, kPi / 2}, {kPi / 2, -kPi / 2}, {kPi, kPi}};
            const double a = trial < 5 ? known[trial][0] : random.between(-4, 4), b = trial < 5 ? known[trial][1] : random.between(-4, 4);
            std::vector<double> values(planar.joints.size(), 0.0);
            values[shoulder] = a, values[elbow] = b;
            const std::vector<Mat4> world = forwardKinematics(planar, values);
            CHECK(world.size() == planar.links.size());
            CHECK_VEC(positionOf(world[tip]), Vec3({first * std::cos(a) + second * std::cos(a + b), first * std::sin(a) + second * std::sin(a + b), 0}),
                      1e-12);
            CHECK_VEC(positionOf(world[fore]), Vec3({first * std::cos(a), first * std::sin(a), 0}), 1e-12);
            CHECK_VEC(turned(world[tip], {1, 0, 0}), Vec3({std::cos(a + b), std::sin(a + b), 0}), 1e-12);  // the forearm points along both angles added
            CHECK_NEAR(apart(world[planar.root], Mat4()), 0, 0);  // the base never moves
            for (const Mat4& placed : world) CHECK(isRigid(placed));
        }
        std::vector<double> values(planar.joints.size(), 0.0);
        CHECK_VEC(positionOf(forwardKinematics(planar, values)[tip]), Vec3({0.5, 0, 0}), 1e-15);  // stretched straight out
        values[elbow] = kPi;
        CHECK_VEC(positionOf(forwardKinematics(planar, values)[tip]), Vec3({0.1, 0, 0}), 1e-12);  // folded back on itself
    }

    test("kinematics: a sliding joint moves along its axis, and a fixed one ignores its number");
    {
        writeFile(folder + "/testbot.urdf", kTestUrdf);
        Robot bot;
        CHECK_MSG(loadUrdf(folder + "/testbot.urdf", bot, error), error);
        const int swing = bot.findJoint("swing"), slide = bot.findJoint("slide"), mount = bot.findJoint("tool_mount"), spin = bot.findJoint("spin");
        const int tool = linkNamed(bot, "tool"), wheel = linkNamed(bot, "wheel");
        std::vector<double> values(bot.joints.size(), 0.0);
        // At rest: up one, a quarter turn, out one along the turned X, up a tenth.
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), Vec3({0, 1, 1.1}), 1e-12);
        values[slide] = 0.2;  // its axis is written with length 2; it still moves 0.2, not 0.4
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), Vec3({0, 1, 1.3}), 1e-12);
        values[swing] = 0.5;
        const Vec3 expected{std::cos(kPi / 2 + 0.5), std::sin(kPi / 2 + 0.5), 1.3};
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        values[mount] = 5;  // a fixed joint has no number that matters
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        values[spin] = 1.1;  // another branch of the tree: the tool does not care
        CHECK_VEC(positionOf(forwardKinematics(bot, values)[tool]), expected, 1e-12);
        CHECK_VEC(turned(forwardKinematics(bot, values)[wheel], {1, 0, 0}), Vec3({std::cos(1.1), 0, -std::sin(1.1)}), 1e-12);
        values[slide] = -0.05;
        CHECK_NEAR(positionOf(forwardKinematics(bot, values)[tool]).z, 1.05, 1e-12);
    }

    test("kinematics: the real arm, joint by joint");
    {
        Robot robot;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        const int tip = linkNamed(robot, "gripper_frame_link");
        std::vector<double> rest(robot.joints.size(), 0.0);
        const std::vector<Mat4> atZero = forwardKinematics(robot, rest);
        CHECK(atZero.size() == robot.links.size());
        CHECK_NEAR(apart(atZero[robot.root], Mat4()), 0, 0);
        // An arm that fits on a desk: at zero the gripper is between 10 and 50 cm from the base.
        CHECK(length(positionOf(atZero[tip])) > 0.10 && length(positionOf(atZero[tip])) < 0.50);

        Random random(6);
        for (int trial = 0; trial < 100; ++trial) {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (size_t i = 0; i < values.size(); ++i) values[i] = random.between(robot.joints[i].lower, robot.joints[i].upper);
            const std::vector<Mat4> world = forwardKinematics(robot, values);
            for (const Mat4& placed : world) CHECK(isRigid(placed));
            CHECK_NEAR(apart(world[robot.root], Mat4()), 0, 0);

            // Turning one joint swings everything beyond it about that joint's axis and leaves the rest alone.
            for (int k = 0; k < 6; ++k) {
                const int index = robot.findJoint(kStreamJoints[k]);
                const Joint& joint = robot.joints[index];
                const double turn = random.between(-1, 1);
                std::vector<double> turnedValues = values;
                turnedValues[index] += turn;
                const std::vector<Mat4> after = forwardKinematics(robot, turnedValues);
                const Vec3 axis = normalize(turned(world[joint.child], joint.axis)), through = positionOf(world[joint.child]);
                const Mat4 swing = translation(through) * rotationAboutAxis(axis, turn) * translation(through * -1);
                CHECK_NEAR(apart(after[joint.child], swing * world[joint.child]), 0, 1e-12);
                CHECK_NEAR(apart(after[joint.parent], world[joint.parent]), 0, 0);
                if (k < 5) {  // the gripper's tip hangs off the first five joints, not off the jaw
                    CHECK_VEC(positionOf(after[tip]), transformPoint(swing, positionOf(world[tip])), 1e-12);
                } else {
                    CHECK_VEC(positionOf(after[tip]), positionOf(world[tip]), 0);
                }
            }
        }
    }

    test("kinematics: a quarter turn of the shoulder pan carries the gripper a quarter of the way round, at the same height and distance");
    {
        Robot robot;
        CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
        const int tip = linkNamed(robot, "gripper_frame_link"), pan = robot.findJoint("shoulder_pan");
        Random random(7);
        for (int trial = 0; trial < 50; ++trial) {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (int k = 1; k < 5; ++k) {
                const Joint& joint = robot.joints[robot.findJoint(kStreamJoints[k])];
                values[robot.findJoint(kStreamJoints[k])] = random.between(joint.lower, joint.upper);
            }
            const std::vector<Mat4> before = forwardKinematics(robot, values);
            values[pan] = kPi / 2;
            const std::vector<Mat4> after = forwardKinematics(robot, values);
            const Joint& joint = robot.joints[pan];
            const Vec3 axis = normalize(turned(before[joint.child], joint.axis)), through = positionOf(before[joint.child]);
            const Vec3 was = positionOf(before[tip]) - through, is = positionOf(after[tip]) - through;
            CHECK_NEAR(dot(is, axis), dot(was, axis), 1e-12);  // same height along the axis
            const Vec3 wasOut = was - axis * dot(was, axis), isOut = is - axis * dot(is, axis);
            CHECK_NEAR(length(isOut), length(wasOut), 1e-12);  // same distance from it
            CHECK_NEAR(dot(isOut, wasOut), 0, 1e-12);          // a quarter turn round
            CHECK_VEC(isOut, cross(axis, wasOut), 1e-12);      // the right-handed way
        }
    }
}

// ---------------------------------------------------------------- ik.cpp

struct Arm {
    Robot robot;
    std::vector<IkJoint> chain;  // shoulder pan, shoulder lift, elbow flex, wrist flex, with the URDF's limits
    int tip = -1;

    Vec3 tipOf(const std::vector<double>& values) const { return positionOf(forwardKinematics(robot, values)[tip]); }
    bool insideLimits(const std::vector<double>& values) const {
        for (const IkJoint& j : chain) {
            if (values[j.joint] < j.lower - 1e-12 || values[j.joint] > j.upper + 1e-12) return false;
        }
        return true;
    }
    // A pose somewhere in the given part of every joint's travel; 0 to 1 is all of it.
    std::vector<double> pose(Random& random, double from = 0, double to = 1) const {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (const IkJoint& j : chain) values[j.joint] = j.lower + random.between(from, to) * (j.upper - j.lower);
        return values;
    }
};

void testIk() {
    Arm arm;
    std::string error;
    test("ik: setting up on the real arm");
    CHECK_MSG(loadUrdf(TEST_URDF, arm.robot, error), error);
    arm.tip = linkNamed(arm.robot, "gripper_frame_link");
    CHECK(arm.tip >= 0);
    for (int k = 0; k < 4; ++k) {
        const int index = arm.robot.findJoint(kStreamJoints[k]);
        arm.chain.push_back({index, arm.robot.joints[index].lower, arm.robot.joints[index].upper});
    }
    const Robot& robot = arm.robot;
    const std::vector<IkJoint>& chain = arm.chain;
    const int roll = robot.findJoint("wrist_roll"), jaw = robot.findJoint("gripper");

    test("ik: a target the gripper is already on is left alone");
    {
        Random random(10);
        for (int trial = 0; trial < 50; ++trial) {
            const std::vector<double> start = arm.pose(random);
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, arm.tipOf(start));
            CHECK_NEAR(miss, 0, 1e-12);
            CHECK(values == start);
        }
    }

    test("ik: no steps allowed means nothing changes, and the distance still comes back");
    {
        Random random(11);
        for (int trial = 0; trial < 50; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, target, 0);
            CHECK(values == start);
            CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
        }
    }

    test("ik: reaches a nearby target to within a millimetre");
    {
        // The dragging case: the target is where the gripper would be with every joint up to 0.15 radians from where it is.
        Random random(12);
        int reached = 0;
        const int trials = 400;
        double worst = 0;
        for (int trial = 0; trial < trials; ++trial) {
            std::vector<double> start = arm.pose(random, 0.15, 0.85);
            start[roll] = 0.4, start[jaw] = 0.7;  // not the solver's to turn; the roll moves the tip a little, so it is set before the target is made
            std::vector<double> there = start;
            for (const IkJoint& j : chain) there[j.joint] = std::min(std::max(there[j.joint] + random.between(-0.15, 0.15), j.lower), j.upper);
            const Vec3 target = arm.tipOf(there);
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, chain, arm.tip, target, 100);
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);  // it reports the distance that is really left
            CHECK(arm.insideLimits(values));
            CHECK(values[roll] == 0.4 && values[jaw] == 0.7);  // joints it was not given are not touched
            if (miss < 1e-3) ++reached;
            worst = std::max(worst, miss);
        }
        CHECK_MSG(reached == trials, std::to_string(reached) + " of " + std::to_string(trials) + " reached; worst miss " + number(worst * 1000) + " mm");
    }

    test("ik: follows a moving target a few steps at a time, as a drag does");
    {
        // The target goes along the path the gripper takes while the joints move steadily from one pose to another,
        // both well inside the limits, and the solver gets twelve steps for each small move.
        Random random(13);
        int followed = 0;
        const int trials = 100;
        for (int trial = 0; trial < trials; ++trial) {
            const std::vector<double> from = arm.pose(random, 0.2, 0.8), to = arm.pose(random, 0.2, 0.8);
            std::vector<double> values = from, along = from;
            double worst = 0;
            for (int step = 1; step <= 300; ++step) {
                for (const IkJoint& j : chain) along[j.joint] = from[j.joint] + (to[j.joint] - from[j.joint]) * step / 300;
                worst = std::max(worst, solveIk(robot, values, chain, arm.tip, arm.tipOf(along), 12));
                CHECK(arm.insideLimits(values));
            }
            if (worst < 1e-3) ++followed;
        }
        CHECK_MSG(followed >= 95, std::to_string(followed) + " of " + std::to_string(trials) + " stayed within 1 mm all the way");
    }

    test("ik: a target far out of reach makes the arm stretch towards it, inside its limits");
    {
        Random random(14);
        for (int trial = 0; trial < 60; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = random.direction() * random.between(1.5, 4);  // metres away: several arm's lengths
            std::vector<double> values = start;
            const double before = length(target - arm.tipOf(start));
            const double miss = solveIk(robot, values, chain, arm.tip, target, 300);
            CHECK(std::isfinite(miss) && miss > 1.0);
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            CHECK(miss <= before + 1e-9);  // never further away than it started
            CHECK(arm.insideLimits(values));
            for (double value : values) CHECK(std::isfinite(value));
        }
        // Straight ahead and level, well within the pan's travel: the arm ends up reaching most of its length that way.
        std::vector<double> values(robot.joints.size(), 0.0);
        const Vec3 target{3, 0, 0.1};
        const double miss = solveIk(robot, values, chain, arm.tip, target, 400);
        const Vec3 tip = arm.tipOf(values);
        CHECK_MSG(tip.x > 0.30, "the gripper only got to x = " + number(tip.x));
        CHECK_NEAR(miss, length(target - tip), 1e-12);
    }

    test("ik: joint limits are kept even when the answer lies beyond them");
    {
        // Squeeze every joint into a narrow band round where it is, then ask for somewhere else.
        Random random(15);
        for (int trial = 0; trial < 100; ++trial) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            std::vector<IkJoint> narrow = chain;
            for (IkJoint& j : narrow) j.lower = start[j.joint] - 0.05, j.upper = start[j.joint] + 0.05;
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> values = start;
            const double miss = solveIk(robot, values, narrow, arm.tip, target, 200);
            for (const IkJoint& j : narrow) CHECK(values[j.joint] >= j.lower - 1e-12 && values[j.joint] <= j.upper + 1e-12);
            // ik.h: the solver "only ever improves on the shape it starts in". So it must not end further off than it began.
            const double before = length(target - arm.tipOf(start));
            std::string detail = "trial " + std::to_string(trial) + ": began " + number(before * 1000) + " mm from the target, ended " +
                                 number(miss * 1000) + " mm from it; start";
            for (const IkJoint& j : narrow) detail += " " + number(start[j.joint]);
            detail += "; limits each +-0.05 of that; target " + words(target);
            CHECK_MSG(miss <= before + 1e-9, detail);
        }
    }

    test("ik: with no joints to turn it changes nothing");
    {
        Random random(16);
        const std::vector<double> start = arm.pose(random);
        std::vector<double> values = start;
        const Vec3 target{0.2, 0.1, 0.1};
        const double miss = solveIk(robot, values, {}, arm.tip, target, 50);
        CHECK(values == start);
        CHECK_NEAR(miss, length(target - arm.tipOf(start)), 1e-12);
    }

    test("ik: the same question always gets the same answer");
    {
        Random random(17);
        for (int trial = 0; trial < 30; ++trial) {
            const std::vector<double> start = arm.pose(random);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> once = start, again = start, checked = start;
            const double first = solveIk(robot, once, chain, arm.tip, target, 60);
            const double second = solveIk(robot, again, chain, arm.tip, target, 60);
            CHECK(once == again && first == second);
            // A depth that is never positive forbids nothing, so it changes nothing.
            const double third = solveIk(robot, checked, chain, arm.tip, target, 60, [](const std::vector<double>&) { return -1.0; });
            CHECK(checked == once && third == first);
        }
    }

    // A floor for the gripper's tip: `depth` is how far below `height` the tip is.
    auto floorAt = [&](double height) { return [&arm, height](const std::vector<double>& values) { return height - arm.tipOf(values).z; }; };

    test("ik: with a depth to respect, no step takes an arm that is clear into the solid");
    {
        Random random(18);
        int tried = 0, gotLower = 0;
        while (tried < 40) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            const Vec3 tip = arm.tipOf(start);
            const double height = tip.z - 0.04;  // the floor is 4 cm under the gripper
            const IkDepth depth = floorAt(height);
            const Vec3 target = tip + Vec3{random.between(-0.05, 0.05), random.between(-0.05, 0.05), -0.14};  // 10 cm under the floor
            ++tried;
            std::vector<double> values = start;
            // One step at a time, so that every step is looked at, not just the last.
            for (int step = 0; step < 150; ++step) {
                solveIk(robot, values, chain, arm.tip, target, 1, depth);
                CHECK_MSG(depth(values) <= 1e-12, "step " + std::to_string(step) + " left the tip " + number(depth(values) * 1000) + " mm under the floor");
                CHECK(arm.insideLimits(values));
            }
            if (arm.tipOf(values).z < tip.z - 0.02) ++gotLower;
            // Without the floor the same steps do go through it, so the floor is what stopped them.
            std::vector<double> free = start;
            solveIk(robot, free, chain, arm.tip, target, 150);
            CHECK(height - arm.tipOf(free).z > 0.02);
        }
        CHECK_MSG(gotLower >= 30, "the gripper went down towards the floor in only " + std::to_string(gotLower) + " of 40");
    }

    test("ik: an arm that starts inside the solid may come out, and never goes deeper");
    {
        Random random(19);
        int cameOut = 0;
        for (int trial = 0; trial < 40; ++trial) {
            const std::vector<double> start = arm.pose(random, 0.2, 0.8);
            const Vec3 tip = arm.tipOf(start);
            const IkDepth depth = floorAt(tip.z + 0.03);  // the gripper starts 3 cm under the floor
            // Asked to go up: every step leaves it no deeper than the one before.
            std::vector<double> values = start;
            double deepest = depth(values);
            for (int step = 0; step < 150; ++step) {
                solveIk(robot, values, chain, arm.tip, tip + Vec3{0, 0, 0.08}, 1, depth);
                CHECK(depth(values) <= deepest + 1e-12);
                deepest = std::min(deepest, std::max(depth(values), 0.0));
            }
            if (depth(values) <= 0) ++cameOut;
            // Asked to go further down: it does not.
            values = start;
            for (int step = 0; step < 30; ++step) {
                solveIk(robot, values, chain, arm.tip, tip + Vec3{0, 0, -0.1}, 1, depth);
                CHECK(depth(values) <= depth(start) + 1e-12);
            }
        }
        CHECK_MSG(cameOut >= 30, "came out in only " + std::to_string(cameOut) + " of 40");
    }

    test("ik: solveIkAnywhere reaches targets the plain solver cannot get to from where it starts");
    {
        Random random(20);
        int hard = 0, rescued = 0;
        for (int trial = 0; trial < 3000 && hard < 60; ++trial) {
            std::vector<double> there = arm.pose(random), start = arm.pose(random);
            there[roll] = start[roll] = -0.3, there[jaw] = start[jaw] = 0.2;  // not the solver's to turn
            const Vec3 target = arm.tipOf(there);  // somewhere the gripper can certainly be
            std::vector<double> plain = start;
            const double plainMiss = solveIk(robot, plain, chain, arm.tip, target, 300);
            std::vector<double> values = start;
            const double miss = solveIkAnywhere(robot, values, chain, arm.tip, target);
            CHECK(miss <= plainMiss + 1e-12);  // never worse than the plain solver, which is its first try
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            CHECK(arm.insideLimits(values));
            CHECK(values[roll] == -0.3 && values[jaw] == 0.2);
            if (plainMiss < 5e-3) continue;
            ++hard;  // the plain solver ended more than 5 mm away
            if (miss < 1e-3) ++rescued;
        }
        CHECK_MSG(hard == 60, "found only " + std::to_string(hard) + " cases the plain solver misses");
        CHECK_MSG(rescued >= 57, std::to_string(rescued) + " of " + std::to_string(hard) + " reached with other starting shapes");
    }

    test("ik: solveIkAnywhere is left alone by a target it is already on, and repeats itself");
    {
        Random random(21);
        for (int trial = 0; trial < 20; ++trial) {
            const std::vector<double> start = arm.pose(random);
            std::vector<double> values = start;
            CHECK_NEAR(solveIkAnywhere(robot, values, chain, arm.tip, arm.tipOf(start)), 0, 1e-12);
            CHECK(values == start);
            const Vec3 target = arm.tipOf(arm.pose(random));
            std::vector<double> once = start, again = start;
            const double first = solveIkAnywhere(robot, once, chain, arm.tip, target), second = solveIkAnywhere(robot, again, chain, arm.tip, target);
            CHECK(once == again && first == second);
        }
    }

    test("ik: solveIkAnywhere, given a depth and an arm that starts clear, never answers with a shape inside the solid");
    {
        Random random(22);
        int tried = 0;
        while (tried < 40) {
            const std::vector<double> start = arm.pose(random);
            const double height = arm.tipOf(start).z - random.between(0.01, 0.1);
            const IkDepth depth = floorAt(height);
            const Vec3 target = arm.tipOf(arm.pose(random));
            ++tried;
            std::vector<double> values = start;
            const double miss = solveIkAnywhere(robot, values, chain, arm.tip, target, 16, depth);
            CHECK_MSG(depth(values) <= 1e-12, "answered with the tip " + number(depth(values) * 1000) + " mm under the floor");
            CHECK(arm.insideLimits(values));
            CHECK_NEAR(miss, length(target - arm.tipOf(values)), 1e-12);
            if (target.z < height) CHECK(miss >= height - target.z - 1e-9);  // a target under the floor cannot be reached
        }
    }
}

// ---------------------------------------------------------------- selfcollision.cpp

std::vector<Vec3> cornersOf(const std::vector<Triangle>& triangles) {
    std::vector<Vec3> corners;
    for (const Triangle& t : triangles) corners.insert(corners.end(), t.begin(), t.end());
    return corners;
}

// How far a point is from the surface of a box: negative inside it.
double boxDistance(Vec3 p, Vec3 low, Vec3 high) {
    const Vec3 middle = (low + high) * 0.5, half = (high - low) * 0.5;
    const Vec3 q{std::fabs(p.x - middle.x) - half.x, std::fabs(p.y - middle.y) - half.y, std::fabs(p.z - middle.z) - half.z};
    const Vec3 outside{std::max(q.x, 0.0), std::max(q.y, 0.0), std::max(q.z, 0.0)};
    return length(outside) + std::min(std::max({q.x, q.y, q.z}), 0.0);
}

void testSelfCollision(const std::string& folder) {
    std::string error;
    const double cell = 0.001;

    test("surfacePoints: a small triangle gives its corners, a large one points all over it");
    {
        const Triangle small{{Vec3{0, 0, 0}, Vec3{0.001, 0, 0}, Vec3{0, 0.001, 0}}};
        std::vector<Vec3> points = surfacePoints(cornersOf({small}), 0.002);
        CHECK(points.size() == 3);
        for (const Vec3& corner : small) {
            CHECK(std::count_if(points.begin(), points.end(), [&](const Vec3& p) { return length(p - corner) == 0; }) == 1);
        }

        const Triangle large{{Vec3{0.01, 0.02, 0.03}, Vec3{0.09, 0.03, 0.01}, Vec3{0.02, 0.08, 0.06}}};
        const double spacing = 0.004;
        points = surfacePoints(cornersOf({large}), spacing);
        const Vec3 a = large[0], ab = large[1] - large[0], ac = large[2] - large[0], normal = normalize(cross(ab, ac));
        for (const Vec3& p : points) {
            CHECK(std::fabs(dot(p - a, normal)) < 1e-12);  // in the triangle's plane
            // ... and inside its three sides: p = a + u ab + v ac, with u, v and 1 - u - v from 0 to 1.
            const double u = dot(cross(p - a, ac), normal) / dot(cross(ab, ac), normal), v = dot(cross(ab, p - a), normal) / dot(cross(ab, ac), normal);
            CHECK(u > -1e-9 && v > -1e-9 && u + v < 1 + 1e-9);
        }
        // Nowhere on it is further from a point than the spacing.
        Random random(30);
        double furthest = 0;
        for (int trial = 0; trial < 2000; ++trial) {
            double u = random.next(), v = random.next();
            if (u + v > 1) u = 1 - u, v = 1 - v;
            const Vec3 somewhere = a + ab * u + ac * v;
            double nearest = 1e300;
            for (const Vec3& p : points) nearest = std::min(nearest, length(p - somewhere));
            furthest = std::max(furthest, nearest);
        }
        CHECK_MSG(furthest <= spacing, "a place " + number(furthest * 1000) + " mm from any point");
        // Both triangles of a mesh are done, each on its own.
        CHECK(surfacePoints(cornersOf({small, large}), spacing).size() == 3 + points.size());
        CHECK(surfacePoints({}, spacing).empty());
        CHECK(surfacePoints(cornersOf({large}), 0).empty());
    }

    test("distance field: a box, against the distance worked out exactly");
    {
        const Vec3 low{-0.0213, 0.0041, 0.0102}, high{0.0187, 0.0338, 0.0299};
        const DistanceField field = makeDistanceField(cornersOf(boxTriangles(low, high)), cell);
        CHECK(field.cell == cell && field.values.size() == static_cast<size_t>(field.nx) * field.ny * field.nz);
        Random random(31);
        double worst = 0;
        for (int trial = 0; trial < 20000; ++trial) {
            const Vec3 p{random.between(low.x - 0.003, high.x + 0.003), random.between(low.y - 0.003, high.y + 0.003), random.between(low.z - 0.003, high.z + 0.003)};
            worst = std::max(worst, std::fabs(field.at(p) - boxDistance(p, low, high)));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst / cell) + " cells out");
        // Solid all the way through: the middle is as deep as the box's thinnest half.
        CHECK_NEAR(field.at((low + high) * 0.5), -(high.z - low.z) / 2, 1.5 * cell);
    }

    test("distance field: a ball, which is only a surface, is solid inside");
    {
        const double radius = 0.02;
        const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), cell);
        Random random(32);
        double worst = 0;
        for (int trial = 0; trial < 20000; ++trial) {
            const Vec3 p = random.direction() * random.between(0, radius + 0.003);
            worst = std::max(worst, std::fabs(field.at(p) - (length(p) - radius)));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst / cell) + " cells out");
        CHECK_NEAR(field.at({0, 0, 0}), -radius, 1.5 * cell);
    }

    test("distance field: beyond its grid, never more than the true distance, and still growing");
    {
        const double radius = 0.02;
        const DistanceField field = makeDistanceField(cornersOf(ballTriangles(radius, 24, 48)), cell);
        Random random(33);
        for (int trial = 0; trial < 2000; ++trial) {
            const Vec3 way = random.direction();
            const double far = random.between(radius + 0.01, 0.5);
            const double here = field.at(way * far), further = field.at(way * (far + 0.01));
            CHECK_MSG(here <= far - radius + 1.5 * cell, number(here) + " at " + number(far - radius) + " from the ball");
            CHECK(here > 0.004 && further > here);
        }
        // Far away it is nearly the true distance.
        CHECK_NEAR(field.at({0.5, 0, 0}), 0.5 - radius, 0.004);
    }

    test("distance field: a gap in the surface narrower than a cell does not let the outside in");
    {
        // A box whose lid is a little too small for it: a slit 0.3 mm wide all the way round.
        const Vec3 low{-0.01, -0.01, -0.01}, high{0.01, 0.01, 0.01};
        std::vector<Triangle> triangles = boxTriangles(low, high);
        const auto onLid = [&](const Triangle& t) { return t[0].z == high.z && t[1].z == high.z && t[2].z == high.z; };
        for (Triangle& t : triangles) {
            if (!onLid(t)) continue;
            for (Vec3& corner : t) corner.x *= 0.97, corner.y *= 0.97;
        }
        CHECK_NEAR(makeDistanceField(cornersOf(triangles), cell).at({0, 0, 0}), -0.01, 1.5 * cell);
        // With the lid off altogether it is a cup: the outside reaches the middle.
        triangles.erase(std::remove_if(triangles.begin(), triangles.end(), onLid), triangles.end());
        CHECK(triangles.size() == 10);
        CHECK(makeDistanceField(cornersOf(triangles), cell).at({0, 0, 0}) > 0.005);
    }

    test("distance field: nothing to make one from");
    {
        CHECK(makeDistanceField({}, cell).values.empty());
        CHECK(makeDistanceField(cornersOf(boxTriangles({0, 0, 0}, {1, 1, 1})), 0).values.empty());
        CHECK(makeDistanceField({}, cell).at({0, 0, 0}) > 1e6);  // nothing is near no solid
    }

    // Three links in a row: a block, a carrier that turns on it, and a second
    // block that slides along the carrier. Both blocks are 4 cm cubes about
    // their own origins; the carrier is a small cube 20 cm above them.
    Robot blocks;
    std::map<std::string, Mesh> blockMeshes;
    blockMeshes["cube"] = meshOf(boxTriangles({-0.02, -0.02, -0.02}, {0.02, 0.02, 0.02}), folder);
    blockMeshes["small"] = meshOf(boxTriangles({-0.005, -0.005, 0.195}, {0.005, 0.005, 0.205}), folder);
    for (const char* name : {"block", "carrier", "slider"}) {
        Link link;
        link.name = name;
        link.visuals.push_back(Visual{Mat4(), std::string(name) == "carrier" ? "small" : "cube", {0.7, 0.7, 0.7}, ""});
        blocks.links.push_back(link);
    }
    blocks.root = 0;
    {
        Joint turn, slide;
        turn.name = "turn", turn.type = JointType::Revolute, turn.parent = 0, turn.child = 1, turn.axis = {0, 0, 1};
        slide.name = "slide", slide.type = JointType::Prismatic, slide.parent = 1, slide.child = 2, slide.axis = {1, 0, 0};
        blocks.joints = {turn, slide};
    }
    auto blocksAt = [&](double turn, double slide) { return forwardKinematics(blocks, {turn, slide}); };

    test("self collision: which links are compared");
    {
        SelfCollision self(blocks, blockMeshes);
        CHECK(self.links() == std::vector<int>({0, 1, 2}));
        CHECK(self.compared(0, 2) && self.compared(2, 0));
        CHECK(!self.compared(0, 1) && !self.compared(1, 2));  // a joint between them
        CHECK(!self.compared(0, 0) && !self.compared(0, 7));
        // With a carrier as big as the blocks, it is right on the slider's block, and that is not looked at.
        Robot close = blocks;
        close.links[1].visuals[0].meshPath = "cube";
        const SelfCollision::Nearest nearest = SelfCollision(close, blockMeshes).nearest(forwardKinematics(close, {0, 0.1}));
        CHECK_NEAR(nearest.distance, SelfCollision::kFar, 0);  // the blocks are 6 cm apart: further than is looked for
        CHECK_NEAR(SelfCollision(close, blockMeshes).nearest(forwardKinematics(close, {0, 0.1}), 1.0).distance, 0.06, 1.5 * cell);
        // A link with no mesh has no solid.
        Robot bare = blocks;
        bare.links[1].visuals.clear();
        CHECK(SelfCollision(bare, blockMeshes).links() == std::vector<int>({0, 2}));
        CHECK(SelfCollision(blocks, {}).links().empty());
        CHECK(SelfCollision(blocks, {}).nearest(blocksAt(0, 0)).linkA == -1);
    }

    test("self collision: two blocks face to face, apart and overlapping");
    {
        const SelfCollision self(blocks, blockMeshes);
        double worst = 0;
        for (double gap = -0.015; gap <= 0.0251; gap += 0.0005) {
            const SelfCollision::Nearest nearest = self.nearest(blocksAt(0, 0.04 + gap));
            worst = std::max(worst, std::fabs(nearest.distance - gap));
            CHECK(std::min(nearest.linkA, nearest.linkB) == 0 && std::max(nearest.linkA, nearest.linkB) == 2);
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst * 1000) + " mm out");
        // Further apart than is looked for: clear by exactly that, and no two links named.
        SelfCollision::Nearest nearest = self.nearest(blocksAt(0, 0.04 + 0.05));
        CHECK(nearest.distance == SelfCollision::kFar && nearest.linkA == -1 && nearest.linkB == -1);
        nearest = self.nearest(blocksAt(0, 0.04 + 0.01), 0.002);
        CHECK(nearest.distance == 0.002 && nearest.linkA == -1);
        // What is nearer than that comes out the same however far is looked.
        for (double within : {0.002, 0.01, 1.0}) CHECK(self.nearest(blocksAt(0, 0.041), within).distance == self.nearest(blocksAt(0, 0.041)).distance);
    }

    test("self collision: an edge against a face, with the links turned");
    {
        // The carrier turned an eighth of a turn: the slider's block comes at the
        // first block's upright edge face on, and is itself turned with the carrier.
        const SelfCollision self(blocks, blockMeshes);
        double worst = 0;
        for (double gap = -0.008; gap <= 0.0201; gap += 0.0005) {
            const double out = 0.02 * std::sqrt(2.0) + 0.02 + gap;
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(kPi / 4, out)).distance - gap));
            // The same from the other side, and face to face a quarter of a turn round.
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(kPi / 4 + kPi, out)).distance - gap));
            worst = std::max(worst, std::fabs(self.nearest(blocksAt(kPi / 2, 0.04 + gap)).distance - gap));
        }
        CHECK_MSG(worst <= 1.5 * cell, "worst " + number(worst * 1000) + " mm out");
    }

    test("self collision: links told not to be compared are not");
    {
        SelfCollision self(blocks, blockMeshes);
        self.setCompared(0, 2, false);
        CHECK(!self.compared(0, 2) && !self.compared(2, 0));
        CHECK(self.nearest(blocksAt(0, 0.03)).linkA == -1);
        self.setCompared(2, 0, true);
        CHECK(self.compared(0, 2));
        CHECK(self.nearest(blocksAt(0, 0.03)).distance < -0.008);
        self.setCompared(0, 0, true);  // a link and itself: never
        self.setCompared(0, 9, true);  // no such link
        CHECK(!self.compared(0, 0) && !self.compared(0, 9));
    }

    test("self collision: a pose taken as one the arm can be in counts as clear, and its two links are let off that much everywhere");
    {
        SelfCollision self(blocks, blockMeshes);
        const double clearance = 0.0015;
        const double before = self.nearest(blocksAt(0, 0.037)).distance;  // 3 mm into each other
        CHECK_NEAR(before, -0.003, 1.5 * cell);
        self.forgive(blocksAt(0, 0.037), clearance);
        CHECK_NEAR(self.nearest(blocksAt(0, 0.037)).distance, clearance + 0.0005, 1e-12);
        const double let = clearance + 0.0005 - before;
        for (double out : {0.030, 0.035, 0.040, 0.045}) {
            SelfCollision fresh(blocks, blockMeshes);
            CHECK_NEAR(self.nearest(blocksAt(0, out)).distance, fresh.nearest(blocksAt(0, out)).distance + let, 1e-12);
        }
        // Going further in than that pose is still going in.
        CHECK(self.nearest(blocksAt(0, 0.034)).distance < 0);
        // A pose that is clear already lets nothing off, and asking again starts afresh.
        self.forgive(blocksAt(0, 0.06), clearance);
        CHECK(self.nearest(blocksAt(0, 0.037)).distance == before);
    }

    // The real arm, with the joint map that matches it to what the streamer sends.
    Robot robot;
    JointMap maps[6];
    std::map<std::string, Mesh> meshes;
    test("self collision: setting up on the real arm");
    CHECK_MSG(loadUrdf(TEST_URDF, robot, error), error);
    for (int k = 0; k < 6; ++k) maps[k].joint = robot.findJoint(kStreamJoints[k]);
    CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) {
            if (!meshes.count(visual.meshPath)) CHECK_MSG(loadStl(visual.meshPath, meshes[visual.meshPath], error), error);
        }
    }
    SelfCollision self(robot, meshes);
    // A pose as the streamer sends it (degrees here, and the gripper from 0 to 1), placed.
    auto modelOf = [&](const std::array<double, 6>& pose) {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (int k = 0; k < 6; ++k) values[maps[k].joint] = maps[k].offset + maps[k].scale * (k < 5 ? pose[k] * kDegrees : pose[k]);
        return values;
    };
    auto placed = [&](const std::array<double, 6>& pose) { return forwardKinematics(robot, modelOf(pose)); };
    const std::array<double, 6> rest{1.6, -93.3, 95.6, 78.7, 86.4, 0.13};    // folded, as the arm rests
    const std::array<double, 6> lifted{1.6, -9.5, -48.7, 78.7, 86.4, 0.13};  // elbow opened, shoulder lifted
    const std::array<double, 6> folded{1.6, -9.5, 97.4, 78.7, 86.4, 0.13};   // ... and the elbow folded right back: the gripper is in the base
    const double clearance = 0.0015;
    {
        CHECK(self.links().size() == 7);  // every link but the gripper's frame, which has no mesh
        int comparedPairs = 0;
        for (int a : self.links()) {
            for (int b : self.links()) comparedPairs += a < b && self.compared(a, b);
        }
        CHECK(comparedPairs == 21 - 6);
        for (const Joint& joint : robot.joints) CHECK(!self.compared(joint.parent, joint.child));
    }

    test("self collision: the real arm at rest is clear once that pose is taken as one it can be in");
    {
        // The model is not the arm exactly: at rest it shows the gripper a few millimetres into the shoulder.
        const double shown = self.nearest(placed(rest)).distance;
        CHECK_MSG(shown > -0.006 && shown < clearance, number(shown * 1000) + " mm at rest");
        self.forgive(placed(rest), clearance);
        const double then = self.nearest(placed(rest)).distance;
        CHECK_MSG(then >= clearance && then <= clearance + 0.0005 + 1e-12, number(then * 1000) + " mm at rest once let off");
    }

    test("self collision: the real arm's gripper folded into its base is found, and a pose in the open is clear");
    {
        const SelfCollision::Nearest open = self.nearest(placed(lifted)), shut = self.nearest(placed(folded));
        CHECK_MSG(open.distance > 0.005, number(open.distance * 1000) + " mm");
        CHECK_MSG(shut.distance < -0.005, number(shut.distance * 1000) + " mm");
        const std::set<std::string> names{robot.links[shut.linkA].name, robot.links[shut.linkB].name};
        CHECK(names == std::set<std::string>({"base_link", "gripper_link"}));
    }

    test("self collision: on the real arm, what is nearer than is looked for comes out the same however far is looked");
    {
        Random random(34);
        int touching = 0;
        const int poses = 400;
        for (int trial = 0; trial < poses; ++trial) {
            const std::array<double, 6> pose{random.between(-110, 110), random.between(-95, 95), random.between(-97, 97),
                                             random.between(-103, 103), random.between(-180, 180), random.next()};
            const std::vector<Mat4> world = placed(pose);
            const SelfCollision::Nearest whole = self.nearest(world, 1.0);
            if (whole.distance < 0) ++touching;
            if (whole.linkA >= 0) CHECK(self.compared(whole.linkA, whole.linkB));
            for (double within : {0.0, clearance, 0.01, SelfCollision::kFar}) {
                const SelfCollision::Nearest nearest = self.nearest(world, within);
                CHECK_MSG(std::fabs(nearest.distance - std::min(within, whole.distance)) <= 1e-12,
                          "within " + number(within) + ": " + number(nearest.distance) + ", but " + number(whole.distance) + " looking further");
            }
        }
        // Poses picked blindly do put the arm into itself now and then, and mostly do not.
        CHECK_MSG(touching > poses / 50 && touching < poses / 2, std::to_string(touching) + " of " + std::to_string(poses));
    }

    test("self collision: the solver, given the arm itself to respect, stops at the base instead of going through it");
    {
        const int tip = linkNamed(robot, "gripper_frame_link");
        std::vector<IkJoint> chain;
        for (int k = 0; k < 4; ++k) chain.push_back({maps[k].joint, robot.joints[maps[k].joint].lower, robot.joints[maps[k].joint].upper});
        const IkDepth depth = [&](const std::vector<double>& values) {
            return clearance - self.nearest(forwardKinematics(robot, values), clearance).distance;
        };
        const std::vector<double> start = modelOf(lifted);
        const Vec3 from = positionOf(forwardKinematics(robot, start)[tip]), into{0.0, 0.0, 0.03};  // the middle of the base
        CHECK(depth(start) <= 0);
        // The target goes from the gripper into the base as a dragged ball would, a little a frame.
        std::vector<double> values = start, free = start;
        double deepest = -1e300, miss = 0;
        for (int frame = 0; frame < 400; ++frame) {
            const Vec3 target = from + (into - from) * std::min(1.0, frame / 300.0);
            miss = solveIk(robot, values, chain, tip, target, 20, depth);
            deepest = std::max(deepest, depth(values));
            solveIk(robot, free, chain, tip, target, 20);
        }
        CHECK_MSG(deepest <= 0, "the arm got " + number(deepest * 1000) + " mm nearer itself than it is allowed");
        CHECK(self.nearest(forwardKinematics(robot, values)).distance >= clearance - 1e-12);
        CHECK(miss > 0.02);  // short of the target, which is inside the base
        CHECK(length(positionOf(forwardKinematics(robot, values)[tip]) - into) < length(from - into) / 2);  // but well on the way
        // Left to itself, the solver takes the gripper straight into the base.
        const double freeDistance = self.nearest(forwardKinematics(robot, free)).distance;
        CHECK_MSG(freeDistance < -0.005, number(freeDistance * 1000) + " mm");
    }
}

// ---------------------------------------------------------------- jointmap.cpp

void testJointMap(const std::string& folder) {
    std::string error;

    test("jointmap: the real joint_map.txt");
    {
        JointMap maps[6];
        CHECK_MSG(loadJointMap(TEST_JOINT_MAP, kStreamJoints, maps, error), error);
        // The file is in degrees; the five arm joints arrive in radians and the gripper as 0 to 1.
        const double scales[6] = {1, 1, 1, 1, 1, 122.2 * kDegrees};
        const double offsets[6] = {0, -8.5 * kDegrees, -6.4 * kDegrees, 2 * kDegrees, 15 * kDegrees, -10 * kDegrees};
        for (int k = 0; k < 6; ++k) {
            CHECK_NEAR(maps[k].scale, scales[k], 1e-12);
            CHECK_NEAR(maps[k].offset, offsets[k], 1e-12);
        }
        // What it means for the arm: a closed gripper is the model's jaw at -10 degrees, a fully open one at 112.2.
        CHECK_NEAR((maps[5].offset + maps[5].scale * 0) / kDegrees, -10, 1e-9);
        CHECK_NEAR((maps[5].offset + maps[5].scale * 1) / kDegrees, 112.2, 1e-9);
        CHECK_NEAR((maps[1].offset + maps[1].scale * (-94.2 * kDegrees)) / kDegrees, -102.7, 1e-9);  // shoulder lift at rest
    }

    test("jointmap: comments, blank lines, any order and any spacing");
    {
        writeFile(folder + "/map.txt",
                  "# a comment on a line of its own\n"
                  "\n"
                  "   \t  \n"
                  "gripper\t100   -5   # the jaw\n"
                  "wrist_roll -1 15\n"
                  "  wrist_flex 1 2\n"
                  "elbow_flex 1 -6.4 extra words are ignored\n"
                  "shoulder_lift 0.5 90\n"
                  "shoulder_pan 1 0");  // no newline at the end
        JointMap maps[6];
        CHECK_MSG(loadJointMap(folder + "/map.txt", kStreamJoints, maps, error), error);
        CHECK_NEAR(maps[0].scale, 1, 0);
        CHECK_NEAR(maps[0].offset, 0, 0);
        CHECK_NEAR(maps[1].scale, 0.5, 0);
        CHECK_NEAR(maps[1].offset, kPi / 2, 1e-15);
        CHECK_NEAR(maps[2].offset, -6.4 * kDegrees, 1e-15);
        CHECK_NEAR(maps[4].scale, -1, 0);  // a joint that turns the other way
        CHECK_NEAR(maps[5].scale, 100 * kDegrees, 1e-15);
        CHECK_NEAR(maps[5].offset, -5 * kDegrees, 1e-15);
    }

    test("jointmap: a joint given twice takes the later line");
    {
        writeFile(folder + "/twice.txt", "shoulder_pan 1 0\nshoulder_lift 1 0\nelbow_flex 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\nshoulder_pan -1 30\n");
        JointMap maps[6];
        CHECK_MSG(loadJointMap(folder + "/twice.txt", kStreamJoints, maps, error), error);
        CHECK_NEAR(maps[0].scale, -1, 0);
        CHECK_NEAR(maps[0].offset, 30 * kDegrees, 1e-15);
    }

    test("jointmap: maps that cannot be used are refused, with a reason");
    {
        const std::string good = "shoulder_pan 1 0\nshoulder_lift 1 0\nelbow_flex 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n";
        auto refused = [&](const std::string& name, const std::string& contents, const std::string& mentions, bool write = true) {
            if (write) writeFile(folder + "/" + name, contents);
            JointMap maps[6];
            std::string why;
            const bool loaded = loadJointMap(folder + "/" + name, kStreamJoints, maps, why);
            CHECK_MSG(!loaded, name + " was accepted");
            CHECK_MSG(why.find(mentions) != std::string::npos, name + ": the reason \"" + why + "\" does not mention \"" + mentions + "\"");
        };
        refused("no-such-map.txt", "", "no-such-map.txt", false);
        refused("empty-map.txt", "", "shoulder_pan");
        refused("comments-only.txt", "# nothing here\n# at all\n", "shoulder_pan");
        refused("no-gripper.txt", good.substr(0, good.find("gripper")), "gripper");
        refused("no-elbow.txt", "shoulder_pan 1 0\nshoulder_lift 1 0\nwrist_flex 1 0\nwrist_roll 1 0\ngripper 100 0\n", "elbow_flex");
        refused("unknown-joint.txt", good + "thumb 1 0\n", "unknown-joint.txt:7:");  // says which line
        refused("name-only.txt", "shoulder_pan\n" + good, "name-only.txt:1:");
        refused("one-number.txt", good + "\n\nwrist_flex 1\n", "one-number.txt:9:");
        refused("not-numbers.txt", "shoulder_pan one zero\n" + good, "not-numbers.txt:1:");
    }
}

// ---------------------------------------------------------------- udp.cpp

void testUdp() {
    std::string error;
    UdpReceiver receiver;
    int port = 0;

    test("udp: a receiver that was never opened has nothing to give");
    {
        UdpReceiver unopened;
        Sample sample;
        sample.seq = 77;
        CHECK(unopened.drain(sample) == 0);
        CHECK(sample.seq == 77 && unopened.received == 0 && unopened.lost == 0 && unopened.malformed == 0);
    }

    test("udp: listens on a free port, and a second listener on it is refused");
    for (int candidate = 47000 + getpid() % 1000; candidate < 47000 + getpid() % 1000 + 50 && !port; ++candidate) {
        if (receiver.open(candidate, error)) port = candidate;
    }
    CHECK_MSG(port != 0, "no free port found: " + error);
    if (!port) return;
    {
        UdpReceiver second;
        std::string why;
        CHECK(!second.open(port, why));
        CHECK_MSG(why.find(std::to_string(port)) != std::string::npos, "the reason does not name the port: " + why);
        Sample sample;
        CHECK(second.drain(sample) == 0);  // and it is safe to ask it anyway
    }

    const int sender = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(static_cast<uint16_t>(port));
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    auto send = [&](const std::string& text) {
        sendto(sender, text.data(), text.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof to);
    };
    Sample latest;
    // Drains until `samples` good ones and `bad` unreadable ones have turned up since the call, or a quarter second has passed.
    auto drainFor = [&](int samples, int bad) {
        const long long wantedMalformed = receiver.malformed + bad;
        int count = 0;
        waitUntil([&]() {
            count += receiver.drain(latest);
            return count >= samples && receiver.malformed >= wantedMalformed;
        }, 0.25);
        return count;
    };

    test("udp: nothing waiting comes back at once");
    {
        const auto start = std::chrono::steady_clock::now();
        Sample untouched;
        untouched.seq = 5;
        for (int i = 0; i < 1000; ++i) CHECK(receiver.drain(untouched) == 0);
        CHECK(secondsSince(start) < 0.5);  // a thousand looks in well under half a second: it never waits
        CHECK(untouched.seq == 5);
    }

    test("udp: a sample is read field by field");
    send("0 1765000000.250000 0.10000 -0.20000 0.30000 -0.40000 0.50000 0.75000");
    CHECK(drainFor(1, 0) == 1);
    CHECK(latest.seq == 0);
    CHECK_NEAR(latest.t, 1765000000.25, 1e-6);
    {
        const double expected[6] = {0.1, -0.2, 0.3, -0.4, 0.5, 0.75};
        for (int k = 0; k < 6; ++k) CHECK_NEAR(latest.values[k], expected[k], 1e-12);
    }
    CHECK(receiver.received == 1 && receiver.lost == 0 && receiver.malformed == 0);

    test("udp: several at once are counted, and the newest is the one kept");
    send("1 1.5 1 1 1 1 1 1");
    send("2 2.5 2 2 2 2 2 2");
    send("3 3.5 3 3 3 3 3 0.3");
    CHECK(drainFor(3, 0) == 3);
    CHECK(latest.seq == 3 && latest.t == 3.5 && latest.values[0] == 3 && latest.values[5] == 0.3);
    CHECK(receiver.received == 4 && receiver.lost == 0);

    test("udp: a jump in the numbering is counted as that many lost");
    send("6 6.5 0 0 0 0 0 0");  // 4 and 5 never came
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2);
    send("7 7.5 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2 && receiver.received == 6);
    send("107 8.5 0 0 0 0 0 0");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 2 + 99);

    test("udp: numbering that starts again lower is a new sender, not a loss");
    send("0 9.5 0 0 0 0 0 0.9");
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 101);
    CHECK(latest.seq == 0 && latest.values[5] == 0.9);
    send("1 9.6 0 0 0 0 0 0");
    send("3 9.7 0 0 0 0 0 0");  // and losses are counted from the new numbering on
    CHECK(drainFor(2, 0) == 2);
    CHECK(receiver.lost == 102);
    send("3 9.8 0 0 0 0 0 0");  // the same number again: not ahead of what was expected, so not a loss
    CHECK(drainFor(1, 0) == 1);
    CHECK(receiver.lost == 102);

    test("udp: datagrams that cannot be read are counted and change nothing else");
    {
        const long long received = receiver.received, lost = receiver.lost;
        send("4 10.5 0.1 0.2 0.3 0.4 0.5 0.6");
        CHECK(drainFor(1, 0) == 1);
        const Sample good = latest;
        send("hello, simulator");
        send("");                            // an empty datagram
        send("5 10.6 0.1 0.2 0.3 0.4 0.5");  // a field short
        send("five 10.6 0.1 0.2 0.3 0.4 0.5 0.6");
        send("5 10.6 0.1 0.2 0.3 zero 0.5 0.6");
        CHECK(drainFor(0, 5) == 0);
        CHECK(receiver.malformed == 5);
        CHECK(receiver.received == received + 1 && receiver.lost == lost);
        CHECK(latest.seq == good.seq && latest.t == good.t && latest.values[3] == good.values[3]);
        // And they do not upset the count of losses: the next good one follows on from the last good one.
        send("5 10.7 0 0 0 0 0 0");
        CHECK(drainFor(1, 0) == 1);
        CHECK(receiver.lost == lost);
    }

    test("udp: a recording's line, with its ninth field, is a sample too; so are other ways of writing numbers");
    {
        const long long malformed = receiver.malformed;
        send("6 10.8 0.1 0.2 0.3 0.4 0.5 0.6 1.234");
        CHECK(drainFor(1, 0) == 1);
        CHECK(latest.seq == 6 && latest.values[5] == 0.6);
        send("7\t1.0e1   -1e-3 +2.5 .5 -0 3 1\n");
        CHECK(drainFor(1, 0) == 1);
        CHECK(latest.seq == 7 && latest.t == 10 && latest.values[0] == -0.001 && latest.values[1] == 2.5 && latest.values[2] == 0.5);
        CHECK(receiver.malformed == malformed);
    }

    test("udp: a burst of five hundred arrives whole and in order");
    {
        const long long received = receiver.received, lost = receiver.lost;
        for (int i = 0; i < 500; ++i) {
            char text[128];
            std::snprintf(text, sizeof text, "%d %.6f %.5f 0 0 0 0 0", 8 + i, 20.0 + i, i * 0.001);
            send(text);
        }
        CHECK(drainFor(500, 0) == 500);
        CHECK(receiver.received == received + 500 && receiver.lost == lost);
        CHECK(latest.seq == 507);
        CHECK_NEAR(latest.values[0], 0.499, 1e-12);
    }
    close(sender);
}

// ---------------------------------------------------------------- png.cpp

uint32_t bigEndian(const std::string& bytes, size_t at) {
    return (static_cast<uint32_t>(static_cast<unsigned char>(bytes[at])) << 24) | (static_cast<uint32_t>(static_cast<unsigned char>(bytes[at + 1])) << 16) |
           (static_cast<uint32_t>(static_cast<unsigned char>(bytes[at + 2])) << 8) | static_cast<uint32_t>(static_cast<unsigned char>(bytes[at + 3]));
}

// The PNG checksum, worked out from a table here rather than bit by bit as png.cpp does.
uint32_t checksumOf(const std::string& bytes, size_t from, size_t size) {
    static uint32_t table[256];
    static bool made = false;
    if (!made) {
        for (uint32_t n = 0; n < 256; ++n) {
            uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            table[n] = c;
        }
        made = true;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = from; i < from + size; ++i) crc = table[(crc ^ static_cast<unsigned char>(bytes[i])) & 0xFF] ^ (crc >> 8);
    return crc ^ 0xFFFFFFFFu;
}

// Reads a PNG the way a viewer would, as far as the kind writePng makes, and checks everything on the way.
// Returns the pixels, top row first, or nothing if the file could not be followed.
std::vector<unsigned char> readBackPng(const std::string& path, int width, int height) {
    const std::string png = readFile(path);
    std::vector<unsigned char> pixels;
    CHECK(png.size() > 8 && png.compare(0, 8, "\x89PNG\r\n\x1a\n") == 0);
    struct Chunk {
        std::string type, data;
    };
    std::vector<Chunk> chunks;
    size_t at = 8;
    bool sound = png.size() > 8;
    while (sound && at + 12 <= png.size()) {
        const uint32_t size = bigEndian(png, at);
        if (at + 12 + size > png.size()) {
            sound = false;
            break;
        }
        chunks.push_back({png.substr(at + 4, 4), png.substr(at + 8, size)});
        CHECK_MSG(bigEndian(png, at + 8 + size) == checksumOf(png, at + 4, 4 + size), "the " + chunks.back().type + " chunk's checksum is wrong");
        at += 12 + size;
    }
    CHECK(sound && at == png.size());  // chunks fill the file exactly, with nothing after the last
    CHECK(chunks.size() == 3);
    if (chunks.size() != 3) return pixels;
    CHECK(chunks[0].type == "IHDR" && chunks[1].type == "IDAT" && chunks[2].type == "IEND");
    CHECK(chunks[2].data.empty());

    const std::string& header = chunks[0].data;
    CHECK(header.size() == 13);
    if (header.size() != 13) return pixels;
    CHECK(bigEndian(header, 0) == static_cast<uint32_t>(width));
    CHECK(bigEndian(header, 4) == static_cast<uint32_t>(height));
    CHECK(header[8] == 8);   // bits per channel
    CHECK(header[9] == 2);   // colour type: red, green, blue
    CHECK(header[10] == 0 && header[11] == 0 && header[12] == 0);  // the only compression and filter methods there are; not interlaced

    // The picture is a zlib stream: two bytes of header, blocks, then a checksum of what the blocks hold.
    const std::string& zlib = chunks[1].data;
    CHECK(zlib.size() >= 6);
    if (zlib.size() < 6) return pixels;
    const unsigned first = static_cast<unsigned char>(zlib[0]), second = static_cast<unsigned char>(zlib[1]);
    CHECK((first & 0x0F) == 8);             // "deflate"
    CHECK((first * 256 + second) % 31 == 0);  // the header's own check
    CHECK((second & 0x20) == 0);            // no preset dictionary
    std::string rows;
    size_t z = 2;
    bool last = false;
    int blocks = 0;
    while (!last && z + 5 <= zlib.size()) {
        const unsigned flags = static_cast<unsigned char>(zlib[z]);
        const unsigned size = static_cast<unsigned char>(zlib[z + 1]) | (static_cast<unsigned char>(zlib[z + 2]) << 8);
        const unsigned inverse = static_cast<unsigned char>(zlib[z + 3]) | (static_cast<unsigned char>(zlib[z + 4]) << 8);
        CHECK((flags & 0x06) == 0);  // a "stored" block: bytes as they are
        CHECK((flags & 0xF8) == 0);
        CHECK(inverse == (~size & 0xFFFF));
        last = flags & 1;
        if (z + 5 + size > zlib.size()) break;
        rows.append(zlib, z + 5, size);
        z += 5 + size;
        ++blocks;
    }
    CHECK(last);
    const size_t expected = static_cast<size_t>(height) * (static_cast<size_t>(width) * 3 + 1);
    CHECK_MSG(rows.size() == expected, "the blocks hold " + std::to_string(rows.size()) + " bytes, not " + std::to_string(expected));
    CHECK(blocks == static_cast<int>((expected + 65534) / 65535));  // as few blocks as will hold it
    CHECK(z + 4 == zlib.size());
    if (z + 4 != zlib.size() || rows.size() != expected) return pixels;
    uint32_t a = 1, b = 0;
    for (unsigned char byte : rows) {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    CHECK(bigEndian(zlib, z) == ((b << 16) | a));  // Adler-32

    // Every row starts with a byte saying how it was filtered; 0 means not at all.
    bool unfiltered = true;
    for (int y = 0; y < height; ++y) {
        const size_t start = static_cast<size_t>(y) * (width * 3 + 1);
        unfiltered = unfiltered && rows[start] == 0;
        pixels.insert(pixels.end(), rows.begin() + start + 1, rows.begin() + start + 1 + width * 3);
    }
    CHECK(unfiltered);
    return pixels;
}

void testPng(const std::string& folder) {
    auto picture = [](int width, int height) {
        std::vector<unsigned char> rgb(static_cast<size_t>(width) * height * 3);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                for (int c = 0; c < 3; ++c) rgb[(static_cast<size_t>(y) * width + x) * 3 + c] = static_cast<unsigned char>(x * 7 + y * 13 + c * 101 + x * y);
            }
        }
        return rgb;
    };
    struct Size {
        int width, height;
        const char* why;
    };
    const Size sizes[] = {{1, 1, "one pixel"},
                          {3, 2, "an odd little size"},
                          {200, 150, "more than one block's worth of bytes"},
                          {1456, 15, "exactly one full block (65535 bytes)"},
                          {1456, 30, "exactly two full blocks"},
                          {1457, 15, "one full block and fifteen bytes over"},
                          {980, 400, "about a third of the simulator's own view"}};
    for (const Size& size : sizes) {
        test(std::string("png: ") + std::to_string(size.width) + " x " + std::to_string(size.height) + ", " + size.why + ", reads back as it was written");
        const std::string path = folder + "/picture.png";
        const std::vector<unsigned char> rgb = picture(size.width, size.height);
        CHECK(writePng(path, size.width, size.height, rgb));
        const std::vector<unsigned char> back = readBackPng(path, size.width, size.height);
        CHECK(back == rgb);
        CHECK(std::filesystem::file_size(path) > rgb.size());  // stored, not squeezed: a little bigger than the pixels
    }

    test("png: the top row of the picture is the first row in the file");
    {
        // Red on top, blue below.
        const std::vector<unsigned char> rgb = {255, 0, 0, 255, 0, 0, 0, 0, 255, 0, 0, 255};
        CHECK(writePng(folder + "/two-rows.png", 2, 2, rgb));
        const std::vector<unsigned char> back = readBackPng(folder + "/two-rows.png", 2, 2);
        CHECK(back.size() == 12 && back[0] == 255 && back[2] == 0 && back[6] == 0 && back[8] == 255);
    }

    test("png: the same picture always makes the same file, and a new one replaces the old");
    {
        const std::vector<unsigned char> rgb = picture(40, 30);
        CHECK(writePng(folder + "/a.png", 40, 30, rgb));
        CHECK(writePng(folder + "/b.png", 40, 30, rgb));
        CHECK(readFile(folder + "/a.png") == readFile(folder + "/b.png"));
        CHECK(writePng(folder + "/a.png", 3, 2, picture(3, 2)));
        CHECK(readBackPng(folder + "/a.png", 3, 2) == picture(3, 2));
    }

    test("png: a file that cannot be written is reported");
    CHECK(!writePng(folder + "/no/such/folder/picture.png", 3, 2, picture(3, 2)));
    CHECK(!writePng(folder, 3, 2, picture(3, 2)));  // a folder is not a file
}

// ---------------------------------------------------------------- shapes.cpp

// The volume a closed mesh encloses, counting a triangle that faces outwards as adding to it.
double volumeOf(const Mesh& mesh) {
    double six = 0;
    for (size_t t = 0; t < mesh.triangleCount(); ++t) {
        six += dot(cornerPosition(mesh, t * 3), cross(cornerPosition(mesh, t * 3 + 1), cornerPosition(mesh, t * 3 + 2)));
    }
    return six / 6;
}

void testShapes() {
    test("shapes: the platform is a slab with its top at z = 0");
    {
        const double width = 0.52, depth = 0.40, height = 0.03, corner = 0.03, bevel = 0.003;
        const Mesh slab = makeSlab(width, depth, height, corner, bevel);
        CHECK(slab.triangleCount() == 4 * 17 * 6);  // four rounded corners of sixteen steps each, six triangles a step
        CHECK_VEC(slab.low, Vec3({-width / 2, -depth / 2, -height}), 0);
        CHECK_VEC(slab.high, Vec3({width / 2, depth / 2, 0}), 0);
        // The corners really are inside that box, and touch every side of it.
        Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
        bool unit = true, facing = true;
        for (size_t c = 0; c < slab.vertices.size() / 6; ++c) {
            const Vec3 p = cornerPosition(slab, c), n = cornerNormal(slab, c);
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
            unit = unit && std::fabs(length(n) - 1) < 1e-6;
            // The top face looks up and the underside looks down.
            if (p.z == 0 && c % 3 == 0 && cornerPosition(slab, c + 1).z == 0 && cornerPosition(slab, c + 2).z == 0) facing = facing && n.z > 0.99;
        }
        CHECK_VEC(low, slab.low, 1e-7);
        CHECK_VEC(high, slab.high, 1e-7);
        CHECK(unit);
        CHECK(facing);
        // Every triangle is wound the way its normals point, so it is lit from outside.
        int inwards = 0;
        for (size_t t = 0; t < slab.triangleCount(); ++t) {
            const Vec3 wound = cross(cornerPosition(slab, t * 3 + 1) - cornerPosition(slab, t * 3), cornerPosition(slab, t * 3 + 2) - cornerPosition(slab, t * 3));
            const Vec3 normals = cornerNormal(slab, t * 3) + cornerNormal(slab, t * 3 + 1) + cornerNormal(slab, t * 3 + 2);
            if (length(wound) > 1e-12 && dot(wound, normals) <= 0) ++inwards;
        }
        CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
        // Closed, and the size it should be: the box, less what rounding the four corners takes off, less a sliver for the bevel.
        const double rounded = (width * depth - (4 - kPi) * corner * corner) * height;
        CHECK(volumeOf(slab) > 0.99 * rounded && volumeOf(slab) < rounded);
    }

    test("shapes: the ground is one flat square facing up");
    {
        const Mesh ground = makeGround(150);
        CHECK(ground.triangleCount() == 2);
        CHECK_VEC(ground.low, Vec3({-150, -150, 0}), 0);
        CHECK_VEC(ground.high, Vec3({150, 150, 0}), 0);
        double area = 0;
        for (size_t t = 0; t < ground.triangleCount(); ++t) {
            const Vec3 a = cornerPosition(ground, t * 3), b = cornerPosition(ground, t * 3 + 1), c = cornerPosition(ground, t * 3 + 2);
            area += cross(b - a, c - a).z / 2;  // positive when it is counter-clockwise seen from above
            for (int k = 0; k < 3; ++k) {
                CHECK(cornerPosition(ground, t * 3 + k).z == 0);
                CHECK_VEC(cornerNormal(ground, t * 3 + k), Vec3({0, 0, 1}), 0);
            }
        }
        CHECK_NEAR(area, 300.0 * 300.0, 1e-6);
    }

    test("shapes: the ball that marks the gripper's target");
    for (double radius : {0.011, 1.0, 2.5}) {
        const Mesh ball = makeSphere(radius);
        CHECK(ball.triangleCount() == 16 * 32 * 2);
        CHECK_VEC(ball.low, Vec3({-radius, -radius, -radius}), 0);
        CHECK_VEC(ball.high, Vec3({radius, radius, radius}), 0);
        bool onSurface = true, outward = true;
        for (size_t c = 0; c < ball.vertices.size() / 6; ++c) {
            const Vec3 p = cornerPosition(ball, c), n = cornerNormal(ball, c);
            onSurface = onSurface && std::fabs(length(p) - radius) < 1e-6 * radius;
            outward = outward && std::fabs(length(n) - 1) < 1e-6 && length(n - p * (1 / radius)) < 1e-6;
        }
        CHECK(onSurface);  // every corner is on the ball
        CHECK(outward);    // and its normal points straight out from the middle
        int inwards = 0;
        for (size_t t = 0; t < ball.triangleCount(); ++t) {
            const Vec3 a = cornerPosition(ball, t * 3), b = cornerPosition(ball, t * 3 + 1), c = cornerPosition(ball, t * 3 + 2);
            const Vec3 wound = cross(b - a, c - a);
            if (length(wound) > 1e-9 * radius * radius && dot(wound, a + b + c) <= 0) ++inwards;
        }
        CHECK_MSG(inwards == 0, std::to_string(inwards) + " triangles face inwards");
        // A ball of flat pieces holds a little less than a true ball.
        const double whole = 4.0 / 3 * kPi * radius * radius * radius;
        CHECK(volumeOf(ball) > 0.97 * whole && volumeOf(ball) < whole);
    }
}

// ---------------------------------------------------------------- process.cpp

std::vector<std::string> shell(const std::string& script, const std::string& argument = "") {
    std::vector<std::string> command = {"/bin/sh", "-c", script};
    if (!argument.empty()) command.push_back(argument);  // the script sees it as $0
    return command;
}

// Polls the way the frame loop does until the program has ended. Returns false if it is still going after `seconds`.
bool waitForExit(ChildProcess& child, double seconds = 4) {
    return waitUntil([&]() { return !child.running(); }, seconds);
}

void testProcess(const std::string& folder) {
    std::string error;

    test("process: a program that is not there cannot be started");
    {
        ChildProcess child;
        CHECK(!child.start({"/no/such/program", "argument"}, error));
        CHECK_MSG(error.find("/no/such/program") != std::string::npos, error);
        CHECK(!child.running());
        CHECK(child.takeLines().empty());
        child.send("nobody is listening\n");  // none of these may crash with nothing running
        child.interrupt();
        child.closeInput();
        child.stop();
        // Nor can a file that is there but is not a program.
        writeFile(folder + "/not-a-program.txt", "just text\n");
        error.clear();
        CHECK(!child.start({folder + "/not-a-program.txt"}, error));
        CHECK(!error.empty());
    }

    test("process: what a program prints arrives line by line, in order");
    {
        ChildProcess child;
        CHECK_MSG(child.start(shell("echo one; echo two 2; echo; echo 'to stderr' >&2; printf 'no newline at the end'"), error), error);
        CHECK(waitForExit(child));
        const std::vector<std::string> lines = child.takeLines();
        CHECK(lines == std::vector<std::string>({"one", "two 2", "to stderr", "no newline at the end"}));  // the empty line is dropped
        CHECK(child.lastLine() == "no newline at the end");
        CHECK(child.exitCode() == 0);
        CHECK(child.takeLines().empty());  // taken once, they are gone
        CHECK(child.lastLine() == "no newline at the end");  // but the last one is still remembered
        CHECK(!child.running());
    }

    test("process: a carriage return ends a line too, as a redrawn status line does");
    {
        ChildProcess child;
        CHECK(child.start(shell("printf '10 Hz\\r20 Hz\\r30 Hz\\n'"), error));
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"10 Hz", "20 Hz", "30 Hz"}));
    }

    test("process: two thousand lines arrive whole");
    {
        ChildProcess child;
        CHECK(child.start(shell("i=0; while [ $i -lt 2000 ]; do echo \"line $i of two thousand\"; i=$((i+1)); done"), error));
        std::vector<std::string> lines;
        const bool ended = waitUntil([&]() {
            const bool running = child.running();
            for (const std::string& line : child.takeLines()) lines.push_back(line);
            return !running;
        }, 6);
        CHECK(ended);
        CHECK(lines.size() == 2000);
        bool inOrder = lines.size() == 2000;
        for (size_t i = 0; i < lines.size() && inOrder; ++i) inOrder = lines[i] == "line " + std::to_string(i) + " of two thousand";
        CHECK(inOrder);
    }

    test("process: the exit code is the program's own, and a signal shows as 128 plus its number");
    {
        ChildProcess child;
        CHECK(child.start(shell("exit 3"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 3);
        CHECK(child.start(shell("echo failing; exit 117"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 117 && child.lastLine() == "failing");
        CHECK(child.start(shell("kill -TERM $$"), error));
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 128 + SIGTERM);
        // Starting again forgets how the last one ended.
        CHECK(child.start(shell("true"), error));
        CHECK(child.lastLine().empty());
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 0);
    }

    test("process: programs are started with Python's output unbuffered and the simulator's own environment");
    {
        setenv("UNIT_TEST_MARK", "passed on", 1);
        ChildProcess child;
        CHECK(child.start(shell("echo \"$PYTHONUNBUFFERED\"; echo \"$UNIT_TEST_MARK\"; echo \"$0\"", "the argument"), error));
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"1", "passed on", "the argument"}));
    }

    test("process: send reaches the program's input, and closing the input tells it nothing more is coming");
    {
        ChildProcess child;
        CHECK(child.start({"/bin/cat"}, error));
        std::vector<std::string> lines;
        auto collect = [&](size_t wanted) {
            return waitUntil([&]() {
                child.running();
                for (const std::string& line : child.takeLines()) lines.push_back(line);
                return lines.size() >= wanted;
            }, 3);
        };
        child.send("0.1 0.2 0.3 0.4 0.5 0.6\n");
        CHECK(collect(1));
        child.send("pause\nresume\n");
        CHECK(collect(3));
        CHECK(lines == std::vector<std::string>({"0.1 0.2 0.3 0.4 0.5 0.6", "pause", "resume"}));
        CHECK(child.running());  // still there, waiting for more
        child.closeInput();
        CHECK(waitForExit(child));
        CHECK(child.exitCode() == 0);
        child.send("too late\n");  // and writing after that does nothing
        CHECK(child.takeLines().empty());
    }

    test("process: writing to a program that has stopped listening does no harm");
    {
        ChildProcess child;
        CHECK(child.start(shell("exec 0<&-; sleep 0.4; echo still here"), error));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));  // long enough for it to have closed its input
        for (int i = 0; i < 20; ++i) child.send("anyone?\n");
        CHECK(child.running());
        CHECK(waitForExit(child));
        CHECK(child.lastLine() == "still here" && child.exitCode() == 0);
    }

    test("process: interrupt is one Ctrl-C, which the program can catch and act on");
    {
        ChildProcess child;
        CHECK(child.start(shell("trap 'echo going back to rest; exit 7' INT; echo ready; while :; do sleep 0.02; done"), error));
        CHECK(waitUntil([&]() { return child.running() && child.lastLine() == "ready"; }, 3));
        const auto start = std::chrono::steady_clock::now();
        child.interrupt();
        CHECK(secondsSince(start) < 0.1);  // it does not wait for the program
        CHECK(waitForExit(child));
        CHECK(child.lastLine() == "going back to rest");
        CHECK(child.exitCode() == 7);
    }

    test("process: stop ends a program at once if Ctrl-C is enough");
    {
        ChildProcess child;
        CHECK(child.start({"/bin/sleep", "30"}, error));
        CHECK(child.running());
        const auto start = std::chrono::steady_clock::now();
        child.stop();
        CHECK_MSG(secondsSince(start) < 1.0, "took " + number(secondsSince(start)) + " s");
        CHECK(!child.running());
        CHECK(child.exitCode() == 128 + SIGINT);
        child.stop();  // a second stop, with nothing running, is nothing
        // A program that tidies up on Ctrl-C gets to finish doing so.
        CHECK(child.start(shell("trap 'echo port closed; exit 0' INT; echo ready; while :; do sleep 0.02; done"), error));
        CHECK(waitUntil([&]() { return child.running() && child.lastLine() == "ready"; }, 3));
        child.stop();
        CHECK(child.lastLine() == "port closed" && child.exitCode() == 0);
    }

    test("process: stop waits two seconds for a program that ignores Ctrl-C, then ends it by force");
    {
        ChildProcess child;
        CHECK(child.start(shell("trap '' INT; exec sleep 30"), error));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));  // long enough for the trap to be set
        const auto start = std::chrono::steady_clock::now();
        child.stop();
        const double took = secondsSince(start);
        CHECK_MSG(took > 1.8 && took < 3.0, "took " + number(took) + " s");
        CHECK(!child.running());
        CHECK(child.exitCode() == 128 + SIGKILL);
    }

    test("process: starting another program stops the one before it");
    {
        const std::string marker = folder + "/stopped-first";
        ChildProcess child;
        CHECK(child.start(shell("trap 'echo yes > \"$0\"; exit 0' INT; echo ready; while :; do sleep 0.02; done", marker), error));
        CHECK(waitUntil([&]() { return child.running() && child.lastLine() == "ready"; }, 3));
        CHECK(child.start(shell("echo second"), error));
        CHECK(std::filesystem::exists(marker));  // the first was told to stop, and had stopped, before start came back
        CHECK(waitForExit(child));
        CHECK(child.takeLines() == std::vector<std::string>({"second"}));  // nothing of the first one's output is left over
    }

    test("process: an ordinary program is stopped when its ChildProcess goes away");
    {
        const std::string marker = folder + "/stopped-at-the-end";
        {
            ChildProcess child;
            CHECK(child.start(shell("trap 'echo yes > \"$0\"; exit 0' INT; echo ready; while :; do sleep 0.02; done", marker), error));
            CHECK(waitUntil([&]() { return child.running() && child.lastLine() == "ready"; }, 3));
        }
        CHECK(std::filesystem::exists(marker));
    }

    // The program holding the real arm up is started with finishesItself. These stand in for it: told to finish
    // by its input closing, it takes a moment (as folding the arm away does) and then leaves a file to say it finished.
    const std::string foldsAway = "cat > /dev/null; sleep 0.4; echo finished > \"$0\"";

    test("process: a program that finishes itself is not stopped when its ChildProcess goes away, only told to finish");
    {
        const std::string marker = folder + "/finished-by-itself";
        const auto start = std::chrono::steady_clock::now();
        {
            ChildProcess child;
            CHECK(child.start(shell(foldsAway, marker), error, true));
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            CHECK(child.running());
        }
        CHECK(secondsSince(start) < 0.4);           // going away did not wait for it
        CHECK(!std::filesystem::exists(marker));    // and it has not finished yet: it is still at work
        CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4), "it never finished: it was cut short");
    }

    test("process: closing the input of a program that finishes itself lets it finish in its own time");
    {
        const std::string marker = folder + "/finished-when-told";
        ChildProcess child;
        CHECK(child.start(shell(foldsAway + "; echo back at rest", marker), error, true));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        child.closeInput();
        CHECK(child.running());  // told, but not yet done
        CHECK(waitForExit(child));
        CHECK(std::filesystem::exists(marker));
        CHECK(child.lastLine() == "back at rest" && child.exitCode() == 0);
    }

    test("process: stop() does not cut short a program that finishes itself (process.h: \"must never be cut short\")");
    {
        // The stand-in pays no attention to Ctrl-C while it works, as a script half way through putting the arm away
        // must not drop it. stop() is Ctrl-C, a two second wait, then an end by force: this checks the force is not used.
        const std::string marker = folder + "/finished-despite-stop";
        ChildProcess child;
        CHECK(child.start(shell("trap '' INT; cat > /dev/null; sleep 2.5; echo finished > \"$0\"", marker), error, true));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        child.stop();
        CHECK_MSG(waitUntil([&]() { return std::filesystem::exists(marker); }, 4),
                  "stop() ended it by force after two seconds; it never got to finish");
    }
}

}  // namespace

int main() {
    // As the simulator sets it: writing to a program that has gone is an error to handle, not the end of this one.
    std::signal(SIGPIPE, SIG_IGN);
    // Programs started here must be able to catch Ctrl-C. They inherit how this one treats it, and a
    // shell that runs this in the background sets it to "ignore", which they could then not undo.
    std::signal(SIGINT, SIG_DFL);

    const auto start = std::chrono::steady_clock::now();
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / ("so101-unit-tests-" + std::to_string(getpid()));
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);
    const std::string scratch = folder.string();

    testMath();
    testStl(scratch);
    testUrdf(scratch);
    testKinematics(scratch);
    testIk();
    testSelfCollision(scratch);
    testJointMap(scratch);
    testUdp();
    testPng(scratch);
    testShapes();
    testProcess(scratch);
    endTest();

    std::filesystem::remove_all(folder, ignored);
    std::printf("\n%d tests, %d checks, %d failed, in %.1f s.\n", g_tests, g_checks, g_failures, secondsSince(start));
    if (g_failures) {
        std::printf("%d of the tests failed.\n", g_testsFailed);
    } else {
        std::printf("All unit tests passed.\n");
    }
    return g_failures ? 1 : 0;
}
