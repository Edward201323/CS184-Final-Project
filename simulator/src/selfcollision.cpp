#include "selfcollision.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace {

const double kCell = 0.001;          // metres: the distance fields' cells
const double kPointSpacing = 0.002;  // metres: one point of a link's surface is kept for every cube of this size it passes through
const double kClusterSize = 0.012;   // metres: the points are bunched by the cube of this size they are in
const int kPadding = 3;              // cells of empty space kept round a solid in its field

// Calls `use` with points spread over the triangles, no further apart than `spacing`.
template <typename Use>
void forEachSurfacePoint(const std::vector<Vec3>& triangles, double spacing, Use&& use) {
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const Vec3 a = triangles[t], b = triangles[t + 1], c = triangles[t + 2];
        const double longest = std::max({length(b - a), length(c - b), length(a - c)});
        if (!(longest < 1e6)) continue;  // not a triangle anyone could draw
        // Cut every side into n pieces, and the face into n * n small triangles
        // of the same shape: their corners are the points.
        const int n = std::max(1, static_cast<int>(std::ceil(longest / spacing)));
        for (int i = 0; i <= n; ++i) {
            for (int j = 0; i + j <= n; ++j) use(a + (b - a) * (static_cast<double>(i) / n) + (c - a) * (static_cast<double>(j) / n));
        }
    }
}

// For every cell of a grid, the square of the distance to the nearest cell of
// a set, measured in cells from middle to middle. One sweep along each axis
// (Felzenszwalb and Huttenlocher's distance transform): along a line, the
// answer is the lowest of a row of parabolas, one standing on each cell, and
// the sweep keeps only the parabolas that are lowest somewhere.
std::vector<float> squaredDistances(const std::vector<char>& inSet, int nx, int ny, int nz) {
    const double kNever = 1e12;
    std::vector<float> d(inSet.size());
    for (size_t i = 0; i < d.size(); ++i) d[i] = inSet[i] ? 0 : static_cast<float>(kNever);
    const int longest = std::max({nx, ny, nz});
    std::vector<double> f(longest), z(longest + 1);
    std::vector<int> v(longest);
    // One line of cells: `count` of them, `stride` apart in the grid, from `first`.
    auto sweep = [&](size_t first, size_t stride, int count) {
        for (int q = 0; q < count; ++q) f[q] = d[first + q * stride];
        int k = 0;
        v[0] = 0, z[0] = -kNever, z[1] = kNever;
        for (int q = 1; q < count; ++q) {
            double s;
            // Where the parabola on q drops below the last one kept; any it undercuts altogether go.
            while ((s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * (q - v[k]))) <= z[k]) --k;
            ++k;
            v[k] = q, z[k] = s, z[k + 1] = kNever;
        }
        k = 0;
        for (int q = 0; q < count; ++q) {
            while (z[k + 1] < q) ++k;
            d[first + q * stride] = static_cast<float>(static_cast<double>(q - v[k]) * (q - v[k]) + f[v[k]]);
        }
    };
    const size_t sx = 1, sy = nx, sz = static_cast<size_t>(nx) * ny;
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) sweep(k * sz + j * sy, sx, nx);
    }
    for (int k = 0; k < nz; ++k) {
        for (int i = 0; i < nx; ++i) sweep(k * sz + i, sy, ny);
    }
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) sweep(j * sy + i, sz, nz);
    }
    return d;
}

// The inverse of a transform that only turns and moves, as every link's is.
Mat4 undo(const Mat4& m) {
    Mat4 out;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) out.at(row, column) = m.at(column, row);
    }
    for (int row = 0; row < 3; ++row) {
        out.at(row, 3) = -(out.at(row, 0) * m.at(0, 3) + out.at(row, 1) * m.at(1, 3) + out.at(row, 2) * m.at(2, 3));
    }
    return out;
}

// Which cube of side `size` a point is in, as one number.
int64_t cubeOf(Vec3 p, double size) {
    const auto along = [&](double x) { return static_cast<int64_t>(std::floor(x / size)) & 0x1FFFFF; };
    return along(p.x) | (along(p.y) << 21) | (along(p.z) << 42);
}

}  // namespace

std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacing) {
    std::vector<Vec3> points;
    if (!(spacing > 0)) return points;
    forEachSurfacePoint(triangles, spacing, [&](Vec3 p) { points.push_back(p); });
    return points;
}

DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cell) {
    DistanceField field;
    field.cell = cell;
    if (triangles.size() < 3 || !(cell > 0)) return field;
    Vec3 low = triangles[0], high = triangles[0];
    for (const Vec3& p : triangles) {
        low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    const Vec3 corner = low - Vec3{kPadding * cell, kPadding * cell, kPadding * cell};
    const int nx = static_cast<int>(std::floor((high.x - low.x) / cell)) + 1 + 2 * kPadding;
    const int ny = static_cast<int>(std::floor((high.y - low.y) / cell)) + 1 + 2 * kPadding;
    const int nz = static_cast<int>(std::floor((high.z - low.z) / cell)) + 1 + 2 * kPadding;
    field.nx = nx, field.ny = ny, field.nz = nz;
    field.low = corner + Vec3{cell / 2, cell / 2, cell / 2};
    field.solidLow = low, field.solidHigh = high;
    const size_t sy = nx, sz = static_cast<size_t>(nx) * ny, count = sz * nz;

    // 1. The cells the surface passes through. Points on it closer together
    // than a cell leave no way between them from one cell to the next.
    enum : char { kUnknown, kSurface, kOutside };
    std::vector<char> kind(count, kUnknown);
    forEachSurfacePoint(triangles, 0.75 * cell, [&](Vec3 p) {
        const int i = std::min(std::max(static_cast<int>((p.x - corner.x) / cell), 0), nx - 1);
        const int j = std::min(std::max(static_cast<int>((p.y - corner.y) / cell), 0), ny - 1);
        const int k = std::min(std::max(static_cast<int>((p.z - corner.z) / cell), 0), nz - 1);
        kind[k * sz + j * sy + i] = kSurface;
    });

    // 2. The cells outside: those that can be walked to from the edge of the
    // grid without crossing the surface. Whatever is left is inside.
    std::vector<size_t> toVisit;
    auto reach = [&](int i, int j, int k) {
        if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz) return;
        const size_t at = k * sz + j * sy + i;
        if (kind[at] != kUnknown) return;
        kind[at] = kOutside;
        toVisit.push_back(at);
    };
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                if (i == 0 || j == 0 || k == 0 || i == nx - 1 || j == ny - 1 || k == nz - 1) reach(i, j, k);
            }
        }
    }
    while (!toVisit.empty()) {
        const size_t at = toVisit.back();
        toVisit.pop_back();
        const int i = static_cast<int>(at % sy), j = static_cast<int>(at / sy % ny), k = static_cast<int>(at / sz);
        reach(i - 1, j, k), reach(i + 1, j, k), reach(i, j - 1, k), reach(i, j + 1, k), reach(i, j, k - 1), reach(i, j, k + 1);
    }

    // 3. Distances. Outside: to the nearest cell of the solid. Inside: to the
    // nearest cell outside, less one cell, so that the cells the surface
    // passes through are the ones at zero.
    std::vector<char> solid(count), outside(count);
    for (size_t at = 0; at < count; ++at) outside[at] = kind[at] == kOutside, solid[at] = !outside[at];
    const std::vector<float> toSolid = squaredDistances(solid, nx, ny, nz), toOutside = squaredDistances(outside, nx, ny, nz);
    field.values.resize(count);
    for (size_t at = 0; at < count; ++at) {
        field.values[at] = static_cast<float>(outside[at] ? cell * std::sqrt(toSolid[at]) : -cell * (std::sqrt(toOutside[at]) - 1));
    }
    return field;
}

double DistanceField::at(Vec3 p) const {
    if (values.empty()) return 1e9;  // no solid: nothing is near it
    // In cells from the middle of the first one, and the nearest place to that on the grid.
    const double gx = (p.x - low.x) / cell, gy = (p.y - low.y) / cell, gz = (p.z - low.z) / cell;
    const double cx = std::min(std::max(gx, 0.0), nx - 1.0), cy = std::min(std::max(gy, 0.0), ny - 1.0), cz = std::min(std::max(gz, 0.0), nz - 1.0);
    const int i = std::min(static_cast<int>(cx), nx - 2), j = std::min(static_cast<int>(cy), ny - 2), k = std::min(static_cast<int>(cz), nz - 2);
    const double fx = cx - i, fy = cy - j, fz = cz - k;
    const size_t sy = nx, sz = static_cast<size_t>(nx) * ny;
    const float* v = &values[k * sz + j * sy + i];
    const double x00 = v[0] + (v[1] - v[0]) * fx, x10 = v[sy] + (v[sy + 1] - v[sy]) * fx;
    const double x01 = v[sz] + (v[sz + 1] - v[sz]) * fx, x11 = v[sz + sy] + (v[sz + sy + 1] - v[sz + sy]) * fx;
    const double y0 = x00 + (x10 - x00) * fy, y1 = x01 + (x11 - x01) * fy;
    const double onGrid = y0 + (y1 - y0) * fz;
    if (gx == cx && gy == cy && gz == cz) return onGrid;
    // Off the grid. The solid is all on the other side of the grid's face, so
    // it is at least as far as the face, and at least as far as it is from
    // the nearest place on the face: both at once, by Pythagoras. It is also
    // at least as far as the box it fits in. The larger of the two is used.
    const double beyond = cell * std::sqrt((gx - cx) * (gx - cx) + (gy - cy) * (gy - cy) + (gz - cz) * (gz - cz));
    const Vec3 over{std::max({solidLow.x - p.x, p.x - solidHigh.x, 0.0}), std::max({solidLow.y - p.y, p.y - solidHigh.y, 0.0}),
                    std::max({solidLow.z - p.z, p.z - solidHigh.z, 0.0})};
    return std::max(length(over), onGrid > 0 ? std::sqrt(onGrid * onGrid + beyond * beyond) : beyond);
}

SelfCollision::SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes) {
    // Every link's whole surface, in the link's own frame.
    std::vector<std::vector<Vec3>> surfaces;
    for (size_t l = 0; l < robot.links.size(); ++l) {
        std::vector<Vec3> triangles;
        for (const Visual& visual : robot.links[l].visuals) {
            const auto found = meshes.find(visual.meshPath);
            if (found == meshes.end()) continue;
            const std::vector<float>& vertices = found->second.vertices;
            for (size_t v = 0; v + 5 < vertices.size(); v += 6) {
                triangles.push_back(transformPoint(visual.origin, {vertices[v], vertices[v + 1], vertices[v + 2]}));
            }
        }
        if (triangles.size() < 3) continue;
        solids_.emplace_back();
        solids_.back().link = static_cast<int>(l);
        surfaces.push_back(std::move(triangles));
    }

    auto build = [&](size_t s) {
        Solid& solid = solids_[s];
        const std::vector<Vec3>& triangles = surfaces[s];
        solid.field = makeDistanceField(triangles, kCell);
        // Points all over it, one for each small cube the surface passes through,
        // bunched by the larger cube they are in. A point well inside the link's
        // own solid is on a part buried in another part, and can touch nothing.
        std::unordered_set<int64_t> taken;
        std::unordered_map<int64_t, size_t> bunches;
        forEachSurfacePoint(triangles, kPointSpacing / 2, [&](Vec3 p) {
            if (!taken.insert(cubeOf(p, kPointSpacing)).second) return;
            if (solid.field.at(p) < -1.5 * kCell) return;
            const auto bunch = bunches.emplace(cubeOf(p, kClusterSize), solid.clusters.size());
            if (bunch.second) solid.clusters.emplace_back();
            solid.clusters[bunch.first->second].points.push_back(p);
        });
        // A ball round each bunch, and one round them all.
        Vec3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};
        for (Cluster& cluster : solid.clusters) {
            Vec3 least = cluster.points[0], most = cluster.points[0];
            for (const Vec3& p : cluster.points) {
                least = {std::min(least.x, p.x), std::min(least.y, p.y), std::min(least.z, p.z)};
                most = {std::max(most.x, p.x), std::max(most.y, p.y), std::max(most.z, p.z)};
            }
            cluster.middle = (least + most) * 0.5;
            for (const Vec3& p : cluster.points) cluster.radius = std::max(cluster.radius, length(p - cluster.middle));
            low = {std::min(low.x, least.x), std::min(low.y, least.y), std::min(low.z, least.z)};
            high = {std::max(high.x, most.x), std::max(high.y, most.y), std::max(high.z, most.z)};
        }
        solid.middle = (low + high) * 0.5;
        for (const Cluster& cluster : solid.clusters) solid.radius = std::max(solid.radius, length(cluster.middle - solid.middle) + cluster.radius);
    };
    // The links have nothing to do with each other yet, so they are all built at once.
    std::vector<std::thread> builders;
    for (size_t s = 0; s < solids_.size(); ++s) builders.emplace_back(build, s);
    for (std::thread& builder : builders) builder.join();

    // Every two links are compared but those with a joint between them.
    const size_t n = solids_.size();
    compared_.assign(n * n, 1);
    forgiven_.assign(n * n, 0.0);
    for (size_t a = 0; a < n; ++a) compared_[a * n + a] = 0;
    for (const Joint& joint : robot.joints) setCompared(joint.parent, joint.child, false);
}

void SelfCollision::setCompared(int linkA, int linkB, bool compared) {
    const size_t n = solids_.size();
    size_t a = n, b = n;
    for (size_t s = 0; s < n; ++s) {
        if (solids_[s].link == linkA) a = s;
        if (solids_[s].link == linkB) b = s;
    }
    if (a == n || b == n || a == b) return;
    compared_[a * n + b] = compared_[b * n + a] = compared;
}

bool SelfCollision::compared(int linkA, int linkB) const {
    const size_t n = solids_.size();
    for (size_t a = 0; a < n; ++a) {
        for (size_t b = 0; b < n; ++b) {
            if (solids_[a].link == linkA && solids_[b].link == linkB) return compared_[a * n + b];
        }
    }
    return false;
}

std::vector<int> SelfCollision::links() const {
    std::vector<int> out;
    for (const Solid& solid : solids_) out.push_back(solid.link);
    return out;
}

double SelfCollision::between(size_t a, size_t b, const Mat4& across, double within) const {
    // Solid a's points, looked up in solid b's field. From one place to
    // another a field changes by no more than the distance between them, give
    // or take what blending between cells adds, which is under two cells. So
    // a ball whose middle is further from the solid than its radius, two
    // cells, and the nearest found so far has no point in it that could be
    // nearer still.
    const Solid& from = solids_[a];
    const DistanceField& field = solids_[b].field;
    const double slack = 2 * field.cell;
    double least = within;
    if (field.at(transformPoint(across, from.middle)) - from.radius - slack >= least) return least;
    for (const Cluster& cluster : from.clusters) {
        if (field.at(transformPoint(across, cluster.middle)) - cluster.radius - slack >= least) continue;
        for (const Vec3& p : cluster.points) least = std::min(least, field.at(transformPoint(across, p)));
    }
    return least;
}

SelfCollision::Nearest SelfCollision::nearest(const std::vector<Mat4>& world, double within) const {
    Nearest best;
    best.distance = within;
    const size_t n = solids_.size();
    std::vector<Mat4> fromWorld(n);
    for (size_t s = 0; s < n; ++s) fromWorld[s] = undo(world[solids_[s].link]);
    // Every two links both ways round, so that each one's corners are tried against the other.
    for (size_t a = 0; a < n; ++a) {
        for (size_t b = 0; b < n; ++b) {
            if (!compared_[a * n + b]) continue;
            const double let = forgiven_[a * n + b];
            const double distance = between(a, b, fromWorld[b] * world[solids_[a].link], best.distance - let);
            if (distance < best.distance - let) best = {distance + let, solids_[a].link, solids_[b].link};
        }
    }
    return best;
}

void SelfCollision::forgive(const std::vector<Mat4>& world, double clearance) {
    const double kALittleMore = 0.0005;  // metres
    const size_t n = solids_.size();
    std::fill(forgiven_.begin(), forgiven_.end(), 0.0);
    for (size_t a = 0; a < n; ++a) {
        for (size_t b = a + 1; b < n; ++b) {
            if (!compared_[a * n + b]) continue;
            const Mat4 aToB = undo(world[solids_[b].link]) * world[solids_[a].link];
            const double distance = std::min(between(a, b, aToB, clearance), between(b, a, undo(aToB), clearance));
            if (distance < clearance) forgiven_[a * n + b] = forgiven_[b * n + a] = clearance - distance + kALittleMore;
        }
    }
}
