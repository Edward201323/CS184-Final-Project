// Keeps the arm out of itself: how near any two of its links are to touching.
// Like the table check in main.cpp, this is the project's own code.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "math3d.h"
#include "stl.h"
#include "urdf.h"

// How far each point of a box of space is from the surface of a solid, on a
// grid: positive outside the solid, negative inside it. Looking a point up is
// a handful of sums, however many triangles the solid has.
struct DistanceField {
    Vec3 low;                   // the middle of the first cell
    double cell = 0;            // the cells' size, in metres
    int nx = 0, ny = 0, nz = 0;
    std::vector<float> values;  // metres, one per cell; x runs fastest, then y, then z
    Vec3 solidLow, solidHigh;   // the box the solid just fits in

    // The distance at any point, blended from the eight cells round it. Good to
    // about one cell. The grid reaches only a few cells beyond the solid;
    // further out the answer is never more than the true distance, and is
    // short of it by a few millimetres at most for a solid the size of a link.
    double at(Vec3 p) const;
};

// Points spread over a surface, no further apart than `spacing`: every
// triangle's corners, and for a triangle with a side longer than `spacing`,
// points along its sides and across its face as well. `triangles` holds three
// corners per triangle. Points shared by neighbouring triangles come out once
// for each.
std::vector<Vec3> surfacePoints(const std::vector<Vec3>& triangles, double spacing);

// The distance field of the solid whose surface `triangles` is, with cells of
// `cell` metres. A cell the surface passes through counts as on the surface;
// one that cannot be reached from outside without crossing the surface is
// inside, so a hollow shell is solid all the way through, and a gap in the
// surface narrower than a cell does not let the outside in.
DistanceField makeDistanceField(const std::vector<Vec3>& triangles, double cell);

// The arm's links as solids, and how near they are to each other in a pose.
class SelfCollision {
public:
    // `meshes` holds every mesh file the robot's links use, by its path.
    // Two links with a joint between them are never compared: they touch at
    // the joint always, and the joint's own limits are what keep them apart.
    SelfCollision(const Robot& robot, const std::map<std::string, Mesh>& meshes);

    struct Nearest {
        double distance = 0;        // metres between the nearest two links; negative is how far one is into the other
        int linkA = -1, linkB = -1; // which two, as indices into Robot::links; -1 if none are nearer than `within`
    };
    // `world` is what forwardKinematics() gives. Distances beyond `within` are
    // not worked out: an arm that is clear by more than that is given as clear
    // by exactly that. The smaller `within` is, the less there is to work out.
    Nearest nearest(const std::vector<Mat4>& world, double within = kFar) const;

    static constexpr double kFar = 0.03;  // metres

    // Takes a pose as one the real arm can be in, so that it counts as clear
    // by `clearance`. The model is not the real arm exactly, and in a pose
    // the real arm rests in it can show two links nearer than that, or one
    // inside the other. However much nearer they are, those two links are let
    // off that much, and a little more, in every pose from now on: nearest()
    // gives their distance with it added. Asking again starts afresh.
    void forgive(const std::vector<Mat4>& world, double clearance);

    // Stops two links being compared, or lets them be again.
    void setCompared(int linkA, int linkB, bool compared);
    bool compared(int linkA, int linkB) const;
    // The links that have a solid: those with a mesh.
    std::vector<int> links() const;

private:
    struct Cluster {
        Vec3 middle;
        double radius = 0;
        std::vector<Vec3> points;
    };
    struct Solid {
        int link = -1;
        DistanceField field;
        Vec3 middle;                    // a ball round the whole link
        double radius = 0;
        std::vector<Cluster> clusters;  // points on its surface, in bunches
    };
    // The least distance from any point on solid `a` to solid `b`, or `within` if that is less.
    double between(size_t a, size_t b, const Mat4& across, double within) const;

    std::vector<Solid> solids_;
    std::vector<char> compared_;   // solids_.size() squared
    std::vector<double> forgiven_; // as many: how much nearer than they are two links may be, in metres
};
