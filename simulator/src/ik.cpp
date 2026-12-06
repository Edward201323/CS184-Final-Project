#include "ik.h"

#include <algorithm>
#include <cmath>

#include "kinematics.h"

namespace {

const double kCloseEnough = 1e-4;  // metres: stop when the tip is this near the target
const double kLongestPull = 0.03;  // metres: the furthest the tip is asked to move in one step
const double kBiggestTurn = 0.15;  // radians: the most any joint turns in one step
const double kDamping = 0.02;      // metres per radian; larger is steadier near full stretch, and slower
const double kCentring = 0.004;     // how much of the way to the middle of its travel a joint drifts per step, where that is free

Vec3 positionOf(const Mat4& transform) {
    return {transform.at(0, 3), transform.at(1, 3), transform.at(2, 3)};
}

// A direction given in a link's frame, in the world frame.
Vec3 rotate(const Mat4& m, Vec3 v) {
    return {m.at(0, 0) * v.x + m.at(0, 1) * v.y + m.at(0, 2) * v.z, m.at(1, 0) * v.x + m.at(1, 1) * v.y + m.at(1, 2) * v.z,
            m.at(2, 0) * v.x + m.at(2, 1) * v.y + m.at(2, 2) * v.z};
}

// Solves the three-by-three system A y = b by Cramer's rule. A is symmetric
// and, with the damping on its diagonal, never singular.
Vec3 solve3(const double a[3][3], Vec3 b) {
    const double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                       a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    const double x = b.x * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (b.y * a[2][2] - a[1][2] * b.z) +
                     a[0][2] * (b.y * a[2][1] - a[1][1] * b.z);
    const double y = a[0][0] * (b.y * a[2][2] - a[1][2] * b.z) - b.x * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                     a[0][2] * (a[1][0] * b.z - b.y * a[2][0]);
    const double z = a[0][0] * (a[1][1] * b.z - b.y * a[2][1]) - a[0][1] * (a[1][0] * b.z - b.y * a[2][0]) +
                     b.x * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    return {x / det, y / det, z / det};
}

}  // namespace

double solveIk(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
               Vec3 target, int iterations, const IkDepth& depth) {
    const size_t n = chain.size();
    std::vector<Vec3> columns(n);  // the Jacobian: how the tip moves per radian of each joint
    std::vector<double> turns(n);
    std::vector<bool> held(n);     // against its limit and asked to go further: left out of this step

    for (int iteration = 0; iteration < iterations; ++iteration) {
        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        const Vec3 tip = positionOf(world[tipLink]);
        Vec3 pull = target - tip;
        const double miss = length(pull);
        if (miss < kCloseEnough) return miss;
        if (miss > kLongestPull) pull = pull * (kLongestPull / miss);  // one small step at a time

        // Turning a joint swings the tip around the joint's axis: the tip
        // moves along (axis) x (tip - a point on the axis).
        for (size_t c = 0; c < n; ++c) {
            const Joint& joint = robot.joints[chain[c].joint];
            const Mat4& frame = world[joint.child];  // the axis is fixed in the child link's frame
            columns[c] = cross(rotate(frame, normalize(joint.axis)), tip - positionOf(frame));
        }

        std::fill(held.begin(), held.end(), false);
        // At most twice: once with every joint, and again without any that turned out to be held.
        for (int pass = 0; pass < 2; ++pass) {
            // Damped least squares: turns = J^T (J J^T + damping^2 I)^-1 pull.
            double a[3][3] = {{kDamping * kDamping, 0, 0}, {0, kDamping * kDamping, 0}, {0, 0, kDamping * kDamping}};
            for (size_t c = 0; c < n; ++c) {
                if (held[c]) continue;
                const double v[3] = {columns[c].x, columns[c].y, columns[c].z};
                for (int row = 0; row < 3; ++row) {
                    for (int column = 0; column < 3; ++column) a[row][column] += v[row] * v[column];
                }
            }
            const Vec3 y = solve3(a, pull);
            // Four joints place a point that needs only three numbers, so there are
            // turns that leave the tip where it is and only change the arm's shape.
            // Use that freedom to drift every joint towards the middle of its travel,
            // away from its limits: take the drift wanted, and remove from it whatever
            // part would move the tip (drift - J^T (J J^T + damping^2 I)^-1 J drift).
            Vec3 tipDrift;
            for (size_t c = 0; c < n; ++c) {
                if (held[c]) continue;
                const double drift = kCentring * ((chain[c].lower + chain[c].upper) / 2 - jointValues[chain[c].joint]);
                tipDrift = tipDrift + columns[c] * drift;
            }
            const Vec3 undo = solve3(a, tipDrift);
            bool newlyHeld = false;
            for (size_t c = 0; c < n; ++c) {
                const double drift = kCentring * ((chain[c].lower + chain[c].upper) / 2 - jointValues[chain[c].joint]);
                turns[c] = held[c] ? 0 : dot(columns[c], y) + drift - dot(columns[c], undo);
                const double value = jointValues[chain[c].joint];
                const bool pushingOut = (value <= chain[c].lower + 1e-9 && turns[c] < 0) ||
                                        (value >= chain[c].upper - 1e-9 && turns[c] > 0);
                if (pushingOut && !held[c]) held[c] = newlyHeld = true;
            }
            if (!newlyHeld) break;
        }

        // Keep the step small, so the straight-line guess the Jacobian makes stays a good one.
        double biggest = 0;
        for (size_t c = 0; c < n; ++c) biggest = std::max(biggest, std::fabs(turns[c]));
        const double shrink = biggest > kBiggestTurn ? kBiggestTurn / biggest : 1;
        // A joint stopped at its limit part-way through a step, or held back from
        // something solid, can turn a good step into one that leaves the tip further
        // away. So a step is only taken if the tip ends no further from the target;
        // if not, half of it is tried, and half again. If none helps, this is as
        // near as the solver gets from here.
        const double depthNow = depth ? depth(jointValues) : 0;
        bool stepped = false;
        for (double part = shrink; part > shrink / 10 && !stepped; part /= 2) {
            std::vector<double> next = jointValues;
            for (size_t c = 0; c < n; ++c) {
                if (held[c]) continue;
                double& value = next[chain[c].joint];
                value = std::min(std::max(value + turns[c] * part, chain[c].lower), chain[c].upper);
            }
            if (depth) {
                // Not into anything solid. A step is fine if it leaves the arm clear, or
                // at least no deeper in than it already was, so an arm that starts
                // inside something can always come out.
                auto fine = [&](const std::vector<double>& values) {
                    const double then = depth(values);
                    return then <= 0 || then <= depthNow;
                };
                if (!fine(next)) {
                    // Keep the turns that are fine by themselves, one joint after another:
                    // the arm slides along the surface instead of stopping dead.
                    std::vector<double> kept = jointValues;
                    for (size_t c = 0; c < n; ++c) {
                        const int joint = chain[c].joint;
                        kept[joint] = next[joint];
                        if (!fine(kept)) kept[joint] = jointValues[joint];
                    }
                    next = kept;
                }
            }
            if (length(target - positionOf(forwardKinematics(robot, next)[tipLink])) <= miss) {
                jointValues = next;
                stepped = true;
            }
        }
        if (!stepped) return miss;
    }
    return length(target - positionOf(forwardKinematics(robot, jointValues)[tipLink]));
}

double solveIkAnywhere(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
                       Vec3 target, int tries, const IkDepth& depth) {
    std::vector<double> best = jointValues;
    double bestMiss = solveIk(robot, best, chain, tipLink, target, 300, depth);
    // The same starting shapes every time: each joint somewhere along its
    // travel, at spots spread evenly by a different stride for each joint.
    const double strides[4] = {0.6180339887, 0.7548776662, 0.5698402910, 0.8191725134};
    for (int attempt = 0; attempt < tries && bestMiss >= kCloseEnough * 10; ++attempt) {
        std::vector<double> values = jointValues;
        for (size_t c = 0; c < chain.size(); ++c) {
            double along = 0.5 + (attempt + 1) * strides[c % 4];
            along -= std::floor(along);
            values[chain[c].joint] = chain[c].lower + along * (chain[c].upper - chain[c].lower);
        }
        const double miss = solveIk(robot, values, chain, tipLink, target, 300, depth);
        if (depth && depth(values) > 0) continue;  // a shape that is inside something solid is no answer
        if (miss < bestMiss) bestMiss = miss, best = values;
    }
    jointValues = best;
    return bestMiss;
}
