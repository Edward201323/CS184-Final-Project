// Inverse kinematics: where the gripper should be in, joint values out.
// The reverse of kinematics.h, and like it the project's own code.
#pragma once

#include <functional>
#include <vector>

#include "math3d.h"
#include "urdf.h"

// One joint the solver may turn, and how far it may go.
struct IkJoint {
    int joint = -1;               // index into Robot::joints; must be a revolute joint
    double lower = 0, upper = 0;  // radians
};

// Turns the joints in `chain` so that the origin of link `tipLink` moves
// towards `target` (world frame, metres), and returns how far from it the tip
// ends up, in metres. `jointValues` is laid out as for forwardKinematics():
// it is where the search starts from, and it holds the answer afterwards.
// Joints not in `chain` are left alone.
//
// The method is damped least squares on the Jacobian, repeated in small
// steps. Each step asks: for a small turn of each joint, which way does the
// tip move? (That table of directions is the Jacobian.) It then picks the
// smallest set of turns that moves the tip towards the target. The damping
// keeps the turns small where the arm is nearly straight and no turn helps
// much, so a target out of reach makes the arm stretch towards it instead of
// thrashing. A joint against its limit and asked to go further is left out
// of the step, and the others make up for it as far as they can. Where the
// arm could hold the tip still in more than one shape, each step also eases
// the joints towards the middle of their travel, away from their limits.
//
// It stops when the tip is within a tenth of a millimetre, or after
// `iterations` steps. Starting from a nearby pose, as when a target is
// dragged about, a handful of steps is enough.
//
// `depth`, if given, says how far into something solid a set of joint values
// puts the arm, in metres: zero or less when it is clear. The solver then
// takes no step that leaves the arm deeper in than it was and deeper than
// zero: where a whole step would, it keeps only the joints' turns that do not.
using IkDepth = std::function<double(const std::vector<double>&)>;
double solveIk(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
               Vec3 target, int iterations = 30, const IkDepth& depth = nullptr);

// The same, for a target that may be far from where the arm is. solveIk()
// only ever improves on the shape it starts in, and can end up with a joint
// against its limit and the target still out of reach though another shape
// of the arm would reach it. This tries from where the arm is and then, if
// that falls short, from up to `tries` other starting shapes, and keeps the
// answer that gets nearest. The answer can be a quite different shape of the
// arm from the one it started in.
double solveIkAnywhere(const Robot& robot, std::vector<double>& jointValues, const std::vector<IkJoint>& chain, int tipLink,
                       Vec3 target, int tries = 16, const IkDepth& depth = nullptr);
