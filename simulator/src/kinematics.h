// Forward kinematics: joint values in, the position of every link out.
#pragma once

#include <vector>

#include "math3d.h"
#include "urdf.h"

// `jointValues[i]` belongs to `robot.joints[i]`: radians for a revolute joint,
// metres for a prismatic one, ignored for a fixed one. Returns one transform
// per link, in the order of `robot.links`, taking the link's frame to the
// world frame. The root link sits at the world origin.
std::vector<Mat4> forwardKinematics(const Robot& robot, const std::vector<double>& jointValues);
