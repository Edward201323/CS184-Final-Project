#include "kinematics.h"

std::vector<Mat4> forwardKinematics(const Robot& robot, const std::vector<double>& jointValues) {
    std::vector<Mat4> world(robot.links.size());  // the root stays at identity
    // The joints are ordered outwards from the root, so a parent is always done before its child.
    for (size_t i = 0; i < robot.joints.size(); ++i) {
        const Joint& joint = robot.joints[i];
        Mat4 motion;
        if (joint.type == JointType::Revolute) {
            motion = rotationAboutAxis(joint.axis, jointValues[i]);
        } else if (joint.type == JointType::Prismatic) {
            motion = translation(normalize(joint.axis) * jointValues[i]);
        }
        world[joint.child] = world[joint.parent] * joint.origin * motion;
    }
    return world;
}
