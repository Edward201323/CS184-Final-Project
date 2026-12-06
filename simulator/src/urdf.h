// URDF robot description loader: links, their visual meshes, and the joints between them.
#pragma once

#include <string>
#include <vector>

#include "math3d.h"

struct Visual {
    Mat4 origin;           // mesh frame -> link frame (includes the mesh's scale)
    std::string meshPath;  // absolute, or relative to the working directory
    Vec3 color{0.7, 0.7, 0.7};
    std::string material;  // the material's name, or empty
};

struct Link {
    std::string name;
    std::vector<Visual> visuals;
};

enum class JointType { Fixed, Revolute, Prismatic };

struct Joint {
    std::string name;
    JointType type = JointType::Fixed;
    int parent = -1, child = -1;  // indices into Robot::links
    Mat4 origin;                  // child frame -> parent frame when the joint is at 0
    Vec3 axis{1, 0, 0};           // in the child frame
    double lower = 0, upper = 0;  // limits: radians, or metres for a prismatic joint
};

struct Robot {
    std::string name;
    std::vector<Link> links;
    std::vector<Joint> joints;  // ordered so that a joint's parent link is placed before its child
    int root = -1;              // the one link that is no joint's child

    int findJoint(const std::string& jointName) const;  // -1 if there is none
};

// Returns false and fills `error` if the file is missing or is not a usable URDF.
bool loadUrdf(const std::string& path, Robot& robot, std::string& error);
