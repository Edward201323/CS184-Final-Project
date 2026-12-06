// The table that matches measured joint values to the model's joint angles.
#pragma once

#include <string>

// How one streamed value becomes one URDF joint value: urdf = offset + scale * streamed.
// The units are the streamer's and the URDF's: radians in and out for the five
// arm joints; 0-1 in and radians out for the gripper.
struct JointMap {
    int joint = -1;  // index into Robot::joints
    double scale = 1, offset = 0;
};

// Reads `scale` and `offset` for the six joints named in `names` from a text
// file with one "joint scale offset" line each, in degrees (see
// simulator/joint_map.txt). `maps[k]` belongs to `names[k]`. Returns false and
// fills `error` if the file is missing, a line is malformed or a joint is absent.
bool loadJointMap(const std::string& path, const char* const names[6], JointMap maps[6], std::string& error);
