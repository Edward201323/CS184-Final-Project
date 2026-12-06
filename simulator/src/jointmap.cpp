#include "jointmap.h"

#include <fstream>
#include <sstream>

bool loadJointMap(const std::string& path, const char* const names[6], JointMap maps[6], std::string& error) {
    const double kDegrees = 3.14159265358979323846 / 180;
    std::ifstream file(path);
    if (!file) {
        error = "cannot open the joint map " + path;
        return false;
    }
    bool found[6] = {};
    std::string line;
    for (int number = 1; std::getline(file, line); ++number) {
        std::istringstream in(line.substr(0, line.find('#')));  // '#' starts a comment
        std::string name;
        if (!(in >> name)) continue;  // blank line
        double scale = 0, offset = 0;
        int k = 0;
        while (k < 6 && name != names[k]) ++k;
        if (k == 6 || !(in >> scale >> offset)) {
            error = path + ":" + std::to_string(number) + ": expected a joint name, a scale and an offset";
            return false;
        }
        // The file is in degrees. The five arm joints arrive in radians, so
        // their scale needs no conversion; the gripper arrives as 0-1.
        maps[k].scale = k == 5 ? scale * kDegrees : scale;
        maps[k].offset = offset * kDegrees;
        found[k] = true;
    }
    for (int k = 0; k < 6; ++k) {
        if (!found[k]) {
            error = path + " has no line for " + names[k];
            return false;
        }
    }
    return true;
}
