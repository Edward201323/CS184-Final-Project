#include "urdf.h"

#include <map>
#include <sstream>

#include <tinyxml2.h>

using tinyxml2::XMLElement;

namespace {

// Reads up to three numbers from an attribute such as xyz="0 0.1 0". Returns
// `fallback` when the attribute is missing.
Vec3 readVec3(const XMLElement* element, const char* attribute, Vec3 fallback) {
    const char* text = element ? element->Attribute(attribute) : nullptr;
    if (!text) return fallback;
    Vec3 value = fallback;
    std::istringstream in(text);
    in >> value.x >> value.y >> value.z;
    return value;
}

// <origin xyz="..." rpy="..."/> as a transform; identity when the element is missing.
Mat4 readOrigin(const XMLElement* parent) {
    const XMLElement* origin = parent->FirstChildElement("origin");
    Vec3 xyz = readVec3(origin, "xyz", {0, 0, 0});
    Vec3 rpy = readVec3(origin, "rpy", {0, 0, 0});
    return translation(xyz) * rotationFromRpy(rpy.x, rpy.y, rpy.z);
}

bool readColor(const XMLElement* material, Vec3& color) {
    const XMLElement* element = material->FirstChildElement("color");
    if (!element || !element->Attribute("rgba")) return false;
    color = readVec3(element, "rgba", color);  // alpha, the fourth number, is not used
    return true;
}

std::string directoryOf(const std::string& path) {
    size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? "" : path.substr(0, slash + 1);
}

}  // namespace

int Robot::findJoint(const std::string& jointName) const {
    for (size_t i = 0; i < joints.size(); ++i) {
        if (joints[i].name == jointName) return static_cast<int>(i);
    }
    return -1;
}

bool loadUrdf(const std::string& path, Robot& robot, std::string& error) {
    tinyxml2::XMLDocument document;
    if (document.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
        error = "cannot read " + path + ": " + document.ErrorStr();
        return false;
    }
    const XMLElement* root = document.FirstChildElement("robot");
    if (!root) {
        error = path + " has no <robot> element";
        return false;
    }
    robot = Robot();
    robot.name = root->Attribute("name") ? root->Attribute("name") : "";
    const std::string folder = directoryOf(path);

    // Materials defined at the top level, which visuals refer to by name.
    std::map<std::string, Vec3> materials;
    for (const XMLElement* m = root->FirstChildElement("material"); m; m = m->NextSiblingElement("material")) {
        Vec3 color;
        if (m->Attribute("name") && readColor(m, color)) materials[m->Attribute("name")] = color;
    }

    std::map<std::string, int> linkIndex;
    for (const XMLElement* l = root->FirstChildElement("link"); l; l = l->NextSiblingElement("link")) {
        Link link;
        link.name = l->Attribute("name") ? l->Attribute("name") : "";
        if (link.name.empty() || linkIndex.count(link.name)) {
            error = "a link has no name, or two links share the name '" + link.name + "'";
            return false;
        }
        for (const XMLElement* v = l->FirstChildElement("visual"); v; v = v->NextSiblingElement("visual")) {
            const XMLElement* geometry = v->FirstChildElement("geometry");
            const XMLElement* mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
            if (!mesh || !mesh->Attribute("filename")) continue;  // boxes, cylinders and spheres are not drawn
            Visual visual;
            std::string file = mesh->Attribute("filename");
            visual.meshPath = file[0] == '/' ? file : folder + file;  // relative names are relative to the URDF
            visual.origin = readOrigin(v) * scaling(readVec3(mesh, "scale", {1, 1, 1}));
            if (const XMLElement* material = v->FirstChildElement("material")) {
                const char* name = material->Attribute("name");
                if (name) visual.material = name;
                if (!readColor(material, visual.color) && name && materials.count(name)) {
                    visual.color = materials[name];
                }
            }
            link.visuals.push_back(visual);
        }
        linkIndex[link.name] = static_cast<int>(robot.links.size());
        robot.links.push_back(link);
    }
    if (robot.links.empty()) {
        error = path + " has no links";
        return false;
    }

    std::vector<Joint> joints;
    std::vector<int> jointAbove(robot.links.size(), -1);  // for each link, the joint it is the child of
    for (const XMLElement* j = root->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint")) {
        Joint joint;
        joint.name = j->Attribute("name") ? j->Attribute("name") : "";
        const std::string type = j->Attribute("type") ? j->Attribute("type") : "";
        if (type == "revolute" || type == "continuous") {
            joint.type = JointType::Revolute;
        } else if (type == "prismatic") {
            joint.type = JointType::Prismatic;
        } else if (type == "fixed") {
            joint.type = JointType::Fixed;
        } else {
            error = "joint '" + joint.name + "' has unsupported type '" + type + "'";
            return false;
        }
        const XMLElement* parent = j->FirstChildElement("parent");
        const XMLElement* child = j->FirstChildElement("child");
        const char* parentName = parent ? parent->Attribute("link") : nullptr;
        const char* childName = child ? child->Attribute("link") : nullptr;
        if (!parentName || !childName || !linkIndex.count(parentName) || !linkIndex.count(childName)) {
            error = "joint '" + joint.name + "' does not name two existing links";
            return false;
        }
        joint.parent = linkIndex[parentName];
        joint.child = linkIndex[childName];
        if (jointAbove[joint.child] != -1) {
            error = "link '" + std::string(childName) + "' is the child of two joints";
            return false;
        }
        joint.origin = readOrigin(j);
        joint.axis = readVec3(j->FirstChildElement("axis"), "xyz", {1, 0, 0});
        if (const XMLElement* limit = j->FirstChildElement("limit")) {
            joint.lower = limit->DoubleAttribute("lower", 0);
            joint.upper = limit->DoubleAttribute("upper", 0);
        }
        jointAbove[joint.child] = static_cast<int>(joints.size());
        joints.push_back(joint);
    }

    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (jointAbove[i] != -1) continue;
        if (robot.root != -1) {
            error = "links '" + robot.links[robot.root].name + "' and '" + robot.links[i].name +
                    "' are both roots; a robot needs exactly one";
            return false;
        }
        robot.root = static_cast<int>(i);
    }
    if (robot.root == -1) {
        error = "the joints form a loop: no link is a root";
        return false;
    }

    // Order the joints outwards from the root, so one pass over them places
    // every link after its parent.
    std::vector<int> reached = {robot.root};
    for (size_t next = 0; next < reached.size(); ++next) {
        for (const Joint& joint : joints) {
            if (joint.parent == reached[next]) {
                robot.joints.push_back(joint);
                reached.push_back(joint.child);
            }
        }
    }
    if (robot.joints.size() != joints.size()) {
        error = "some joints are not connected to the root link '" + robot.links[robot.root].name + "'";
        return false;
    }
    return true;
}
