// SO-101 Simulator: draws the arm and moves it with the joint
// angles that arrive on the streamer's UDP socket.
#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>
#include <mach-o/dyld.h>

#include "ik.h"
#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "png.h"
#include "process.h"
#include "renderer.h"
#include "selfcollision.h"
#include "shapes.h"
#include "stl.h"
#include "udp.h"
#include "ui.h"
#include "urdf.h"
#include "video.h"

namespace {

const double kPi = 3.14159265358979323846;
const double kDegrees = kPi / 180;  // multiply degrees by this to get radians

// The fields of a datagram after `seq` and `t`, in order. The URDF's moving
// joints have the same names.
const char* const kStreamJoints[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                      "wrist_flex",   "wrist_roll",    "gripper"};

struct Options {
    std::string urdf = DEFAULT_URDF;
    std::string jointMap = DEFAULT_JOINT_MAP;
    std::string font = DEFAULT_FONT;
    std::string streamerDir = DEFAULT_STREAMER_DIR;  // where stream_angles.py and recordings/ are
    bool live = false;        // --live: start following the arm at once
    std::string play;         // --play NAME: start playing this recording at once
    std::vector<std::pair<double, double>> clicks;  // --click X Y: pretend mouse clicks, for testing the menu
    double scroll = 0;        // --scroll N: pretend the wheel was turned this many notches over the list
    std::string type;         // --type TEXT: pretend this was typed, then Enter, after the pretend clicks
    std::vector<std::array<double, 4>> drags;  // --drag X0 Y0 X1 Y1: pretend drags of the mouse, after the pretend clicks
    std::string press;        // --press KEYS: pretend these shortcut keys were pressed, after the pretend clicks
    std::string script;       // --do STEPS: a list of pretend inputs and checks, for testing the menu
    std::string frameLog;     // --frame-log FILE: write every frame's timing to this file
    std::string screenshots;  // --screenshots DIR: where the P key saves its pictures
    std::string videos;       // --videos DIR: where the V key saves its films
    int port = 18400;
    bool fixedPose = false;
    double pose[6] = {};                  // in datagram units: radians, gripper 0-1
    double azimuth = -55, elevation = 17;  // camera direction, degrees
    std::string screenshot;
    double after = 0;
    bool placed = false;       // --camera given
    double camera[7] = {};     // eye x y z, looked-at point x y z, vertical field of view in degrees
    bool dumpFk = false;
    int checkIk = 0;           // --check-ik N: try the inverse kinematics on N random poses and quit
    std::string checkTable;    // --check-table FILE: say whether a recording ever puts the arm into the table, and quit
    std::string checkSelf;     // --check-self FILE: say whether a recording ever puts the arm into itself, and quit
};

const char* const kUsage =
    "Usage: simulator [options]\n"
    "  (no options)             draw the arm and move it from the socket; pick a source from the menu\n"
    "                           (W A S D or the arrow keys move the camera, dragging the mouse turns it;\n"
    "                           R, 1, 2, 3 pick a view, P saves a picture, Space plays or pauses, Esc quits)\n"
    "  --live                   start following the real arm at once, as the menu's Live arm button does\n"
    "  --play NAME              start playing streamer/recordings/NAME.txt at once, as clicking it does\n"
    "  --port N                 UDP port on 127.0.0.1 to listen on (default 18400)\n"
    "  --pose P L E W R G       hold one pose and ignore the socket: shoulder pan, shoulder lift,\n"
    "                           elbow flex, wrist flex, wrist roll in degrees, then gripper 0-1\n"
    "  --view AZIMUTH ELEVATION where the camera starts, in degrees around and above the arm (default -55 17)\n"
    "  --screenshot FILE.png    save one frame and quit\n"
    "  --after SECONDS          with --screenshot: run this long first\n"
    "  --camera EX EY EZ LX LY LZ FOV  put the camera at E looking at L, in metres, with this vertical\n"
    "                           field of view in degrees (for matching a photo); overrides --view\n"
    "  --click X Y              pretend the mouse was clicked there (window points); may be given several\n"
    "                           times, and the clicks then come 1.5 seconds apart. For testing the menu\n"
    "  --type TEXT              pretend TEXT was typed, then Enter, once the pretend clicks are done. In it\n"
    "                           \"<\" is Backspace, \"^\" is select all, \"[\" is the left arrow and \"{\" is\n"
    "                           Shift with the left arrow. For testing the menu\n"
    "  --scroll N               pretend the mouse wheel was turned N notches over the list of recordings\n"
    "                           (negative scrolls down). For testing the menu\n"
    "  --drag X0 Y0 X1 Y1       pretend the mouse was pressed at the first point, dragged to the second over a\n"
    "                           second or so, and let go; may be given several times. Comes after the pretend\n"
    "                           clicks. For testing the gripper target\n"
    "  --press KEYS             pretend these shortcut keys were pressed, 1.5 seconds apart, once the pretend\n"
    "                           clicks and drags are done: r 1 2 3 p and the space as themselves, P for Shift-P,\n"
    "                           \"<\" for Delete, \"!\" for Enter, \"~\" for Esc. For testing the menu\n"
    "  --do \"STEP; STEP; ...\"   work the menu from a list of steps, a quarter of a second apart, for testing:\n"
    "                             click-on LABEL   click the button, row, tick box or section with that label\n"
    "                             slide LABEL F    drag that slider to F, from 0 to 1\n"
    "                             seek F           drag the playback bar to F, from 0 to 1\n"
    "                             key NAME         space, delete, enter, esc, r, 1, 2, 3, p or P (Shift-P)\n"
    "                             focus N          give text box N the keyboard (1 new name, 2 rename)\n"
    "                             type TEXT        type TEXT; the special characters are those of --type\n"
    "                             click X Y        press the mouse at that point of the window\n"
    "                             drag X0 Y0 X1 Y1 press there, drag to the second point, let go\n"
    "                             dragball DX DY   drag the gripper's ball that far across the window\n"
    "                             scroll N         turn the wheel N notches over the list\n"
    "                             wait SECONDS     do nothing for that long\n"
    "                             state FILE       write what the menu shows and holds to FILE\n"
    "                             shot FILE.png    save a picture of the whole window\n"
    "                             close            close the window, as its red button does\n"
    "                             quit             stop at once\n"
    "  --frame-log FILE.csv     write one line per frame: when it started, how long it lasted, how long the\n"
    "                           program worked on it, and the age of the sample it drew\n"
    "  --screenshots DIR        where the P key saves its pictures (default: screenshots/ in the project folder)\n"
    "  --videos DIR             where the V key saves its films of the window (default: videos/ in the project folder)\n"
    "  --streamer DIR           folder holding stream_angles.py, drive_arm.py and recordings/\n"
    "  --dump-fk                print every link's transform for the pose and quit (no window)\n"
    "  --check-table FILE       say whether a recording ever puts the model of the arm into the table, and how\n"
    "                           far, and quit (no window). FILE is a recording's file, or its name\n"
    "  --check-self FILE        the same, for one part of the arm going into another\n"
    "  --check-ik N             try the inverse kinematics on N random poses, say how close it gets, and quit\n"
    "                           (no window)\n"
    "  --urdf FILE              robot description to load\n"
    "  --joint-map FILE         table matching measured values to the model's joints (default simulator/joint_map.txt)\n";

bool parseOptions(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        int left = argc - i - 1;  // arguments after this one
        if (flag == "--port" && left >= 1) {
            options.port = std::atoi(argv[++i]);
        } else if (flag == "--pose" && left >= 6) {
            options.fixedPose = true;
            for (int k = 0; k < 6; ++k) options.pose[k] = std::atof(argv[++i]) * (k < 5 ? kDegrees : 1);
        } else if (flag == "--view" && left >= 2) {
            options.azimuth = std::atof(argv[++i]);
            options.elevation = std::atof(argv[++i]);
        } else if (flag == "--screenshot" && left >= 1) {
            options.screenshot = argv[++i];
        } else if (flag == "--camera" && left >= 7) {
            options.placed = true;
            for (double& value : options.camera) value = std::atof(argv[++i]);
        } else if (flag == "--after" && left >= 1) {
            options.after = std::atof(argv[++i]);
        } else if (flag == "--dump-fk") {
            options.dumpFk = true;
        } else if (flag == "--check-table" && left >= 1) {
            options.checkTable = argv[++i];
        } else if (flag == "--check-self" && left >= 1) {
            options.checkSelf = argv[++i];
        } else if (flag == "--check-ik" && left >= 1) {
            options.checkIk = std::atoi(argv[++i]);
        } else if (flag == "--urdf" && left >= 1) {
            options.urdf = argv[++i];
        } else if (flag == "--joint-map" && left >= 1) {
            options.jointMap = argv[++i];
        } else if (flag == "--live") {
            options.live = true;
        } else if (flag == "--play" && left >= 1) {
            options.play = argv[++i];
        } else if (flag == "--click" && left >= 2) {
            const double x = std::atof(argv[++i]);
            options.clicks.push_back({x, std::atof(argv[++i])});
        } else if (flag == "--type" && left >= 1) {
            options.type = argv[++i];
        } else if (flag == "--drag" && left >= 4) {
            std::array<double, 4> drag{};
            for (double& value : drag) value = std::atof(argv[++i]);
            options.drags.push_back(drag);
        } else if (flag == "--press" && left >= 1) {
            options.press = argv[++i];
        } else if (flag == "--do" && left >= 1) {
            options.script = argv[++i];
        } else if (flag == "--frame-log" && left >= 1) {
            options.frameLog = argv[++i];
        } else if (flag == "--screenshots" && left >= 1) {
            options.screenshots = argv[++i];
        } else if (flag == "--videos" && left >= 1) {
            options.videos = argv[++i];
        } else if (flag == "--scroll" && left >= 1) {
            options.scroll = std::atof(argv[++i]);
        } else if (flag == "--streamer" && left >= 1) {
            options.streamerDir = argv[++i];
        } else {
            std::fputs(kUsage, flag == "--help" || flag == "-h" ? stdout : stderr);
            return false;
        }
    }
    return true;
}

double unixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// How shiny each of the URDF's materials is. The URDF gives only their colour.
double roughnessOf(const std::string& material) {
    if (material == "sts3215") return 0.30;  // servo cases: smooth moulded plastic
    return 0.52;                             // 3D-printed parts: a satin finish
}

// How long a recording lasts, in seconds: the time of its last sample less
// that of its first. 0 if it cannot be read or holds no samples.
double recordingSeconds(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    // The second field of a sample's line is its time.
    auto timeOf = [](const std::string& line, double& t) {
        return !line.empty() && line[0] != '#' && std::sscanf(line.c_str(), "%*s %lf", &t) == 1;
    };
    std::string line;
    double first = 0, last = 0;
    bool found = false;
    while (!found && std::getline(file, line)) found = timeOf(line, first);
    if (!found) return 0;
    // The last sample is at the very end: only the file's last kilobyte is read for it.
    file.clear();
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg(), from = std::max<std::streamoff>(0, size - 1024);
    file.seekg(from);
    if (from > 0) std::getline(file, line);  // what is left of a line that began before this
    last = first;
    while (std::getline(file, line)) timeOf(line, last);
    return std::max(0.0, last - first);
}

// Seconds as minutes and seconds, the way a player shows them: 0:07, 1:25.
std::string clockTime(double seconds) {
    const int whole = static_cast<int>(std::max(0.0, seconds));
    char words[32];
    std::snprintf(words, sizeof words, "%d:%02d", whole / 60, whole % 60);
    return words;
}

// How far the mouse wheel or trackpad has been scrolled and not yet used, in wheel notches; up is positive.
double g_scrolled = 0;

void onScroll(GLFWwindow*, double, double vertical) {
    g_scrolled += vertical;
}

// The keys pressed and not yet used, in order, for a name being written in the
// menu: characters typed, and the keys that edit (arrows, Backspace, Cmd-A and so on).
std::vector<KeyPress> g_presses;
bool g_enter = false, g_escape = false;
bool g_editing = false;  // a name is being typed: keys are for that, not for the camera or quitting
// Shortcut keys pressed and not yet used: the key, and whether Shift was held with it.
std::vector<std::pair<int, bool>> g_shortcuts;

void onCharacter(GLFWwindow*, unsigned int character) {
    if (character >= 32 && character <= 126) g_presses.push_back({Key::Type, false, false, static_cast<char>(character)});
}

void onKey(GLFWwindow* window, int key, int, int action, int modifiers) {
    if (action == GLFW_RELEASE) return;
    // Editing keys, which also repeat while held down.
    const bool shift = modifiers & GLFW_MOD_SHIFT, option = modifiers & GLFW_MOD_ALT;
    const bool command = modifiers & (GLFW_MOD_SUPER | GLFW_MOD_CONTROL);
    if (key == GLFW_KEY_LEFT) g_presses.push_back({command ? Key::Home : Key::Left, shift, option});
    if (key == GLFW_KEY_RIGHT) g_presses.push_back({command ? Key::End : Key::Right, shift, option});
    if (key == GLFW_KEY_HOME || key == GLFW_KEY_UP) g_presses.push_back({Key::Home, shift});
    if (key == GLFW_KEY_END || key == GLFW_KEY_DOWN) g_presses.push_back({Key::End, shift});
    if (key == GLFW_KEY_BACKSPACE) g_presses.push_back({Key::Backspace, false, option});
    if (key == GLFW_KEY_DELETE) g_presses.push_back({Key::Delete, false, option});
    if (command && key == GLFW_KEY_A) g_presses.push_back({Key::SelectAll});
    if (command && key == GLFW_KEY_C) g_presses.push_back({Key::Copy});
    if (command && key == GLFW_KEY_X) g_presses.push_back({Key::Cut});
    if (command && key == GLFW_KEY_V) {
        // Pasting is typing whatever is on the clipboard.
        if (const char* pasted = glfwGetClipboardString(window)) {
            for (const char* c = pasted; *c; ++c) g_presses.push_back({Key::Type, false, false, *c});
        }
    }
    if (action != GLFW_PRESS) return;
    if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) g_enter = true;
    // While a name is being typed every key belongs to that, and Escape leaves it.
    if (g_editing) {
        if (key == GLFW_KEY_ESCAPE) g_escape = true;
        return;
    }
    // Otherwise these are shortcuts; the frame loop decides what each one does.
    if (command) return;  // Cmd-Q and the like are not ours
    if (key == GLFW_KEY_KP_ENTER) key = GLFW_KEY_ENTER;
    if (key == GLFW_KEY_BACKSPACE) key = GLFW_KEY_DELETE;
    for (int shortcut : {GLFW_KEY_ESCAPE, GLFW_KEY_ENTER, GLFW_KEY_SPACE, GLFW_KEY_DELETE, GLFW_KEY_R, GLFW_KEY_P,
                         GLFW_KEY_1, GLFW_KEY_2, GLFW_KEY_3, GLFW_KEY_V}) {
        if (key == shortcut) g_shortcuts.push_back({key, shift});
    }
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    // As an app, started from the Finder, two things differ from a terminal.
    // The project folder may not be where it was when this was built, so the
    // model, the font and the joint map that come inside the app are used if
    // the project's own are not there. And there is no shell to have put the
    // right Python first, so the scripts' "python3" would be the one that
    // comes with macOS, which has no LeRobot: put the one this was built with first.
    {
        char path[4096];
        uint32_t size = sizeof path;
        std::error_code failed;
        if (_NSGetExecutablePath(path, &size) == 0) {
            const std::filesystem::path inside = std::filesystem::canonical(path, failed).parent_path().parent_path() / "Resources";
            auto fallBack = [&](std::string& file, const char* bundled) {
                if (!std::filesystem::exists(file, failed) && std::filesystem::exists(inside / bundled, failed)) file = (inside / bundled).string();
            };
            fallBack(options.urdf, "model/so101_new_calib.urdf");
            fallBack(options.jointMap, "joint_map.txt");
            fallBack(options.font, "assets/font.pgm");
        }
        const std::string python = DEFAULT_PYTHON_DIR, paths = std::getenv("PATH") ? std::getenv("PATH") : "";
        if (!python.empty() && (":" + paths + ":").find(":" + python + ":") == std::string::npos) {
            setenv("PATH", (python + ":" + paths).c_str(), 1);
        }
    }
    if (!parseOptions(argc, argv, options)) return 2;
    // Writing to a streamer that has just exited must be an error to handle, not the end of the simulator.
    std::signal(SIGPIPE, SIG_IGN);

    std::string error;
    Robot robot;
    if (!loadUrdf(options.urdf, robot, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }

    // Find the URDF joint each streamed value drives.
    JointMap maps[6];
    for (int k = 0; k < 6; ++k) {
        maps[k].joint = robot.findJoint(kStreamJoints[k]);
        if (maps[k].joint < 0) {
            std::fprintf(stderr, "%s has no joint named '%s'\n", options.urdf.c_str(), kStreamJoints[k]);
            return 1;
        }
    }
    // What turns a measured value into the model's joint angle: a scale (its
    // sign is the joint's direction) and an offset (where its zero is), kept in
    // a text file so they can be changed without rebuilding.
    if (!loadJointMap(options.jointMap, kStreamJoints, maps, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }

    // Live samples, replayed samples and --pose all go through this one function.
    std::vector<double> jointValues(robot.joints.size(), 0.0);
    auto applySample = [&](const double streamed[6]) {
        for (int k = 0; k < 6; ++k) jointValues[maps[k].joint] = maps[k].offset + maps[k].scale * streamed[k];
    };
    Sample sample;
    std::copy(options.pose, options.pose + 6, sample.values);
    applySample(sample.values);

    if (options.dumpFk) {
        std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        for (size_t i = 0; i < robot.links.size(); ++i) {
            std::printf("%s\n", robot.links[i].name.c_str());
            for (int row = 0; row < 4; ++row) {
                std::printf("%.9f %.9f %.9f %.9f\n", world[i].at(row, 0), world[i].at(row, 1), world[i].at(row, 2),
                            world[i].at(row, 3));
            }
        }
        return 0;
    }

    // Inverse kinematics moves the point between the gripper's jaws, which
    // the URDF marks with a link of its own, by turning the four joints that
    // carry it about. Wrist roll only spins the gripper on the spot, and the
    // sixth joint is the jaw, so neither is the solver's to turn.
    int tipLink = -1;
    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (robot.links[i].name == "gripper_frame_link") tipLink = static_cast<int>(i);
    }
    const int kIkJoints = 4;  // shoulder pan, shoulder lift, elbow flex, wrist flex: the first four streamed values

    if (options.checkIk > 0) {
        if (tipLink < 0) {
            std::fprintf(stderr, "%s has no link named gripper_frame_link to aim with.\n", options.urdf.c_str());
            return 1;
        }
        // A target that can certainly be reached is one the arm is already at: put
        // the arm in a random pose, note where the gripper is, move the arm to
        // another random pose, and ask for the first place back.
        std::vector<IkJoint> chain;
        for (int k = 0; k < kIkJoints; ++k) {
            const Joint& joint = robot.joints[maps[k].joint];
            chain.push_back({maps[k].joint, joint.lower, joint.upper});
        }
        unsigned long long state = 184;  // the same poses every run
        auto random01 = [&]() {
            state = state * 6364136223846793005ULL + 1442695040888963407ULL;
            return static_cast<double>(state >> 11) / 9007199254740992.0;
        };
        auto randomPose = [&]() {
            std::vector<double> values(robot.joints.size(), 0.0);
            for (const IkJoint& j : chain) values[j.joint] = j.lower + random01() * (j.upper - j.lower);
            return values;
        };
        auto tipOf = [&](const std::vector<double>& values) {
            const Mat4 tip = forwardKinematics(robot, values)[tipLink];
            return Vec3{tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
        };
        auto insideLimits = [&](const std::vector<double>& values) {
            for (const IkJoint& j : chain) {
                if (values[j.joint] < j.lower - 1e-9 || values[j.joint] > j.upper + 1e-9) return false;
            }
            return true;
        };
        const int trials = options.checkIk;

        // 1. Following a target as it moves, which is what dragging it is. The
        // target travels along a path the arm can certainly follow: the path
        // the gripper takes when the joints go steadily from one random pose to
        // another, cut into steps of a few millimetres. The solver gets a few
        // steps for each, as it does for each frame, and never sees the joint
        // values the path was made from.
        int followed = 0;
        double worstOnPath = 0;
        for (int trial = 0; trial < trials; ++trial) {
            const std::vector<double> from = randomPose(), to = randomPose();
            std::vector<double> values = from, along = from;
            double worstHere = 0;
            const int steps = 400;
            for (int step = 1; step <= steps; ++step) {
                for (const IkJoint& j : chain) along[j.joint] = from[j.joint] + (to[j.joint] - from[j.joint]) * step / steps;
                worstHere = std::max(worstHere, solveIk(robot, values, chain, tipLink, tipOf(along), 12));
                if (!insideLimits(values)) {
                    std::fprintf(stderr, "A joint was left outside its limits.\n");
                    return 1;
                }
            }
            if (worstHere < 1e-3) ++followed;
            worstOnPath = std::max(worstOnPath, worstHere);
        }
        std::printf("Inverse kinematics, %d random trials of each kind. No joint ever left its limits.\n", trials);
        std::printf("  Following a moving target: stayed within 1 mm all the way in %d (%.1f%%); furthest behind %.1f mm\n",
                    followed, 100.0 * followed / trials, worstOnPath * 1000);

        // 2. A target far from where the arm is, in one go: harder, because the
        // solver only ever improves on the shape it starts in and can run a
        // joint into its limit on the way. Trying from other starting shapes
        // as well is what the menu does when a drag is let go short of its target.
        int solved = 0, solvedAnywhere = 0;
        for (int trial = 0; trial < trials; ++trial) {
            const Vec3 target = tipOf(randomPose());
            const std::vector<double> start = randomPose();
            std::vector<double> values = start;
            if (solveIk(robot, values, chain, tipLink, target, 300) < 1e-3) ++solved;
            std::vector<double> again = start;
            if (solveIkAnywhere(robot, again, chain, tipLink, target) < 1e-3) ++solvedAnywhere;
            if (!insideLimits(values) || !insideLimits(again)) {
                std::fprintf(stderr, "A joint was left outside its limits.\n");
                return 1;
            }
        }
        std::printf("  Jumping to a far-off target: within 1 mm in %d (%.1f%%) from the starting shape alone,\n"
                    "  and in %d (%.1f%%) when other starting shapes are tried as well\n",
                    solved, 100.0 * solved / trials, solvedAnywhere, 100.0 * solvedAnywhere / trials);
        return followed >= 0.9 * trials && solvedAnywhere >= 0.98 * trials ? 0 : 1;
    }

    // Read every mesh once, however many links use it.
    std::map<std::string, Mesh> meshFiles;
    size_t triangles = 0, parts = 0;
    for (const Link& link : robot.links) {
        for (const Visual& visual : link.visuals) {
            if (!meshFiles.count(visual.meshPath)) {
                Mesh& mesh = meshFiles[visual.meshPath];
                if (!loadStl(visual.meshPath, mesh, error)) {
                    std::fprintf(stderr, "%s\n", error.c_str());
                    return 1;
                }
                smoothNormals(mesh, 35);
            }
            triangles += meshFiles[visual.meshPath].triangleCount();
            ++parts;
        }
    }

    // The base's lowest point is where the platform's top goes.
    double floorZ = 0;
    for (const Visual& visual : robot.links[robot.root].visuals) {
        const Mesh& mesh = meshFiles[visual.meshPath];
        for (int corner = 0; corner < 8; ++corner) {
            const Vec3 point{corner & 1 ? mesh.high.x : mesh.low.x, corner & 2 ? mesh.high.y : mesh.low.y,
                             corner & 4 ? mesh.high.z : mesh.low.z};
            floorZ = std::min(floorZ, transformPoint(visual.origin, point).z);
        }
    }
    // The platform the arm stands on: its top is at the base's lowest point,
    // and it is the table as far as the arm on screen is concerned.
    const double kPlatformWidth = 0.52, kPlatformDepth = 0.40, kPlatformHeight = 0.03;  // along X, along Y, thick
    const double kPlatformX = 0.09;  // where its middle is; the arm sits towards its back edge
    // How high the solid surface under a point is: the platform's top, or beside it the ground.
    auto floorAt = [&](double x, double y) {
        const bool onPlatform = std::fabs(x - kPlatformX) <= kPlatformWidth / 2 && std::fabs(y) <= kPlatformDepth / 2;
        return onPlatform ? floorZ : floorZ - kPlatformHeight;
    };
    // The points of the arm that could touch it: for every link but the base,
    // the corners of its meshes' outlines, in the link's own frame.
    struct BodyPoints {
        int link;
        std::vector<Vec3> points;
    };
    std::vector<BodyPoints> body;
    {
        std::map<std::string, std::vector<Vec3>> outlines;  // worked out once per mesh file
        for (size_t i = 0; i < robot.links.size(); ++i) {
            if (static_cast<int>(i) == robot.root) continue;
            BodyPoints part{static_cast<int>(i), {}};
            for (const Visual& visual : robot.links[i].visuals) {
                if (!outlines.count(visual.meshPath)) outlines[visual.meshPath] = outermostPoints(meshFiles[visual.meshPath], 160);
                for (const Vec3& point : outlines[visual.meshPath]) part.points.push_back(transformPoint(visual.origin, point));
            }
            if (!part.points.empty()) body.push_back(part);
        }
    }
    // How far into the table a set of joint values puts the arm, in metres:
    // the depth of its deepest point. Zero or less means it is clear. The arm
    // is kept a millimetre off the surface, so that it never looks sunk in.
    const double kClearance = 0.001;
    auto tableDepthAt = [&](const std::vector<Mat4>& placed) {
        double deepest = -1e300;
        for (const BodyPoints& part : body) {
            for (const Vec3& point : part.points) {
                const Vec3 p = transformPoint(placed[part.link], point);
                deepest = std::max(deepest, floorAt(p.x, p.y) + kClearance - p.z);
            }
        }
        return deepest;
    };
    // The same for the arm and itself: how far any link is into another one,
    // in metres, with a millimetre and a half kept between them. Never less
    // than zero: how far apart links are that are clear is not worked out.
    SelfCollision self(robot, meshFiles);
    const double kSelfClearance = 0.0015;
    auto selfDepthAt = [&](const std::vector<Mat4>& placed) { return kSelfClearance - self.nearest(placed, kSelfClearance).distance; };
    // How far into anything solid, the table or itself, a set of joint values puts the arm.
    auto depthOf = [&](const std::vector<double>& values) {
        const std::vector<Mat4> placed = forwardKinematics(robot, values);
        return std::max(tableDepthAt(placed), selfDepthAt(placed));
    };

    std::printf("Loaded %s: %zu links, %zu joints, %zu parts from %zu mesh files, %zu triangles.\n",
                robot.name.c_str(), robot.links.size(), robot.joints.size(), parts, meshFiles.size(), triangles);

    if (!options.checkTable.empty() || !options.checkSelf.empty()) {
        // Every pose of a recording, put through the model: is any part of the arm ever below the table,
        // or (--check-self) inside another part of the arm?
        const bool table = !options.checkTable.empty();
        const std::string& asked = table ? options.checkTable : options.checkSelf;
        const char* const what = table ? "the table" : "itself";
        std::string path = asked;
        if (!std::filesystem::exists(path)) path = options.streamerDir + "/recordings/" + asked + ".txt";
        std::ifstream file(path);
        if (!file) {
            std::fprintf(stderr, "No recording at %s\n", path.c_str());
            return 1;
        }
        std::string line;
        long long samples = 0, inside = 0;
        double deepest = -1e300, deepestAt = 0, first = 0;
        SelfCollision::Nearest deepestLinks;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') continue;
            long long seq = 0;
            double t = 0, pose[6];
            if (std::sscanf(line.c_str(), "%lld %lf %lf %lf %lf %lf %lf %lf", &seq, &t, &pose[0], &pose[1], &pose[2], &pose[3],
                            &pose[4], &pose[5]) != 8) {
                continue;
            }
            if (!samples) first = t;
            std::vector<double> values(robot.joints.size(), 0.0);
            for (int k = 0; k < 6; ++k) values[maps[k].joint] = maps[k].offset + maps[k].scale * pose[k];
            const std::vector<Mat4> placed = forwardKinematics(robot, values);
            double depth = 0;  // against the surface itself
            if (table) {
                depth = tableDepthAt(placed) - kClearance;
            } else {
                // A recording starts with the arm at rest, a pose the real arm can be
                // in: whatever the model shows there is the model's error, as in the menu.
                if (!samples) self.forgive(placed, kSelfClearance);
                const SelfCollision::Nearest nearest = self.nearest(placed);
                depth = -nearest.distance;
                if (depth > deepest) deepestLinks = nearest;
            }
            if (depth > deepest) deepest = depth, deepestAt = t - first;
            if (depth > 0) ++inside;
            ++samples;
        }
        if (!samples) {
            std::fprintf(stderr, "%s has no samples.\n", path.c_str());
            return 1;
        }
        // Which two parts, for the arm and itself.
        std::string where;
        if (!table && deepestLinks.linkA >= 0) {
            where = ", " + robot.links[deepestLinks.linkA].name + " and " + robot.links[deepestLinks.linkB].name;
        }
        if (deepest > 0) {
            std::printf("%s: the arm is in %s in %lld of %lld samples, deepest %.1f mm at %.1f s%s.\n", path.c_str(), what, inside,
                        samples, deepest * 1000, deepestAt, where.c_str());
        } else {
            std::printf("%s: the arm stays clear of %s in all %lld samples; nearest %.1f mm at %.1f s%s.\n", path.c_str(), what,
                        samples, -deepest * 1000, deepestAt, where.c_str());
        }
        return deepest > 0 ? 1 : 0;
    }

    UdpReceiver receiver;
    if (!options.fixedPose) {
        if (!receiver.open(options.port, error)) {
            std::fprintf(stderr, "%s\nIs another simulator or `stream_angles.py listen` running?\n", error.c_str());
            return 1;
        }
        std::printf("Listening on 127.0.0.1:%d. Pick a source from the menu in the window.\n", options.port);
    }

    if (!glfwInit()) {
        std::fprintf(stderr, "Could not start GLFW.\n");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);  // the newest OpenGL macOS has
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);  // required on macOS
    glfwWindowHint(GLFW_SAMPLES, 4);                        // smooth edges
    GLFWwindow* window = glfwCreateWindow(1280, 800, "SO-101 Simulator", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Could not open an OpenGL 4.1 window.\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);  // one frame per screen refresh
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);
    glfwSetCharCallback(window, onCharacter);
    std::printf("W A S D or the arrow keys move the camera; drag with the mouse to turn it. R, 1, 2, 3 pick a view,\n"
                "P saves a picture, Space plays or pauses. Esc quits.\n");

    Renderer renderer;
    if (!renderer.init(error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    Ui ui;
    if (!ui.init(options.font, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        glfwTerminate();
        return 1;
    }

    struct Part {
        int link, mesh;
        Mat4 origin;
        Material material;
    };
    std::map<std::string, int> meshIds;
    for (const auto& [path, mesh] : meshFiles) meshIds[path] = renderer.addMesh(mesh);
    std::vector<Part> partsToDraw;
    for (size_t i = 0; i < robot.links.size(); ++i) {
        for (const Visual& visual : robot.links[i].visuals) {
            Material material;
            material.color = visual.color;
            material.roughness = roughnessOf(visual.material);
            partsToDraw.push_back({static_cast<int>(i), meshIds[visual.meshPath], visual.origin, material});
        }
    }

    // What the arm stands on: a platform under its base, on a ground plane with a grid.
    DrawItem platform, ground;
    platform.mesh = renderer.addMesh(makeSlab(kPlatformWidth, kPlatformDepth, kPlatformHeight, 0.03, 0.003));
    platform.model = translation({kPlatformX, 0, floorZ});
    platform.material.color = {0.66, 0.67, 0.68};
    platform.material.roughness = 0.62;
    ground.mesh = renderer.addMesh(makeGround(150));
    ground.model = translation({0, 0, floorZ - kPlatformHeight});
    ground.material.color = {0.30, 0.33, 0.37};
    ground.material.roughness = 0.62;
    ground.material.grid = true;
    ground.castsShadow = false;

    // The ball that marks where the gripper is wanted, for the inverse kinematics.
    const double kMarkerRadius = 0.011;
    DrawItem marker;
    marker.mesh = renderer.addMesh(makeSphere(kMarkerRadius));
    marker.material.roughness = 0.35;

    // The camera starts a metre from a point a little above the base, looking
    // at it, and is then free to move. The world is Z-up, in metres.
    Scene scene;
    const Vec3 lookedAt{0.07, 0, 0.12};
    const double kMoveSpeed = 0.5;              // metres per second while a key is held
    const double kTurnPerPixel = 0.2 * kDegrees;  // of mouse drag
    const double kLowestEye = floorZ - kPlatformHeight + 0.02;  // keep the camera above the ground
    const double startAzimuth = options.azimuth * kDegrees, startElevation = options.elevation * kDegrees;
    scene.eye = lookedAt + Vec3{std::cos(startElevation) * std::cos(startAzimuth),
                                std::cos(startElevation) * std::sin(startAzimuth), std::sin(startElevation)};
    // Which way the camera faces: `heading` around the vertical, `pitch` up (+) or down (-).
    double heading = std::atan2(lookedAt.y - scene.eye.y, lookedAt.x - scene.eye.x);
    double pitch = -startElevation;
    scene.verticalFov = 38 * kDegrees;
    if (options.placed) {  // --camera: an exact position, direction and field of view instead
        const double* c = options.camera;
        scene.eye = {c[0], c[1], c[2]};
        const Vec3 toward = normalize(Vec3{c[3], c[4], c[5]} - scene.eye);
        heading = std::atan2(toward.y, toward.x);
        pitch = std::asin(toward.z);
        scene.verticalFov = c[6] * kDegrees;
    }
    // The views the R, 1, 2 and 3 keys and the panel's View buttons jump to.
    // Each is the same every time, so pictures taken from one can be compared.
    const Vec3 homeEye = scene.eye;
    const double homeHeading = heading, homePitch = pitch;
    auto lookFrom = [&](double azimuth, double elevation) {  // degrees around and above the arm, a metre away
        const double a = azimuth * kDegrees, e = elevation * kDegrees;
        scene.eye = lookedAt + Vec3{std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
        heading = std::atan2(lookedAt.y - scene.eye.y, lookedAt.x - scene.eye.x);
        pitch = -e;
    };
    enum View { kHome, kFront, kSide, kTop };
    auto setView = [&](int view) {
        if (view == kHome) scene.eye = homeEye, heading = homeHeading, pitch = homePitch;  // where it started
        if (view == kFront) lookFrom(0, 12);    // from in front of the arm, looking back at it
        if (view == kSide) lookFrom(-90, 12);   // from its right-hand side: the arm reaches towards the right of the picture
        if (view == kTop) lookFrom(-90, 89);    // from straight above, the same way up as the side view
    };

    // Between the 3D view and the world, for picking things up with the mouse.
    // `viewWidth` and `viewHeight` are the view's size in window points; it
    // starts at the window's top left corner.
    struct CameraAxes {
        Vec3 forward, right, up;
    };
    auto cameraAxes = [&]() {
        const Vec3 forward{std::cos(pitch) * std::cos(heading), std::cos(pitch) * std::sin(heading), std::sin(pitch)};
        const Vec3 right{std::sin(heading), -std::cos(heading), 0};
        return CameraAxes{forward, right, cross(right, forward)};
    };
    // The direction, from the camera, of whatever is drawn at this point of the view.
    auto rayThrough = [&](double px, double py, double viewWidth, double viewHeight) {
        const CameraAxes axes = cameraAxes();
        const double reach = std::tan(scene.verticalFov / 2);
        const double across = (2 * px / viewWidth - 1) * reach * viewWidth / viewHeight, upwards = (1 - 2 * py / viewHeight) * reach;
        return normalize(axes.forward + axes.right * across + axes.up * upwards);
    };
    // Where in the view a point of the world is drawn, and how far in front of
    // the camera it is. False if it is behind the camera.
    auto toView = [&](Vec3 point, double viewWidth, double viewHeight, double& px, double& py, double& depth) {
        const CameraAxes axes = cameraAxes();
        const Vec3 from = point - scene.eye;
        depth = dot(from, axes.forward);
        if (depth < 0.03) return false;
        const double reach = std::tan(scene.verticalFov / 2);
        px = (dot(from, axes.right) / (depth * reach * viewWidth / viewHeight) + 1) / 2 * viewWidth;
        py = (1 - dot(from, axes.up) / (depth * reach)) / 2 * viewHeight;
        return true;
    };

    // Pictures the P key saves go in one folder, named by the time they were taken.
    std::filesystem::path shotsDir = options.screenshots;
    if (options.screenshots.empty()) {
        std::filesystem::path scripts = options.streamerDir;
        if (!scripts.has_filename()) scripts = scripts.parent_path();  // a trailing slash
        shotsDir = scripts.parent_path() / "screenshots";
    }
    // Saves the bottom-left `w` by `h` pixels of what has been drawn so far.
    // Returns the file's name, or an empty string if it could not be written.
    // A name for a new file in `folder`, made of the date and time, that is not taken.
    auto stampedName = [&](const std::filesystem::path& folder, const std::string& ending) {
        std::error_code ignored;
        std::filesystem::create_directories(folder, ignored);
        const std::time_t now = std::time(nullptr);
        std::tm local{};
        localtime_r(&now, &local);
        char stamp[40];
        std::strftime(stamp, sizeof stamp, "so101-%Y%m%d-%H%M%S", &local);
        std::string name = std::string(stamp) + ending;
        for (int copy = 2; std::filesystem::exists(folder / name); ++copy) {  // a second one in the same second
            name = std::string(stamp) + "-" + std::to_string(copy) + ending;
        }
        return name;
    };
    auto savePicture = [&](int w, int h) {
        const std::string name = stampedName(shotsDir, ".png");
        if (!writePng((shotsDir / name).string(), w, h, renderer.readPixels(w, h))) {
            std::fprintf(stderr, "Could not save %s\n", (shotsDir / name).string().c_str());
            return std::string();
        }
        std::printf("Saved %s\n", (shotsDir / name).string().c_str());
        return name;
    };
    int wantPicture = 0;  // 1: the 3D view by itself; 2: the whole window, panel and all
    std::string toast;    // a few words shown over the view for a moment, such as a saved picture's name
    double toastUntil = 0;

    // Films of the window, panel and all: V or the button at the foot of the
    // panel starts one, and again stops and saves it. They go in a folder
    // beside the pictures'.
    std::filesystem::path videosDir = options.videos;
    if (options.videos.empty()) videosDir = shotsDir.parent_path() / "videos";
    VideoWriter video;
    const double kVideoRate = 60;        // pictures a second, at most
    bool wantVideo = false;              // start one, or stop the one being made, at the end of this frame
    std::string videoName;
    double videoStartedAt = 0, videoPictureAt = 0;
    int videoWidth = 0, videoHeight = 0;  // the window's size in pixels when it began; a film cannot change size
    std::vector<unsigned char> videoPixels;
    auto stopVideo = [&](const std::string& why) {
        std::string problem;
        const double length = glfwGetTime() - videoStartedAt;
        const long pictures = video.frames();
        if (video.finish(problem)) {
            std::printf("Saved %s (%.1f s, %ld pictures)%s\n", (videosDir / videoName).string().c_str(), length, pictures, why.c_str());
            toast = "Saved videos/" + videoName + " (" + clockTime(length) + ")";
        } else {
            std::fprintf(stderr, "Could not save %s: %s\n", (videosDir / videoName).string().c_str(), problem.c_str());
            toast = "Could not save the video";
        }
        toastUntil = glfwGetTime() + 4;
    };
    auto startVideo = [&](int w, int h) {
        videoName = stampedName(videosDir, ".mp4");
        std::string problem;
        if (!video.start((videosDir / videoName).string(), w, h, problem)) {
            std::fprintf(stderr, "Could not record a video: %s\n", problem.c_str());
            toast = "Could not record a video";
            toastUntil = glfwGetTime() + 4;
            return;
        }
        videoWidth = w, videoHeight = h;
        videoStartedAt = glfwGetTime();
        videoPictureAt = -1;
        std::printf("Recording a video of the window to %s\n", (videosDir / videoName).string().c_str());
    };

    double movedAt = glfwGetTime();
    double mouseX = 0, mouseY = 0;
    bool dragging = false;

    // The menu and what it controls: at most one program from streamer/, run
    // by the simulator, feeding the socket. Whatever it sends arrives exactly
    // as it would from a program started in a terminal.
    const bool menuShown = !options.fixedPose;
    // The panel is docked to the right edge of the window, full height, as
    // Isaac Sim's Stage and Property panels are. The 3D view has the rest.
    const double kPanelWidth = 300;
    bool openSource = true, openControl = true, openRecordings = true;  // which sections are unfolded
    bool wasHeld = false, menuHolds = false;
    enum class Source {
        None,
        Live,         // stream_angles.py live: the screen follows the real arm
        Recording,    // stream_angles.py replay: a recording plays on screen only
        Record,       // record.py: the arm, moved by hand, is saved as a new recording
        Compose,      // record_sliders.py: the sliders move a pretend arm, saved as a new recording
        Pose,         // record_sliders.py --no-save: the sliders move a pretend arm and nothing is saved
        Edit,         // drive_arm.py: the sliders drive the real arm
        ArmPlayback,  // play_on_arm.py: a recording plays on the real arm
    };
    Source source = Source::None;
    // Which page of the menu is open. A recording has a page of its own, and
    // anything that switches the motors on asks first.
    enum class Page { Main, Recording, NewRecording, ConfirmEdit, ConfirmArmPlayback, ConfirmDelete };
    Page page = Page::Main;
    std::string chosen;          // the recording whose page is open
    std::string playing;         // the recording being played or made
    std::string notice;          // how the last source ended, shown until another is picked
    std::string shownStatus, shownFollowing;  // what the message box and the chip over the view said in the last frame
    bool shownWarning = false;                // ... and whether the message box was in amber
    bool noticeIsError = false;
    ChildProcess streamer;
    const std::string recordingsDir = options.streamerDir + "/recordings";
    const std::string port = std::to_string(options.port);
    std::vector<std::string> recordings;  // names, newest first
    // How long each recording lasts, in seconds, and when its file was last written: read again only if that changes.
    std::map<std::string, std::pair<std::filesystem::file_time_type, double>> lengths;
    // Playback on screen: the settings, and where stream_angles.py says it has got to.
    double playSpeed = 1;        // times the recorded speed
    bool playLoop = false;       // start again after the end
    bool playPaused = false;
    double playAt = 0, playTotal = 0;  // seconds into the recording, and its length; 0 until the player says
    double playHeardAt = 0;      // when it last said so
    double toldAt = -10;         // when the player was last told to pause or jump: what it said just before is out of date
    // The real arm's supply voltage while its motors are on: now, and the lowest so far. 0 until the script says.
    double liveVolts = 0, lowestVolts = 0;
    const double kLowVolts = 4.2;  // below this the motor scripts wait for the supply; the servos cut out below 4.0
    double scannedAt = -10, recordStartedAt = 0;
    // A new recording begins with a countdown, so its start is a moment that
    // can be seen coming, and it shows plainly while it runs and when it ends.
    const double kCountdown = 3;   // seconds from Start to the first saved sample
    double countdownUntil = 0;     // when the countdown reaches zero; 0 while none is running
    std::string pendingCompose;    // the slider recording that begins when it does
    bool recLive = false;          // samples are being saved now
    bool finishing = false;     // told to stop: the script is finishing off and saving
    long long samplesAtGo = 0;     // how many samples had arrived when the real arm's recording was told to begin
    size_t firstShown = 0;       // how far the list of recordings is scrolled, in rows
    double scrollLeftOver = options.scroll;  // wheel movement not yet turned into whole rows
    bool withRealArm = true;     // a recording's Play also moves the real arm
    bool recordRealArm = true;   // a new recording is made by moving the real arm; off: with the sliders
    bool editRealArm = true;     // Edit servos moves the real arm; off: only the arm on screen
    std::string nameTyped;       // the name in the text box: of a new recording, or a new name for an old one
    bool renaming = false;       // the recording's page is showing its name as a text box
    const size_t kLongestName = 22;
    auto trimmed = [](std::string name) {
        while (!name.empty() && name.back() == ' ') name.pop_back();
        while (!name.empty() && name.front() == ' ') name.erase(name.begin());
        return name;
    };

    // The two sources that switch the motors on are never cut short (see
    // ChildProcess::start): they are asked to finish, and fold the arm away themselves.
    const char* const kJointLabels[6] = {"Shoulder pan", "Shoulder lift", "Elbow", "Wrist flex", "Wrist roll", "Gripper"};
    bool haveRanges = false;       // Edit: the arm has said how far each joint can go
    bool askedToFinish = false;    // told to go back to rest; waiting for it to get there
    bool quitWhenAtRest = false;   // the window was closed meanwhile: quit once the arm is at rest
    bool needsGoAhead = false;     // ArmPlayback: the recording starts far from rest, and it is asking
    bool backAtRest = false;       // the script has said the arm got back to rest
    std::vector<std::string> farJoints;  // ... which joints have to turn, and how far
    double sliderLow[6] = {}, sliderHigh[6] = {}, sliderGoal[6] = {};  // in a sample's units
    std::string armStatus, armProblem, armVoltage;
    auto motorsOn = [&]() { return source == Source::Edit || source == Source::ArmPlayback; };
    // Sends the pose the sliders show to the script that moves the arm, real or pretend.
    auto sendGoal = [&]() {
        char line[160];
        std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", sliderGoal[0], sliderGoal[1], sliderGoal[2],
                      sliderGoal[3], sliderGoal[4], sliderGoal[5]);
        streamer.send(line);
    };

    // The pretend arm (Edit servos on screen, Move the gripper, recording with
    // the sliders) is moved here, not by its script: each frame it takes one
    // gentle step towards the pose the sliders ask for, and a step that would
    // put any part of it into the table or into another part is not taken. The script is sent the
    // pose it has got to and shows and saves exactly that.
    double ledPose[6] = {}, ledSpeed[6] = {};  // where the pretend arm is and how fast each joint is going, in a sample's units
    double restPose[6] = {};                   // where it started, which is where it goes back to at the end
    bool ledReady = false;                     // the script has said where the arm starts
    bool quitSent = false;                     // the script has been told to finish
    double ledAt = 0, finishAskedAt = 0;
    double stuckSince = -1;                    // when the table or the arm itself began to stop it altogether; -1 while it is moving or has nowhere to go
    const double kLedSpeed = 40, kLedAccel = 60, kGripperDegrees = 122;  // as SLIDER_SPEED and SLIDER_ACCEL in record_sliders.py
    auto asModel = [&](const double pose[6]) {
        std::vector<double> values(robot.joints.size(), 0.0);
        for (int k = 0; k < 6; ++k) values[maps[k].joint] = maps[k].offset + maps[k].scale * pose[k];
        return values;
    };
    // Sends the pretend arm back to rest, gently and clear of the table, and then tells its script to finish.
    auto beginFinish = [&]() {
        finishing = true;
        finishAskedAt = glfwGetTime();
        std::copy(restPose, restPose + 6, sliderGoal);
    };

    // Inverse kinematics, wherever the sliders are: a ball marks where the
    // gripper is wanted. Dragging it in the 3D view works out the joint
    // angles that put the gripper there, and those become the sliders' pose,
    // which goes to the same script by the same pipe as if the sliders had
    // been moved by hand. So with Edit servos driving the real arm, the ball
    // drives the real arm too.
    Vec3 ikTarget;               // where the ball is, in the world
    Vec3 ikGrabOffset;           // from the point of the ball's plane under the pointer to the ball's centre
    bool ikGrabbed = false;      // the ball is being dragged
    bool ikHover = false;        // the pointer is on it
    bool ikShown = false;        // it is on screen this frame
    double ikMiss = 0;           // metres between the ball and the nearest the gripper can get to it
    // The pose the sliders ask for, as the model's joint values.
    auto goalAsModel = [&]() { return asModel(sliderGoal); };
    // The joints the solver may turn, each kept inside what its slider allows.
    auto ikChain = [&]() {
        std::vector<IkJoint> chain;
        for (int k = 0; k < kIkJoints; ++k) {
            const double a = maps[k].offset + maps[k].scale * sliderLow[k], b = maps[k].offset + maps[k].scale * sliderHigh[k];
            chain.push_back({maps[k].joint, std::min(a, b), std::max(a, b)});
        }
        return chain;
    };
    // Takes the solver's answer as the pose the sliders ask for. The pretend arm then heads there.
    auto adoptGoal = [&](const std::vector<double>& values) {
        for (int k = 0; k < kIkJoints; ++k) {
            const double wanted = (values[maps[k].joint] - maps[k].offset) / maps[k].scale;
            sliderGoal[k] = std::min(std::max(wanted, sliderLow[k]), sliderHigh[k]);
        }
    };

    auto start = [&](Source kind, const std::string& name, const std::vector<std::string>& command) {
        notice.clear();
        noticeIsError = false;
        haveRanges = askedToFinish = needsGoAhead = backAtRest = false;
        farJoints.clear();
        armStatus = "Connecting to the arm...";
        armProblem.clear();
        armVoltage.clear();
        playPaused = false;
        playAt = playTotal = liveVolts = lowestVolts = 0;
        recLive = finishing = false;
        ledReady = quitSent = false;
        stuckSince = -1;
        std::string problem;
        const bool withMotors = kind == Source::Edit || kind == Source::ArmPlayback;
        if (streamer.start(command, problem, withMotors)) {
            source = kind;
            playing = name;
        } else {
            source = Source::None;
            notice = problem;
            noticeIsError = true;
        }
    };
    auto startSource = [&](Source kind, const std::string& name) {
        const std::string scripts = options.streamerDir;
        if (kind == Source::Live) {
            start(kind, name, {scripts + "/stream_angles.py", "--udp-port", port, "live"});
        } else if (kind == Source::Recording) {
            // --controls: it takes pause, speed, loop and seek from the menu, and says how far it has got.
            std::vector<std::string> command = {scripts + "/stream_angles.py", "--udp-port", port, "replay",
                                                recordingsDir + "/" + name + ".txt", "--controls", "--speed",
                                                std::to_string(playSpeed)};
            if (playLoop) command.push_back("--loop");
            start(kind, name, command);
        } else if (kind == Source::Record) {
            // --armed: it reads the arm at once, so the screen follows it during the
            // countdown, and saves nothing until it is sent "go" when the countdown ends.
            start(kind, name, {scripts + "/record.py", name, "--udp-port", port, "--armed"});
        } else if (kind == Source::Compose) {
            // --exact: the pretend arm is moved here, a step at a time; the script takes each pose as it is.
            start(kind, name, {scripts + "/record_sliders.py", name, "--udp-port", port, "--exact"});
        } else if (kind == Source::Pose) {
            start(kind, name, {scripts + "/record_sliders.py", "--no-save", "--udp-port", port, "--exact"});
        } else if (kind == Source::Edit) {
            start(kind, name, {scripts + "/drive_arm.py", "--udp-port", port});
        } else if (kind == Source::ArmPlayback) {
            start(kind, name, {scripts + "/play_on_arm.py", name, "--udp-port", port, "--from-anywhere"});
            // The script waits for Enter before it touches the arm. The click
            // on "Switch the motors on and play" was that Enter.
            streamer.send("\n");
        }
    };
    // Asks whichever program has the motors on to fold the arm away. Only
    // once: for play_on_arm.py a second Ctrl-C means "let go at once".
    auto askToFinish = [&]() {
        if (!motorsOn() || askedToFinish) return;
        if (source == Source::Edit) {
            streamer.send("q\n");
        } else {
            streamer.interrupt();
        }
        askedToFinish = true;
        playTotal = 0;  // no longer playing the recording
        armStatus = "Going back to rest...";
    };
    // Calls off a recording that is still counting down. Nothing has been saved yet.
    auto cancelCountdown = [&]() {
        countdownUntil = 0;
        if (!pendingCompose.empty()) {
            pendingCompose.clear();
            notice = "Cancelled. Nothing was recorded.";
            noticeIsError = false;
        } else if (source == Source::Record) {
            streamer.stop();  // it says how it ended in the usual way
        }
    };
    auto togglePause = [&]() {
        playPaused = !playPaused;
        toldAt = glfwGetTime();
        streamer.send(playPaused ? "pause\n" : "resume\n");
    };
    // The first name of the form take-01, take-02, ... that is not taken.
    auto nextTakeName = [&]() {
        for (int number = 1;; ++number) {
            char name[32];
            std::snprintf(name, sizeof name, "take-%02d", number);
            if (!std::filesystem::exists(recordingsDir + "/" + name + ".txt")) return std::string(name);
        }
    };
    double shownRate = 0;  // samples a second, as last worked out for the title bar
    double shownFps = 0;   // frames a second, likewise
    double shownLatency = 0;  // milliseconds, likewise
    if (menuShown && options.live) startSource(Source::Live, "");
    if (menuShown && !options.live && !options.play.empty()) startSource(Source::Recording, options.play);
    scene.shadowCenter = {0.08, 0, 0.12};  // shadows cover the arm's whole reach and the platform
    scene.shadowRadius = 0.62;
    std::vector<DrawItem> items;

    long long frames = 0, framesAtStatus = 0, samplesAtStatus = 0, fresh = 0;
    double latencySum = 0, latencyTotal = 0;
    long long latencyCount = 0, latencyTotalCount = 0;
    const double started = glfwGetTime();
    double statusAt = started;
    bool saved = false;
    // Every frame's length, for the summary when the simulator quits, and with --frame-log a line per frame in a file.
    std::vector<double> frameTimes;  // milliseconds from one frame's start to the next's
    double lastFrameStart = -1, workMs = 0, drawnAge = 0;
    long long drawnSeq = -1;  // the sample a frame picked up, if it picked one up
    std::FILE* frameLog = nullptr;
    if (!options.frameLog.empty()) {
        frameLog = std::fopen(options.frameLog.c_str(), "w");
        if (!frameLog) {
            std::fprintf(stderr, "Could not write %s\n", options.frameLog.c_str());
            glfwTerminate();
            return 1;
        }
        std::fprintf(frameLog, "t_s,frame_ms,work_ms,sample_seq,sample_age_ms\n");
    }
    // There is no monitor at all while the screen is asleep, and GLFW crashes if asked about one.
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* screen = monitor ? glfwGetVideoMode(monitor) : nullptr;
    const double framePeriod = 1.0 / (screen && screen->refreshRate > 0 ? screen->refreshRate : 60);

    // --do: the steps, one after another. Each is a verb and the rest of its text.
    std::vector<std::pair<std::string, std::string>> steps;
    {
        std::istringstream in(options.script);
        std::string step;
        while (std::getline(in, step, ';')) {
            const size_t from = step.find_first_not_of(" \t\n");
            if (from == std::string::npos) continue;
            step = step.substr(from, step.find_last_not_of(" \t\n") - from + 1);
            const size_t space = step.find(' ');
            steps.push_back({step.substr(0, space), space == std::string::npos ? "" : step.substr(space + 1)});
        }
    }
    size_t stepsDone = 0;
    double nextStepAt = 0.5;  // seconds after the start; the window needs a moment first
    bool scriptQuit = false, scriptFailed = false;
    std::string shotPath;     // a picture of the whole window wanted this frame
    struct ScriptDrag {
        double from[2], to[2], startedAt = -10;
    } scriptDrag;
    bool scriptClick = false;
    double scriptClickAt[2] = {};

    // What the menu shows and holds, as "name=value" lines, for a test to read.
    const char* const kPageNames[] = {"Main", "Recording", "NewRecording", "ConfirmEdit", "ConfirmArmPlayback", "ConfirmDelete"};
    const char* const kSourceNames[] = {"None", "Live", "Recording", "Record", "Compose", "Pose", "Edit", "ArmPlayback"};
    auto writeState = [&](const std::string& path) {
        std::ofstream out(path);
        if (!out) return false;
        out.precision(9);
        auto six = [&](const char* name, const double* values) {
            out << name << "=";
            for (int k = 0; k < 6; ++k) out << (k ? " " : "") << values[k];
            out << "\n";
        };
        const double now = glfwGetTime();
        out << "time=" << now - started << "\n";
        out << "page=" << kPageNames[static_cast<int>(page)] << "\n";
        out << "source=" << kSourceNames[static_cast<int>(source)] << "\n";
        out << "status=" << shownStatus << "\n";
        out << "status_is_warning=" << shownWarning << "\n";
        out << "following=" << shownFollowing << "\n";
        out << "toast=" << (now < toastUntil ? toast : "") << "\n";
        out << "controls=";
        for (size_t i = 0; i < ui.drawn().size(); ++i) out << (i ? "|" : "") << ui.drawn()[i];
        out << "\n";
        out << "recordings=";
        for (size_t i = 0; i < recordings.size(); ++i) {
            out << (i ? "|" : "") << recordings[i] << ":" << (lengths.count(recordings[i]) ? lengths[recordings[i]].second : -1.0);
        }
        out << "\n";
        out << "first_shown=" << firstShown << "\n";
        out << "chosen=" << chosen << "\nplaying=" << playing << "\nname_typed=" << nameTyped << "\n";
        out << "editing=" << g_editing << "\n";
        out << "with_real_arm=" << withRealArm << "\nrecord_real_arm=" << recordRealArm << "\nedit_real_arm=" << editRealArm << "\n";
        out << "play_at=" << playAt << "\nplay_total=" << playTotal << "\nplay_paused=" << playPaused << "\n";
        out << "play_speed=" << playSpeed << "\nplay_loop=" << playLoop << "\n";
        out << "countdown_left=" << (countdownUntil > 0 ? countdownUntil - now : 0.0) << "\n";
        out << "rec_live=" << recLive << "\nrec_seconds=" << (recLive ? now - recordStartedAt : 0.0) << "\nfinishing=" << finishing << "\n";
        out << "have_ranges=" << haveRanges << "\n";
        six("slider_goal", sliderGoal);
        six("slider_low", sliderLow);
        six("slider_high", sliderHigh);
        six("led_pose", ledPose);
        six("rest_pose", restPose);
        out << "ik_shown=" << ikShown << "\nik_grabbed=" << ikGrabbed << "\nik_miss=" << ikMiss << "\n";
        out << "ik_target=" << ikTarget.x << " " << ikTarget.y << " " << ikTarget.z << "\n";
        double ballX = -1, ballY = -1, depth = 0;
        int w = 1, h = 1;
        glfwGetWindowSize(window, &w, &h);
        if (ikShown) toView(ikTarget, menuShown ? w - kPanelWidth : w, h, ballX, ballY, depth);
        out << "ik_ball_at=" << ballX << " " << ballY << "\n";
        const std::vector<Mat4> placed = forwardKinematics(robot, jointValues);
        out << "arm_depth=" << tableDepthAt(placed) - kClearance << "\n";  // how far the arm on screen is into the table; negative is clear
        out << "self_depth=" << -self.nearest(placed).distance << "\n";    // ... and into itself
        out << "supply_now=" << liveVolts << "\nsupply_lowest=" << lowestVolts << "\n";
        out << "motors_on=" << motorsOn() << "\nasked_to_finish=" << askedToFinish << "\nback_at_rest=" << backAtRest << "\n";
        out << "eye=" << scene.eye.x << " " << scene.eye.y << " " << scene.eye.z << "\n";
        out << "heading_deg=" << heading / kDegrees << "\npitch_deg=" << pitch / kDegrees << "\n";
        out << "samples_received=" << receiver.received << "\nsamples_lost=" << receiver.lost << "\nsamples_malformed=" << receiver.malformed << "\n";
        out << "samples_per_second=" << shownRate << "\nfps=" << shownFps << "\nlatency_ms=" << shownLatency << "\n";
        six("last_sample", sample.values);
        out << "frames=" << frames << "\nwindow=" << w << " " << h << "\n";
        out << "filming=" << video.filming() << "\nvideo_pictures=" << video.frames() << "\n";
        return static_cast<bool>(out);
    };

    while (true) {
        if (scriptQuit) break;
        if (glfwWindowShouldClose(window)) {
            // Closing the window while the motors are on: fold the arm away
            // first. Closing it a second time quits at once; the arm still
            // goes back to rest, because the script driving it carries on by itself.
            if (!motorsOn() || quitWhenAtRest) break;
            quitWhenAtRest = true;
            askToFinish();
            glfwSetWindowShouldClose(window, GLFW_FALSE);
        }
        const double frameStart = glfwGetTime();
        if (lastFrameStart >= 0) {
            // The frame before this one is over: that is how long it lasted.
            const double frameMs = (frameStart - lastFrameStart) * 1000;
            frameTimes.push_back(frameMs);
            if (frameLog) {
                std::fprintf(frameLog, "%.4f,%.3f,%.3f,", lastFrameStart - started, frameMs, workMs);
                if (drawnSeq >= 0) {
                    std::fprintf(frameLog, "%lld,%.3f\n", drawnSeq, drawnAge * 1000);
                } else {
                    std::fprintf(frameLog, ",\n");  // no new sample arrived for it
                }
            }
        }
        lastFrameStart = frameStart;
        drawnSeq = -1;

        glfwPollEvents();

        // Shortcut keys pressed since the last frame. The ones for the camera
        // and for pictures are dealt with here; the menu has the rest.
        std::vector<std::pair<int, bool>> shortcuts;
        shortcuts.swap(g_shortcuts);
        // --press: as if these had been pressed, one every 1.5 seconds after the last pretend click.
        static size_t pressesDone = 0;
        if (pressesDone < options.press.size() &&
            frameStart - started >= 1.0 + 1.5 * (options.clicks.size() + pressesDone) + 2.0 * options.drags.size()) {
            const char c = options.press[pressesDone++];
            const std::map<char, int> keys = {{'r', GLFW_KEY_R}, {'1', GLFW_KEY_1}, {'2', GLFW_KEY_2},      {'3', GLFW_KEY_3}, {'v', GLFW_KEY_V},
                                              {'p', GLFW_KEY_P}, {'P', GLFW_KEY_P}, {' ', GLFW_KEY_SPACE},  {'<', GLFW_KEY_DELETE},
                                              {'!', GLFW_KEY_ENTER}, {'~', GLFW_KEY_ESCAPE}};
            if (keys.count(c)) shortcuts.push_back({keys.at(c), c == 'P'});
        }
        // --do: the next step, when its time has come.
        if (stepsDone < steps.size() && frameStart - started >= nextStepAt) {
            const std::string& verb = steps[stepsDone].first;
            const std::string& rest = steps[stepsDone].second;
            ++stepsDone;
            nextStepAt = frameStart - started + 0.25;
            std::istringstream numbers(rest);
            double a = 0, b = 0, c = 0, d = 0;
            bool understood = true;
            if (verb == "wait") {
                understood = static_cast<bool>(numbers >> a);
                nextStepAt = frameStart - started + a;
            } else if (verb == "click-on") {
                ui.pretendClick(rest);
            } else if (verb == "slide") {
                const size_t space = rest.find_last_of(' ');
                understood = space != std::string::npos;
                if (understood) ui.pretendSlide(rest.substr(0, space), std::atof(rest.c_str() + space + 1));
            } else if (verb == "seek") {
                understood = static_cast<bool>(numbers >> a);
                ui.pretendSeek(a);
            } else if (verb == "key") {
                const std::map<std::string, int> keys = {{"space", GLFW_KEY_SPACE}, {"delete", GLFW_KEY_DELETE}, {"enter", GLFW_KEY_ENTER},
                                                         {"esc", GLFW_KEY_ESCAPE},  {"r", GLFW_KEY_R},           {"1", GLFW_KEY_1},
                                                         {"2", GLFW_KEY_2},         {"3", GLFW_KEY_3},           {"p", GLFW_KEY_P},
                                                         {"v", GLFW_KEY_V},
                                                         {"P", GLFW_KEY_P}};
                understood = keys.count(rest) > 0;
                if (understood && g_editing) {
                    // A name is being typed: the keys are for that, as they are from the keyboard.
                    if (rest == "enter") g_enter = true;
                    if (rest == "esc") g_escape = true;
                } else if (understood) {
                    shortcuts.push_back({keys.at(rest), rest == "P"});
                }
            } else if (verb == "focus") {
                understood = static_cast<bool>(numbers >> a);
                ui.focus(static_cast<int>(a));
            } else if (verb == "type") {
                for (char letter : rest) {
                    if (letter == '<') {
                        g_presses.push_back({Key::Backspace});
                    } else if (letter == '^') {
                        g_presses.push_back({Key::SelectAll});
                    } else if (letter == '[') {
                        g_presses.push_back({Key::Left});
                    } else if (letter == '{') {
                        g_presses.push_back({Key::Left, true});
                    } else {
                        g_presses.push_back({Key::Type, false, false, letter});
                    }
                }
            } else if (verb == "click") {
                understood = static_cast<bool>(numbers >> scriptClickAt[0] >> scriptClickAt[1]);
                scriptClick = understood;
            } else if (verb == "drag" || verb == "dragball") {
                if (verb == "drag") {
                    understood = static_cast<bool>(numbers >> a >> b >> c >> d);
                } else {
                    // From wherever the ball is drawn, that far across the window.
                    int w = 1, h = 1;
                    glfwGetWindowSize(window, &w, &h);
                    double depth = 0;
                    understood = static_cast<bool>(numbers >> c >> d) && ikShown &&
                                 toView(ikTarget, menuShown ? w - kPanelWidth : w, h, a, b, depth);
                    c += a, d += b;
                }
                if (understood) {
                    scriptDrag.from[0] = a, scriptDrag.from[1] = b, scriptDrag.to[0] = c, scriptDrag.to[1] = d;
                    scriptDrag.startedAt = frameStart;  // it takes 1.3 seconds; later steps happen meanwhile unless they wait
                }
            } else if (verb == "scroll") {
                understood = static_cast<bool>(numbers >> a);
                scrollLeftOver += a;
            } else if (verb == "state") {
                understood = writeState(rest);
            } else if (verb == "shot") {
                shotPath = rest;
            } else if (verb == "close") {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            } else if (verb == "quit") {
                scriptQuit = true;
            } else {
                understood = false;
            }
            if (!understood) {
                std::fprintf(stderr, "[do] could not do \"%s %s\"\n", verb.c_str(), rest.c_str());
                scriptFailed = true;
            }
        }
        bool keySpace = false, keyDelete = false, keyEnter = false, keyEscape = false;
        for (const auto& [key, shift] : shortcuts) {
            if (key == GLFW_KEY_R) setView(kHome);
            if (key == GLFW_KEY_1) setView(kFront);
            if (key == GLFW_KEY_2) setView(kSide);
            if (key == GLFW_KEY_3) setView(kTop);
            if (key == GLFW_KEY_P) wantPicture = shift ? 2 : 1;
            if (key == GLFW_KEY_V) wantVideo = true;
            keySpace = keySpace || key == GLFW_KEY_SPACE;
            keyDelete = keyDelete || key == GLFW_KEY_DELETE;
            keyEnter = keyEnter || key == GLFW_KEY_ENTER;
            keyEscape = keyEscape || key == GLFW_KEY_ESCAPE;
        }

        // A press of the left button that starts on the menu is a click for
        // the menu, and stays the menu's until the button comes up.
        double x = 0, y = 0;
        glfwGetCursorPos(window, &x, &y);
        bool held = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        int windowWidth = 1, windowHeight = 1;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);
        // --drag: as if the mouse were pressed at one point, moved to another over 1.2 seconds and let go.
        const double afterClicks = 1.0 + 1.5 * options.clicks.size();
        for (size_t k = 0; k < options.drags.size(); ++k) {
            const double since = frameStart - started - (afterClicks + 2.0 * k);
            if (since >= 0 && since < 1.3) {
                const std::array<double, 4>& drag = options.drags[k];
                const double along = std::min(since / 1.2, 1.0);
                x = drag[0] + (drag[2] - drag[0]) * along, y = drag[1] + (drag[3] - drag[1]) * along;
                held = true;
            }
        }
        // --do drag: the same, begun by a step.
        if (frameStart - scriptDrag.startedAt < 1.3) {
            const double along = std::min((frameStart - scriptDrag.startedAt) / 1.2, 1.0);
            x = scriptDrag.from[0] + (scriptDrag.to[0] - scriptDrag.from[0]) * along;
            y = scriptDrag.from[1] + (scriptDrag.to[1] - scriptDrag.from[1]) * along;
            held = true;
        }
        const bool pressedNow = held && !wasHeld;
        auto onMenu = [&](double px, double) { return menuShown && px >= windowWidth - kPanelWidth; };
        bool clicked = false;
        if (held && !wasHeld && onMenu(x, y)) clicked = menuHolds = true;
        if (!held) menuHolds = false;
        wasHeld = held;
        // --click: as if the mouse were pressed there now. The first comes after one second.
        static size_t clicksDone = 0;
        bool pretendHeld = false;
        if (clicksDone < options.clicks.size() && frameStart - started >= 1.0 + 1.5 * clicksDone) {
            x = options.clicks[clicksDone].first, y = options.clicks[clicksDone].second;
            clicked = pretendHeld = onMenu(x, y);
            ++clicksDone;
        }
        if (scriptClick) {  // --do click
            x = scriptClickAt[0], y = scriptClickAt[1];
            clicked = pretendHeld = onMenu(x, y);
            scriptClick = false;
        }

        // Dragging with the left button anywhere else turns the camera where
        // it stands: drag right to look right, drag up to look up. While the
        // button is down the pointer is hidden and held in place, so it
        // neither moves across the screen nor runs into its edge, and it
        // comes back where it was on release.
        // The ball that marks where the gripper is wanted: a press that starts
        // on it picks it up, and it is held until the button comes up.
        const double viewPoints = menuShown ? windowWidth - kPanelWidth : windowWidth;  // the 3D view's width
        const bool ikOn = menuShown && tipLink >= 0 && haveRanges && !finishing && !askedToFinish &&
                          (source == Source::Pose || source == Source::Compose || source == Source::Edit);
        const bool ikLetGo = ikGrabbed && (!held || !ikOn);
        if (ikLetGo) ikGrabbed = false;
        ikHover = false;
        if (ikOn && ikShown && !onMenu(x, y) && !dragging) {
            double ballX = 0, ballY = 0, depth = 0;
            if (toView(ikTarget, viewPoints, windowHeight, ballX, ballY, depth)) {
                // Its size on screen, and a little more: easier to hit than to miss.
                const double radius = kMarkerRadius / (depth * std::tan(scene.verticalFov / 2)) * windowHeight / 2;
                const double grabWithin = std::max(14.0, 1.6 * radius);
                ikHover = (x - ballX) * (x - ballX) + (y - ballY) * (y - ballY) <= grabWithin * grabWithin;
                if (ikHover && pressedNow) {
                    ikGrabbed = true;
                    // Dragging moves it in the plane that faces the camera. Remember where in
                    // that plane the pointer took hold, so the ball does not jump to the pointer.
                    const Vec3 forward = cameraAxes().forward, ray = rayThrough(x, y, viewPoints, windowHeight);
                    ikGrabOffset = ikTarget - (scene.eye + ray * (dot(ikTarget - scene.eye, forward) / dot(ray, forward)));
                }
            }
        }
        const bool turning = held && !menuHolds && !ikGrabbed;
        if (turning != dragging) {
            glfwSetInputMode(window, GLFW_CURSOR, turning ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
            glfwGetCursorPos(window, &x, &y);  // start measuring the drag from here
        } else if (turning) {
            heading -= (x - mouseX) * kTurnPerPixel;
            pitch -= (y - mouseY) * kTurnPerPixel;
            pitch = std::max(-89 * kDegrees, std::min(89 * kDegrees, pitch));
        }
        dragging = turning, mouseX = x, mouseY = y;

        // W/S or up/down move the camera the way it faces, A/D or left/right
        // move it sideways, at the same speed whatever the frame rate.
        auto down = [&](int letter, int arrow) {
            return glfwGetKey(window, letter) == GLFW_PRESS || glfwGetKey(window, arrow) == GLFW_PRESS;
        };
        const Vec3 facing{std::cos(pitch) * std::cos(heading), std::cos(pitch) * std::sin(heading), std::sin(pitch)};
        const Vec3 sideways{std::sin(heading), -std::cos(heading), 0};  // the camera's right
        const double step = g_editing ? 0 : kMoveSpeed * std::min(frameStart - movedAt, 0.1);  // no moving while a name is typed
        movedAt = frameStart;
        scene.eye = scene.eye + facing * (step * (down(GLFW_KEY_W, GLFW_KEY_UP) - down(GLFW_KEY_S, GLFW_KEY_DOWN))) +
                    sideways * (step * (down(GLFW_KEY_D, GLFW_KEY_RIGHT) - down(GLFW_KEY_A, GLFW_KEY_LEFT)));
        scene.eye.z = std::max(scene.eye.z, kLowestEye);
        scene.target = scene.eye + facing;
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width == 0 || height == 0) {  // minimized
            glfwWaitEventsTimeout(0.1);
            lastFrameStart = -1;  // nothing is drawn, so this is not a frame to time
            continue;
        }

        // Take whatever has arrived; never wait for more. The arm is drawn
        // with the newest sample, and stays where it is when none came.
        if (!options.fixedPose && receiver.drain(sample) > 0) {
            applySample(sample.values);
            drawnAge = unixNow() - sample.t;  // age of the sample when this frame picked it up
            drawnSeq = sample.seq;
            latencySum += drawnAge;
            ++latencyCount;
            ++fresh;
        }

        ikShown = false;
        if (ikOn) {
            const std::vector<IkJoint> chain = ikChain();
            std::vector<double> goal = goalAsModel();
            auto tipOf = [&](const std::vector<double>& values) {
                const Mat4 tip = forwardKinematics(robot, values)[tipLink];
                return Vec3{tip.at(0, 3), tip.at(1, 3), tip.at(2, 3)};
            };
            if (ikGrabbed) {
                // The ball follows the pointer across the plane that faces the camera,
                // and the wheel pushes it away or pulls it nearer.
                const Vec3 ray = rayThrough(x, y, viewPoints, windowHeight);
                const Vec3 held3d = ikTarget - ikGrabOffset;  // the point of that plane the pointer has hold of
                ikTarget = scene.eye + ray * (dot(held3d - scene.eye, facing) / dot(ray, facing)) + ikGrabOffset;
                ikTarget = ikTarget + facing * (g_scrolled * 0.01);
                g_scrolled = 0;
                ikTarget.z = std::max(ikTarget.z, floorAt(ikTarget.x, ikTarget.y) + 0.005);  // not through the platform or the ground
                // From the pose the sliders already ask for, a few steps towards the ball. The
                // ball has moved only a little since the last frame, so a few are enough.
                ikMiss = solveIk(robot, goal, chain, tipLink, ikTarget, 20, depthOf);
                double before[6];
                std::copy(sliderGoal, sliderGoal + 6, before);
                adoptGoal(goal);
                // The pretend arm is stepped towards that pose below. The real arm's
                // script is sent it at once, as when a slider is moved, and takes
                // the arm there at its own capped speed.
                if (source == Source::Edit && !std::equal(before, before + 6, sliderGoal)) sendGoal();
            } else {
                // Not for the real arm: changing to another shape is a large move nobody asked for.
                if (ikLetGo && ikMiss > 0.003 && source != Source::Edit) {
                    // Let go with the gripper short of the ball: the arm may be able to get
                    // there in a different shape from the one it was dragged into. Try for one.
                    if (solveIkAnywhere(robot, goal, chain, tipLink, ikTarget, 16, depthOf) < 0.003 && depthOf(goal) <= 0) adoptGoal(goal);
                    goal = goalAsModel();
                }
                // Left alone, the ball sits where the sliders' pose puts the gripper.
                ikTarget = tipOf(goal);
                ikMiss = 0;
            }
            ikShown = true;
        }

        // One step of the pretend arm towards the pose the sliders ask for.
        const double sinceLed = std::min(std::max(frameStart - ledAt, 0.0), 1.0 / 30);
        ledAt = frameStart;
        if (menuShown && ledReady && !quitSent && (source == Source::Pose || source == Source::Compose)) {
            // Each joint heads for its target at up to kLedSpeed, changes speed by at
            // most kLedAccel, and slows in time to stop on the target (record_sliders.py's follow()).
            double next[6], nextSpeed[6];
            bool moves = false;
            for (int k = 0; k < 6; ++k) {
                const double degree = k < 5 ? kDegrees : 1 / kGripperDegrees;  // one degree in this joint's units
                const double fastest = kLedSpeed * degree, change = kLedAccel * degree * sinceLed;
                const double left = sliderGoal[k] - ledPose[k];
                const double stopping = std::sqrt(2 * kLedAccel * degree * std::fabs(left));
                const double aim = std::copysign(std::min(fastest, stopping), left);
                double speed = ledSpeed[k] + std::min(std::max(aim - ledSpeed[k], -change), change);
                if (std::fabs(left) <= std::fabs(speed) * sinceLed && std::fabs(speed) <= 2 * change) {
                    next[k] = sliderGoal[k], speed = 0;  // close enough and slow enough: arrive
                } else {
                    next[k] = ledPose[k] + speed * sinceLed;
                }
                nextSpeed[k] = speed;
                moves = moves || next[k] != ledPose[k];
            }
            bool blocked = false, byItself = false;  // a joint was stopped, and by the arm itself, not the table
            if (moves) {
                // Not into the table, and not into itself. A step is fine if it leaves the arm
                // clear, or no deeper in than it was, so an arm that starts in can always come out.
                const double depthNow = depthOf(asModel(ledPose));
                auto fine = [&](const double pose[6]) {
                    const double depthThen = depthOf(asModel(pose));
                    return depthThen <= 0 || depthThen <= depthNow;
                };
                if (!fine(next)) {
                    // Keep the joints' moves that are fine by themselves, one after another, so
                    // the arm slides along the table. A joint that is stopped waits where it
                    // is: the others moving on usually makes room for it.
                    double kept[6];
                    std::copy(ledPose, ledPose + 6, kept);
                    for (int k = 0; k < 6; ++k) {
                        if (next[k] == ledPose[k]) continue;
                        kept[k] = next[k];
                        if (fine(kept)) continue;
                        const std::vector<Mat4> refused = forwardKinematics(robot, asModel(kept));
                        if (!blocked) byItself = selfDepthAt(refused) > std::max(tableDepthAt(refused), 0.0);  // the first joint stopped says which
                        kept[k] = ledPose[k], nextSpeed[k] = 0, blocked = true;
                    }
                    std::copy(kept, kept + 6, next);
                }
                const bool moved = !std::equal(next, next + 6, ledPose);
                if (moved) {
                    std::copy(next, next + 6, ledPose);
                    char line[160];
                    std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", next[0], next[1], next[2], next[3], next[4], next[5]);
                    streamer.send(line);
                }
                std::copy(nextSpeed, nextSpeed + 6, ledSpeed);
                // Stopped altogether, with nothing able to move: note since when.
                if (moved || !blocked) {
                    stuckSince = -1;
                } else if (stuckSince < 0) {
                    stuckSince = frameStart;
                }
            } else {
                stuckSince = -1;
            }
            if (blocked && !finishing) {
                toast = byItself ? "The arm is in its own way" : "The table is in the way";
                toastUntil = frameStart + 1.2;
            }
            // Stopped by the table or by itself for a while with no joint able to move: give
            // up on that pose. The sliders go back to where the arm is.
            const bool stuck = stuckSince >= 0 && frameStart - stuckSince > 0.4;
            if (stuck && !finishing && !ikGrabbed) {
                std::copy(ledPose, ledPose + 6, sliderGoal);
                stuckSince = -1;
            }
            // Told to finish: once the arm is back at rest the script is told, and it
            // saves or simply ends. If the table will not let the arm get there this
            // way, the script is told all the same and takes it back itself.
            const bool atRest = std::equal(ledPose, ledPose + 6, restPose) && !moves;
            if (finishing && (atRest || stuck || frameStart - finishAskedAt > 30)) {
                streamer.send("q\n");
                quitSent = true;
            }
        } else if (finishing && !quitSent && (source == Source::Pose || source == Source::Compose)) {
            streamer.send("q\n");  // it never said where the arm was, so there is nothing to take back to rest
            quitSent = true;
        }

        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        items.clear();
        items.push_back(ground);
        items.push_back(platform);
        if (ikShown) {
            // Orange; brighter under the pointer or in hand; red while the gripper cannot reach it.
            marker.material.color = ikMiss > 0.003 ? Vec3{0.86, 0.16, 0.12} : ikGrabbed || ikHover ? Vec3{1.0, 0.66, 0.22} : Vec3{0.96, 0.45, 0.10};
            marker.model = translation(ikTarget);
            items.push_back(marker);
        }
        for (const Part& part : partsToDraw) {
            items.push_back({part.mesh, world[part.link] * part.origin, part.material, true});
        }
        // The 3D view is the part of the window left of the panel.
        const int viewWidth = menuShown ? width - static_cast<int>(std::lround(kPanelWidth * width / windowWidth)) : width;
        renderer.render(std::max(viewWidth, 1), height, scene, items);
        // P: a picture of the 3D view by itself, taken before the panel and the words over the view are drawn.
        if (wantPicture == 1) {
            const std::string name = savePicture(std::max(viewWidth, 1), height);
            toast = name.empty() ? "Could not save the picture" : "Saved screenshots/" + name;
            toastUntil = frameStart + 3;
            wantPicture = 0;
        }
        // Escape backs out of a question the menu is asking; anywhere else it quits.
        if (keyEscape && !menuShown) glfwSetWindowShouldClose(window, GLFW_TRUE);

        if (menuShown) {
            // What the program with the motors on has said since the last frame.
            auto startsWith = [](const std::string& line, const char* prefix) { return line.rfind(prefix, 0) == 0; };
            auto hear = [&](std::string line) {
                // A question the script asked ("Press Enter to ...") ends without a
                // new line, so its answer's first line arrives stuck to it. Drop the question.
                if (startsWith(line, "Press Enter")) {
                    const size_t asked = line.find("... ");
                    line = asked == std::string::npos ? "" : line.substr(asked + 4);
                    if (line.empty()) return;
                }
                std::istringstream in(line);
                std::string first;
                in >> first;
                if (first == "RANGES") {
                    for (int k = 0; k < 6; ++k) in >> sliderLow[k] >> sliderHigh[k];
                    return;
                }
                if (first == "POSE") {
                    for (int k = 0; k < 6; ++k) in >> sliderGoal[k];
                    haveRanges = true;
                    // The pretend arm starts there, at rest and still.
                    std::copy(sliderGoal, sliderGoal + 6, ledPose);
                    std::copy(sliderGoal, sliderGoal + 6, restPose);
                    std::fill(ledSpeed, ledSpeed + 6, 0.0);
                    // An arm can be in the pose it starts in, whatever the model makes of it.
                    self.forgive(forwardKinematics(robot, asModel(sliderGoal)), kSelfClearance);
                    ledReady = true;
                    return;
                }
                if (first == "SUPPLY") {  // the supply voltage now, and its lowest so far
                    in >> liveVolts >> lowestVolts;
                    return;
                }
                if (first == "AT") {  // how far into the recording it is, and how long the recording is
                    double where = 0, total = 0;
                    in >> where >> total;
                    // Not if it was told to jump or pause a moment ago: this may have been said before it heard.
                    if (frameStart - toldAt > 0.15) playAt = where, playHeardAt = frameStart;
                    if (!askedToFinish) playTotal = total;
                    return;
                }
                if (!motorsOn()) return;  // the scripts that move no motors have nothing else to say
                // Keep a record in the terminal too: the menu only has room for the latest line.
                std::printf("[arm] %s\n", line.c_str());
                if (first == "Supply") {
                    armVoltage = line;
                } else if (line.find("has to turn") != std::string::npos) {
                    farJoints.push_back(line.substr(line.find_first_not_of(' ')));
                } else if (startsWith(line, "The arm will move there slowly first")) {
                    // play_on_arm.py is now waiting for Enter before it moves the arm
                    // to where the recording starts. The confirm click covered that.
                    streamer.send("\n");
                    armStatus = "Moving slowly to where the recording starts...";
                } else if (first != "Torque" && !startsWith(line, "The recording starts with the arm")) {
                    const bool routine = first == "Motors" || first == "Going" || first == "Back" || first == "Fold" ||
                                         first == "Playing" || first == "Recording:" || first == "Press" ||
                                         first == "They" ||                       // "They are answering again ..."
                                         (askedToFinish && first == "Stopping");  // stopping because it was asked to
                    if (first == "Back") backAtRest = true;
                    if (first == "Going") playTotal = 0;  // the recording is over; this is the way back
                    if (!askedToFinish || first != "Motors") armStatus = line;
                    // The last thing it says that is not routine is what went wrong, if anything did.
                    if (!routine) armProblem = line;
                }
            };
            if (motorsOn() || source == Source::Compose || source == Source::Pose || source == Source::Recording) {
                for (const std::string& line : streamer.takeLines()) hear(line);
            }
            // A source that has stopped by itself: say how it ended.
            if (source != Source::None && !streamer.running()) {
                noticeIsError = streamer.exitCode() != 0;
                if (motorsOn()) {
                    for (const std::string& line : streamer.takeLines()) hear(line);
                    // Say plainly whether the arm got back to rest, whatever else happened.
                    const std::string atRest = "The arm is back at rest and its motors are off. ";
                    if (!noticeIsError) {
                        notice = (source == Source::Edit ? "" : "Played " + playing + ". ") + atRest + armVoltage;
                    } else if (backAtRest && armProblem.empty()) {
                        notice = "Stopped early. " + atRest + armVoltage;
                        noticeIsError = false;
                    } else if (backAtRest) {
                        notice = armProblem + " " + atRest + armVoltage;
                    } else {
                        notice = (armProblem.empty() ? streamer.lastLine() : armProblem) + " The arm did NOT get back to rest.";
                    }
                    std::printf("[arm] finished with exit code %d\n", streamer.exitCode());
                    if (quitWhenAtRest) break;
                } else if (source == Source::Recording) {
                    notice = noticeIsError ? "Could not play " + playing + ": " + streamer.lastLine()
                                           : "Finished " + playing + ". The arm is back at rest.";
                } else if (source == Source::Pose) {
                    notice = noticeIsError ? "Edit servos stopped: " + streamer.lastLine() : "";
                } else if (source == Source::Record || source == Source::Compose) {
                    const std::string file = recordingsDir + "/" + playing + ".txt";
                    if (noticeIsError) {
                        notice = "Could not record: " + streamer.lastLine();
                    } else if (!std::filesystem::exists(file)) {
                        notice = "Cancelled. Nothing was recorded.";  // stopped before the first sample was saved
                    } else {
                        // Say plainly that it is over, and what there is to show for it.
                        const std::string length = clockTime(recordingSeconds(file));
                        notice = "Recording stopped. Saved " + playing + ", " + length + " long.";
                        toast = "Stopped: saved " + playing + " (" + length + ")";
                        toastUntil = frameStart + 4;
                    }
                    countdownUntil = 0;
                    recLive = finishing = false;
                    scannedAt = -10;  // look for it now
                } else {
                    notice = noticeIsError ? "Live stopped: " + streamer.lastLine() : "Live stopped.";
                }
                source = Source::None;
            }
            // Look for recordings again every two seconds, so a new one shows up by itself.
            if (frameStart - scannedAt > 2) {
                scannedAt = frameStart;
                std::vector<std::pair<std::filesystem::file_time_type, std::string>> found;
                std::error_code ignored;
                for (const auto& entry : std::filesystem::directory_iterator(recordingsDir, ignored)) {
                    if (entry.path().extension() == ".txt") {
                        found.push_back({entry.last_write_time(ignored), entry.path().stem().string()});
                    }
                }
                std::sort(found.rbegin(), found.rend());  // newest first
                recordings.clear();
                for (const auto& [written, name] : found) {
                    recordings.push_back(name);
                    // How long it lasts, read from the file the first time and whenever the file changes.
                    auto known = lengths.find(name);
                    if (known == lengths.end() || known->second.first != written) {
                        lengths[name] = {written, recordingSeconds(recordingsDir + "/" + name + ".txt")};
                    }
                }
            }
            // The countdown to a new recording has reached zero: begin.
            if (countdownUntil > 0 && frameStart >= countdownUntil) {
                countdownUntil = 0;
                if (!pendingCompose.empty()) {
                    const std::string name = pendingCompose;
                    pendingCompose.clear();
                    startSource(Source::Compose, name);
                } else if (source == Source::Record) {
                    streamer.send("go\n");  // record.py has been reading the arm all along; now it saves
                    samplesAtGo = receiver.received;
                }
            }
            // It counts as recording from the first sample that is saved: for the
            // real arm the first to arrive after "go", for the sliders once they are up.
            if (!recLive && countdownUntil == 0 &&
                ((source == Source::Record && receiver.received > samplesAtGo) || (source == Source::Compose && haveRanges))) {
                recLive = true;
                recordStartedAt = frameStart;
            }
            const double countdownLeft = countdownUntil > 0 ? countdownUntil - frameStart : 0;
            const std::string countingFor = !pendingCompose.empty() ? pendingCompose : playing;  // the recording about to begin

            // The keys the menu answers to. Space: pause or carry on with what is
            // playing on screen, or send the real arm back to rest, which is what its Stop button does.
            if (keySpace && source == Source::Recording) {
                togglePause();
            } else if (keySpace && source == Source::ArmPlayback && !needsGoAhead) {
                askToFinish();
            }
            const bool idleOnRecording = page == Page::Recording && source == Source::None && !renaming;
            const bool playKey = keySpace && idleOnRecording;      // Space on a recording's page: Play
            const bool deleteKey = keyDelete && idleOnRecording;   // Delete there: asks, as the button does
            if (keyEscape) {
                // Escape says no to a question, or calls off a countdown; with neither it quits.
                if (countdownUntil > 0) {
                    cancelCountdown();
                } else if (!motorsOn() && page == Page::ConfirmEdit) {
                    page = Page::Main;
                } else if (!motorsOn() && (page == Page::ConfirmArmPlayback || page == Page::ConfirmDelete)) {
                    page = Page::Recording;
                } else {
                    glfwSetWindowShouldClose(window, GLFW_TRUE);
                }
            }

            const double wheel = g_scrolled;  // wheel movement since the last frame; only the list uses it
            g_scrolled = 0;
            // --type: as if this had been typed, half a second after the last pretend click.
            static bool typedYet = false;
            if (!options.type.empty() && !typedYet && frameStart - started >= 1.0 + 1.5 * options.clicks.size()) {
                typedYet = true;
                for (char c : options.type) {
                    if (c == '<') {
                        g_presses.push_back({Key::Backspace});
                    } else if (c == '^') {
                        g_presses.push_back({Key::SelectAll});
                    } else if (c == '[') {
                        g_presses.push_back({Key::Left});
                    } else if (c == '{') {
                        g_presses.push_back({Key::Left, true});
                    } else {
                        g_presses.push_back({Key::Type, false, false, c});
                    }
                }
                g_enter = true;
            }
            ui.keys(g_presses, g_enter, g_escape);
            g_presses.clear();
            g_enter = g_escape = false;
            // While the camera is being turned the pointer is hidden, so nothing should light up under it.
            ui.begin(width, height, static_cast<double>(width) / windowWidth, dragging ? -1 : x, dragging ? -1 : y, clicked,
                     menuHolds || pretendHeld);
            const Color white{1, 1, 1, 1};
            const double panelX = windowWidth - kPanelWidth;
            const double left = panelX + 10, inner = kPanelWidth - 20;  // where the panel's contents go
            const double pad = 6;                                        // how far controls sit inside a section
            const double buttonHeight = 26, rowHeight = 26;

            // The panel: a strip across the top with its tab, like a docked Isaac Sim window.
            ui.rect(panelX, 0, kPanelWidth, windowHeight, theme::panel);
            ui.rect(panelX, 0, kPanelWidth, 30, theme::bar);
            ui.rect(panelX - 1, 0, 1, windowHeight, {0, 0, 0, 0.55f});
            const std::string tab = "SO-101 Simulator";
            ui.rect(panelX + 6, 5, ui.textWidth(tab, 12.5) + 28, 32, theme::panel, 4);
            ui.text(panelX + 20, 5 + (25 - 12.5 * 1.36) / 2, tab, 12.5, theme::text);
            double at = 40;

            // A section's header that cannot be folded: a heading for the page below it.
            auto heading = [&](const std::string& words) {
                bool open = true;
                ui.section(left, at, inner, words, open);
                at += 30;
            };

            // The message box: what is happening, or how the last thing ended.
            const char* const kMotorWarning = "This switches the real arm's motors on, and the arm goes stiff. If it is not"
                                              " folded at rest it folds itself there first. Keep your hands clear.";
            char rate[64];
            std::snprintf(rate, sizeof rate, "%.0f samples a second", shownRate);
            std::string status;
            bool warn = false;
            if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                status = kMotorWarning;
                warn = true;
            } else if (page == Page::ConfirmDelete) {
                status = "Delete the recording " + chosen + "? This cannot be undone.";
                warn = true;
            } else if (motorsOn()) {
                if (quitWhenAtRest) {
                    status = "Going back to rest, then quitting. Close the window again to quit now.";
                } else if (needsGoAhead && !askedToFinish) {
                    status = "The recording does not start at rest. The arm will first move there slowly:";
                    for (const std::string& joint : farJoints) status += " " + joint + ".";
                    warn = true;  // not reached while the simulator answers that question itself
                } else {
                    status = armStatus;
                }
            } else if (countdownUntil > 0) {
                status = "Recording " + countingFor + " starts in " + std::to_string(static_cast<int>(std::ceil(countdownLeft))) + "." +
                         (source == Source::Record ? " Get your hands on the arm; nothing is saved until the count reaches zero."
                                                   : " The sliders appear when the count reaches zero.");
            } else if (source == Source::Record && !recLive) {
                status = "Recording " + playing + ": connecting to the arm...";
            } else if (source == Source::Record) {
                status = "Recording " + playing + ", " + clockTime(frameStart - recordStartedAt) +
                         ". Move the arm by hand. Start and finish folded at rest if you will play it on the real arm.";
            } else if (source == Source::Compose && finishing) {
                status = "Finishing " + playing + ": the arm on screen goes back to rest, then it is saved.";
            } else if (source == Source::Compose) {
                status = "Recording " + playing + (recLive ? ", " + clockTime(frameStart - recordStartedAt) : "") +
                         ". The sliders move the arm on screen; the real arm is not touched.";
            } else if (source == Source::Pose && finishing) {
                status = "Going back to rest...";
            } else if (source == Source::Pose) {
                status = "Edit servos, on screen only. Move the sliders or drag the orange ball; the real arm is not touched.";
            } else if (!notice.empty()) {
                status = notice;
                warn = noticeIsError;
            } else if (source == Source::Live) {
                status = shownRate > 0 ? std::string("Live: following the real arm, ") + rate + "." : "Live: connecting to the arm...";
            } else if (source == Source::Recording) {
                status = (playPaused ? "Paused " : "Playing ") + playing + " on screen only.";
            } else if (shownRate > 0) {
                status = std::string("Receiving ") + rate + " from a streamer started outside this window.";
            } else {
                status = "Nothing is arriving. Pick a source.";
            }
            {
                // Room for two lines even when there is one, so the controls do not jump about as the message changes.
                const double words = std::max(2 * 12 * 1.35, ui.paragraphHeight(inner - 24, status, 12));
                ui.rect(left, at, inner, words + 16, theme::field, 3);
                if (warn) ui.rect(left, at, 3, words + 16, theme::warning, 1.5);  // an amber edge on anything that needs a second look
                ui.paragraph(left + 12, at + 8, inner - 24, status, 12, warn ? theme::warning : theme::text);
                at += words + 16 + 10;
                shownStatus = status, shownWarning = warn;
            }
            if (motorsOn()) {
                // The real arm's supply voltage, twice a second from the script driving it. It sags when the
                // motors work hard, and the servos cut out below 4.0 V: amber means it is getting close.
                const double rowTop = at + (22 - 12 * 1.36) / 2;
                ui.text(left + pad + 2, rowTop, "Supply", 12, theme::label);
                if (liveVolts > 0) {
                    char now[32], lowest[48];
                    std::snprintf(now, sizeof now, "%.1f V", liveVolts);
                    std::snprintf(lowest, sizeof lowest, "lowest %.1f V", lowestVolts);
                    ui.text(left + pad + 68, rowTop, now, 12, liveVolts < kLowVolts ? theme::warning : white);
                    ui.text(left + inner - pad - 2 - ui.textWidth(lowest, 12), rowTop, lowest, 12,
                            lowestVolts < kLowVolts ? theme::warning : theme::faint);
                } else {
                    ui.text(left + pad + 68, rowTop, "-", 12, theme::faint);
                }
                at += 28;
            }

            // One slider per joint, for Edit servos and for recording with the
            // sliders. Moving one sends the whole pose to the script, which is
            // what moves the arm, real or pretend; the arm on screen shows where that arm has got to.
            auto drawSliders = [&]() {
                heading("Servos");
                bool moved = false;
                for (int k = 0; k < 6; ++k) {
                    double fraction = (sliderGoal[k] - sliderLow[k]) / (sliderHigh[k] - sliderLow[k]);
                    char value[32];
                    if (k == 5) {
                        std::snprintf(value, sizeof value, "%.0f%%", sliderGoal[k] * 100);
                    } else {
                        std::snprintf(value, sizeof value, "%+.0f deg", sliderGoal[k] / kDegrees);
                    }
                    if (ui.slider(k, left + pad, at, inner - 2 * pad, kJointLabels[k], value, fraction)) {
                        sliderGoal[k] = sliderLow[k] + fraction * (sliderHigh[k] - sliderLow[k]);
                        moved = true;
                    }
                    at += 26;
                }
                // The real arm's script is sent the pose at once; the pretend arm is stepped towards it each frame.
                if (moved && source == Source::Edit) sendGoal();
                at += 6;
            };
            // Under the sliders, for the pretend arm: where the ball that the gripper follows is.
            auto drawTarget = [&]() {
                if (!ikShown) return;
                heading("Gripper target");
                const double rowTop = at + (22 - 12 * 1.36) / 2;
                char place[64];
                std::snprintf(place, sizeof place, "x %.1f  y %.1f  z %.1f cm", ikTarget.x * 100, ikTarget.y * 100, ikTarget.z * 100);
                ui.text(left + pad + 2, rowTop, "Position", 12, theme::label);
                ui.text(left + pad + 76, rowTop, place, 12, white);
                at += 24;
                char reach[48] = "on target";
                if (ikMiss > 0.003) std::snprintf(reach, sizeof reach, "%.1f cm out of reach", ikMiss * 100);
                ui.text(left + pad + 2, at + (22 - 12 * 1.36) / 2, "Reach", 12, theme::label);
                ui.text(left + pad + 76, at + (22 - 12 * 1.36) / 2, reach, 12, ikMiss > 0.003 ? theme::warning : white);
                at += 28;
                at += ui.paragraph(left + pad + 2, at, inner - 2 * pad - 4,
                                   "Drag the orange ball at the gripper in the 3D view: the arm works out its own joint"
                                   " angles (inverse kinematics). Scroll while dragging to push it away or pull it nearer.",
                                   11, theme::faint) + 10;
            };
            // A full-width button, and a pair sharing the width.
            auto wide = [&](const std::string& words, bool active = false) {
                const bool pressed = ui.button(left + pad, at, inner - 2 * pad, buttonHeight, words, active);
                at += buttonHeight + 4;
                return pressed;
            };
            const double half = (inner - 2 * pad - 4) / 2;

            if (motorsOn()) {
                // The motors are on: only what belongs to that is offered.
                if (askedToFinish) {
                    // Nothing to press while the arm folds itself away.
                } else if (source == Source::ArmPlayback && needsGoAhead) {
                    if (wide("Go ahead")) {
                        streamer.send("\n");  // the Enter play_on_arm.py is waiting for
                        needsGoAhead = false;
                    }
                    if (wide("Cancel")) askToFinish();
                } else if (source == Source::ArmPlayback) {
                    if (wide("Stop: back to rest")) askToFinish();
                } else if (haveRanges) {
                    drawSliders();
                    drawTarget();
                    if (wide("Done")) askToFinish();
                }
            } else if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                const bool edit = page == Page::ConfirmEdit;
                if (wide(edit ? "Switch the motors on" : "Switch the motors on and play")) {
                    page = edit ? Page::Main : Page::Recording;
                    startSource(edit ? Source::Edit : Source::ArmPlayback, edit ? "" : chosen);
                }
                if (wide("Cancel")) page = edit ? Page::Main : Page::Recording;
            } else if (page == Page::ConfirmDelete) {
                if (wide("Delete") || keyEnter) {
                    if (source == Source::Recording && playing == chosen) {  // it is playing on screen: stop that first
                        streamer.stop();
                        source = Source::None;
                    }
                    std::error_code failed;
                    std::filesystem::remove(recordingsDir + "/" + chosen + ".txt", failed);
                    notice = failed ? "Could not delete " + chosen + ": " + failed.message() : "Deleted " + chosen + ".";
                    noticeIsError = static_cast<bool>(failed);
                    scannedAt = -10;  // list the recordings again now
                    page = Page::Main;
                }
                if (wide("Cancel")) page = Page::Recording;
            } else if (countdownUntil > 0) {
                // Counting down to a recording: the only thing to do is call it off.
                if (wide("Cancel")) cancelCountdown();
            } else if (source == Source::Record) {
                // Space stops it too: the hands are on the arm, not the mouse.
                if (wide("Stop and save (Space)") || keySpace) streamer.stop();
            } else if (source == Source::Compose && finishing) {
                // Nothing to press while the pretend arm goes back to rest and the file is saved.
            } else if (source == Source::Compose) {
                if (haveRanges) drawSliders();
                drawTarget();
                // Told to finish, the script adds the way back to rest and saves by itself.
                if (wide("Stop and save (Space)") || keySpace) beginFinish();
            } else if (source == Source::Pose && finishing) {
                // Nothing to press while the pretend arm goes back to rest.
            } else if (source == Source::Pose) {
                if (haveRanges) drawSliders();
                drawTarget();
                if (wide("Done")) beginFinish();
            } else if (page == Page::NewRecording) {
                // How to make it: by moving the real arm by hand, or with the sliders on screen.
                if (ui.button(left, at, 64, 22, "< Back", false)) page = Page::Main;
                at += 30;
                heading("New recording");
                ui.text(left + pad + 2, at + (26 - 12 * 1.36) / 2, "Name", 12, theme::label);
                const bool entered = ui.textField(1, left + pad + 60, at, inner - 2 * pad - 60, nameTyped, kLongestName) == 1;
                at += 32;
                ui.toggle(left + pad, at, inner - 2 * pad, "Use the real arm", recordRealArm);
                at += 24;
                ui.paragraph(left + pad + 2, at, inner - 2 * pad - 4,
                             recordRealArm ? "Move the arm by hand. Its motors stay off."
                                           : "Move sliders on screen. The real arm is not touched.",
                             11, theme::faint);
                at += 2 * 11 * 1.35 + 10;  // room for two lines either way, so Start stays put
                if (wide("Start") || entered) {
                    const std::string name = trimmed(nameTyped);
                    if (name.empty()) {
                        notice = "Give the recording a name first.";
                        noticeIsError = true;
                    } else if (std::filesystem::exists(recordingsDir + "/" + name + ".txt")) {
                        notice = "There is already a recording called " + name + ". Pick another name.";
                        noticeIsError = true;
                    } else {
                        page = Page::Main;
                        notice.clear();
                        if (recordRealArm) {
                            // Start reading the arm now, so the screen follows it through
                            // the countdown and a missing arm is found out before it ends.
                            startSource(Source::Record, name);
                            if (source == Source::Record) countdownUntil = frameStart + kCountdown;
                        } else {
                            pendingCompose = name;
                            countdownUntil = frameStart + kCountdown;
                        }
                    }
                }
            } else if (page == Page::Recording) {
                // A recording's own page: what to do with it.
                if (ui.button(left, at, 64, 22, "< Back", false)) page = Page::Main;
                at += 30;
                heading("Recording");
                ui.text(left + pad + 2, at + (26 - 12 * 1.36) / 2, "Name", 12, theme::label);
                if (source == Source::None) {
                    // The name is a text box: click it and type to rename the
                    // recording. Enter or "Save name" renames the file; Escape or
                    // Cancel puts the old name back.
                    const int key = ui.textField(2, left + pad + 60, at, inner - 2 * pad - 60, nameTyped, kLongestName);
                    at += 32;
                    const std::string name = trimmed(nameTyped);
                    renaming = ui.typingIn(2) || name != chosen;
                    bool save = key == 1, cancel = key == -1;
                    if (renaming) {
                        save = ui.button(left + pad, at, half, buttonHeight, "Save name", false) || save;
                        cancel = ui.button(left + pad + half + 4, at, half, buttonHeight, "Cancel", false) || cancel;
                        at += buttonHeight + 10;
                    }
                    if (cancel || (save && name == chosen)) {
                        nameTyped = chosen;
                    } else if (save && name.empty()) {
                        notice = "A recording needs a name.";
                        noticeIsError = true;
                    } else if (save && std::filesystem::exists(recordingsDir + "/" + name + ".txt")) {
                        notice = "There is already a recording called " + name + ". Pick another name.";
                        noticeIsError = true;
                    } else if (save) {
                        std::error_code failed;
                        std::filesystem::rename(recordingsDir + "/" + chosen + ".txt", recordingsDir + "/" + name + ".txt", failed);
                        notice = failed ? "Could not rename " + chosen + ": " + failed.message() : "Renamed " + chosen + " to " + name + ".";
                        noticeIsError = static_cast<bool>(failed);
                        if (!failed) chosen = name;
                        nameTyped = chosen;
                        scannedAt = -10;  // list the recordings again now
                    }
                } else {
                    // Not while it is playing: the file is in use under its old name.
                    ui.text(left + pad + 68, at + (26 - 13 * 1.36) / 2, chosen, 13, white);
                    at += 32;
                }
                // How long it lasts.
                ui.text(left + pad + 2, at + (22 - 12 * 1.36) / 2, "Length", 12, theme::label);
                ui.text(left + pad + 68, at + (22 - 12 * 1.36) / 2, lengths.count(chosen) ? clockTime(lengths[chosen].second) : "-",
                        12, theme::text);
                at += 26;
                // Not while something is playing: the box says how the next Play
                // goes, and changing it mid-play would make it disagree with what is happening.
                ui.toggle(left + pad, at, inner - 2 * pad, "Move the real arm", withRealArm, source == Source::None);
                at += 30;
                auto onScreen = [&]() { return source == Source::Recording && playing == chosen; };
                if (onScreen()) {
                    // Playing on screen: how far it has got, as a bar that can be
                    // clicked or dragged to jump about in the recording, then Pause and Stop.
                    double fraction = playTotal > 0 ? std::min(playAt / playTotal, 1.0) : 0;
                    if (ui.progress(100, left + pad, at, inner - 2 * pad, fraction, playTotal > 0)) {
                        playAt = fraction * playTotal;
                        toldAt = frameStart;
                        char line[48];
                        std::snprintf(line, sizeof line, "seek %.2f\n", playAt);
                        streamer.send(line);
                    }
                    at += 16;
                    const std::string total = clockTime(playTotal);
                    ui.text(left + pad + 1, at, clockTime(playAt), 11, theme::label);
                    ui.text(left + inner - pad - 1 - ui.textWidth(total, 11), at, total, 11, theme::label);
                    at += 20;
                    if (ui.button(left + pad, at, half, buttonHeight, playPaused ? "Resume" : "Pause", false)) togglePause();
                    if (ui.button(left + pad + half + 4, at, half, buttonHeight, "Stop", false)) {
                        streamer.stop();
                        source = Source::None;
                    }
                    at += buttonHeight + 4;
                } else {
                    // One Play button. With the box ticked, the real arm plays the
                    // recording and the arm on screen follows it, which needs a yes
                    // first because it switches the motors on. Unticked, only the
                    // arm on screen moves.
                    if (wide("Play") || playKey) {
                        if (withRealArm) {
                            page = Page::ConfirmArmPlayback;
                        } else {
                            startSource(Source::Recording, chosen);
                        }
                    }
                    if (source != Source::None && !onScreen()) {  // something else is running
                        if (wide("Stop")) {
                            streamer.stop();
                            source = Source::None;
                        }
                    }
                }
                // How playback on screen goes: its speed, and whether it starts again
                // at the end. Both can be changed while it plays. The real arm always
                // plays a recording once, at the speed it was made.
                if (onScreen() || !withRealArm) {
                    at += 4;
                    ui.text(left + pad + 2, at + (22 - 12 * 1.36) / 2, "Speed", 12, theme::label);
                    const double speeds[4] = {0.25, 0.5, 1, 2};
                    const char* const names[4] = {"0.25x", "0.5x", "1x", "2x"};
                    const double each = (inner - 2 * pad - 60 - 3 * 4) / 4;
                    for (int i = 0; i < 4; ++i) {
                        const bool picked = ui.button(left + pad + 60 + i * (each + 4), at, each, 22, names[i], playSpeed == speeds[i]);
                        if (picked && playSpeed != speeds[i]) {
                            playSpeed = speeds[i];
                            if (onScreen()) streamer.send("speed " + std::to_string(playSpeed) + "\n");
                        }
                    }
                    at += 28;
                    if (ui.toggle(left + pad, at, inner - 2 * pad, "Loop", playLoop) && onScreen()) {
                        streamer.send(playLoop ? "loop 1\n" : "loop 0\n");
                    }
                    at += 26;
                }
                // Not while it is playing: the file is in use under its old name.
                if (source == Source::None && !renaming) {
                    at += 6;
                    if (ui.button(left + pad, at, half, buttonHeight, "Rename", false)) {
                        notice.clear();
                        ui.focus(2);  // the name box, ready to type in at once
                    }
                    if (ui.button(left + pad + half + 4, at, half, buttonHeight, "Delete", false) || deleteKey) page = Page::ConfirmDelete;
                    at += buttonHeight + 4;
                }
            } else {
                // The main page: three sections that fold away, as in Isaac Sim's Property panel.
                if (ui.section(left, at, inner, "Source", openSource)) {
                    at += 30;
                    if (wide("Live arm", source == Source::Live) && source != Source::Live) startSource(Source::Live, "");
                    at += 6;
                } else {
                    at += 28;
                }
                if (ui.section(left, at, inner, "Control", openControl)) {
                    at += 30;
                    // One way to pose the arm: a slider for each servo, and a ball at the
                    // gripper to drag about, which works the sliders by inverse kinematics.
                    // With the box ticked both drive the real arm, which needs a yes first
                    // because it switches the motors on. Unticked, they only pose the arm on screen.
                    if (wide("Edit servos / move gripper")) {
                        if (editRealArm) {
                            page = Page::ConfirmEdit;
                        } else {
                            startSource(Source::Pose, "");
                        }
                    }
                    ui.toggle(left + pad, at, inner - 2 * pad, "Move the real arm", editRealArm, source == Source::None);
                    at += 28;
                } else {
                    at += 28;
                }
                if (ui.section(left, at, inner, "Recordings", openRecordings)) {
                    at += 30;
                    if (wide("+ New recording")) {
                        nameTyped = nextTakeName();  // a name to start from; it can be typed over
                        notice.clear();
                        page = Page::NewRecording;
                    }
                    at += 2;
                    // The list: eight rows show at a time; the mouse wheel over it scrolls the rest into view.
                    const size_t kRows = 8;
                    const size_t hidden = recordings.size() > kRows ? recordings.size() - kRows : 0;
                    const size_t rows = std::min(kRows, recordings.size());
                    const double listLeft = left + pad, listWidth = inner - 2 * pad;
                    const double listTop = at, listHeight = std::max<size_t>(rows, 1) * rowHeight + 4;
                    ui.rect(listLeft, listTop, listWidth, listHeight, theme::field, 3);
                    if (ui.hovering(listLeft, listTop, listWidth, listHeight)) scrollLeftOver += wheel;
                    const int whole = static_cast<int>(scrollLeftOver);  // whole rows; a trackpad sends fractions
                    scrollLeftOver -= whole;
                    // Scrolling up (positive) brings earlier rows back.
                    const long wanted = static_cast<long>(firstShown) - whole;
                    firstShown = static_cast<size_t>(std::max(0L, std::min(static_cast<long>(hidden), wanted)));
                    const double rowWidth = listWidth - 4 - (hidden ? 8 : 0);  // room for the scroll bar
                    if (recordings.empty()) ui.text(listLeft + 10, listTop + 2 + (rowHeight - 12 * 1.36) / 2, "None yet", 12, theme::faint);
                    for (size_t i = 0; i < rows; ++i) {
                        const std::string& name = recordings[firstShown + i];
                        const bool current = source == Source::Recording && playing == name;
                        const double rowTop = listTop + 2 + i * rowHeight;
                        // Opens the recording's own page; the ">" says there is more behind it.
                        if (ui.row(listLeft + 2, rowTop, rowWidth, rowHeight, name, current)) {
                            chosen = name;
                            nameTyped = name;  // what the page's name box starts with
                            renaming = false;
                            page = Page::Recording;
                        }
                        ui.text(listLeft + rowWidth - 14, rowTop + (rowHeight - 12 * 1.36) / 2, ">", 12, current ? white : theme::faint);
                        // How long it lasts, on the right.
                        const std::string length = clockTime(lengths[name].second);
                        ui.text(listLeft + rowWidth - 24 - ui.textWidth(length, 11.5), rowTop + (rowHeight - 11.5 * 1.36) / 2, length, 11.5,
                                current ? white : theme::faint);
                    }
                    if (hidden) {
                        // A scroll bar: how much of the list is showing, and where.
                        const double barHeight = listHeight - 8, thumb = barHeight * kRows / recordings.size();
                        ui.rect(listLeft + listWidth - 7, listTop + 4 + (barHeight - thumb) * firstShown / hidden, 4, thumb, theme::faint, 2);
                    }
                    at += listHeight + 10;
                } else {
                    at += 28;
                }
                if (source != Source::None) {
                    if (wide("Stop")) {
                        streamer.stop();
                        source = Source::None;
                    }
                }
            }
            // The foot of the panel, on every page: the views, a picture of the view, and what the keys do.
            {
                const char* const kHints = "W A S D or arrows move the camera; drag in the view to look around. Space plays or"
                                           " pauses. Shift-P saves the whole window. Esc quits.";
                const double hintsHeight = ui.paragraphHeight(inner - 4, kHints, 11);
                double foot = windowHeight - 10 - hintsHeight - 8 - 3 * (22 + 4) - 18;
                ui.text(left + 2, foot, "View", 11, theme::faint);
                foot += 18;
                const char* const names[4] = {"Home (R)", "Front (1)", "Side (2)", "Top (3)"};
                const double each = (inner - 3 * 4) / 4;
                for (int view = 0; view < 4; ++view) {
                    if (ui.button(left + view * (each + 4), foot, each, 22, names[view], false)) setView(view);
                }
                foot += 22 + 4;
                if (ui.button(left, foot, inner, 22, "Save a picture of the view (P)", false)) wantPicture = 1;  // taken next frame
                foot += 22 + 4;
                // A film of the whole window. Lit while one is being made; the same button stops and saves it.
                if (ui.button(left, foot, inner, 22, video.filming() ? "Stop video (V)" : "Record video (V)", video.filming())) wantVideo = true;
                foot += 22 + 8;
                ui.paragraph(left + 2, foot, inner - 4, kHints, 11, theme::faint);
            }

            // ---- Over the 3D view, as Isaac Sim's viewport has ----
            // Top left: what kind of view this is, and what the arm on screen is following.
            std::string following = "Idle";
            if (source == Source::Live) following = "Live arm";
            if (source == Source::Recording) following = (playPaused ? "Paused " : "Playing ") + playing;
            if (source == Source::Record || source == Source::Compose) following = "Recording " + playing;
            if (countdownUntil > 0) following = "Getting ready: " + countingFor;
            if (source == Source::Edit) following = "Edit servos";
            if (source == Source::Pose) following = "Edit servos, on screen";
            if (source == Source::ArmPlayback) following = "Playing " + playing + " on the arm";
            shownFollowing = following;
            double chipLeft = 10;
            std::vector<std::string> chips = {"Perspective", following};
            if (frameStart < toastUntil) chips.push_back(toast);  // for a moment: the picture just saved
            for (const std::string& words : chips) {
                const double chipWidth = ui.textWidth(words, 12) + 20;
                ui.rect(chipLeft, 10, chipWidth, 24, {0.122f, 0.129f, 0.137f, 0.86f}, 4);
                ui.text(chipLeft + 10, 10 + (24 - 12 * 1.36) / 2, words, 12, theme::text);
                chipLeft += chipWidth + 6;
            }
            // Top right: the rates.
            {
                char words[3][48];
                std::snprintf(words[0], sizeof words[0], "FPS: %.0f", shownFps);
                std::snprintf(words[1], sizeof words[1], "Samples: %.0f/s", shownRate);
                std::snprintf(words[2], sizeof words[2], "Latency: %.1f ms", shownLatency);
                const int lines = shownRate > 0 ? 3 : 1;
                for (int i = 0; i < lines && shownFps > 0; ++i) {
                    const double textLeft = panelX - 14 - ui.textWidth(words[i], 12);
                    ui.text(textLeft + 1, 12 + i * 17 + 1, words[i], 12, {0, 0, 0, 0.55f});  // a shadow, to read over a bright sky
                    ui.text(textLeft, 12 + i * 17, words[i], 12, white);
                }
            }
            // A recording's start and stop, where they cannot be missed.
            if (countdownUntil > 0) {
                // The count, large, in the middle of the view.
                const double middleX = panelX / 2, middleY = windowHeight / 2.0, box = 150, size = 84;
                const std::string count = std::to_string(static_cast<int>(std::ceil(countdownLeft)));
                const std::string caption = "Recording starts in";
                ui.rect(middleX - box / 2, middleY - box / 2, box, box, {0.10f, 0.10f, 0.11f, 0.84f}, 18);
                ui.text(middleX - ui.textWidth(caption, 12) / 2, middleY - box / 2 + 14, caption, 12, theme::text);
                ui.text(middleX - ui.textWidth(count, size) / 2, middleY - size * 1.36 / 2 + 10, count, size, white);
            } else if (source == Source::Record || source == Source::Compose) {
                // Top middle: red with a blinking dot while samples are being saved, grey before and amber after.
                std::string words = "REC  " + clockTime(frameStart - recordStartedAt);
                Color back{0.80f, 0.12f, 0.10f, 0.95f};
                if (finishing) {
                    words = "Finishing...";
                    back = {0.62f, 0.42f, 0.08f, 0.95f};
                } else if (!recLive) {
                    words = "Connecting...";
                    back = {0.122f, 0.129f, 0.137f, 0.86f};
                }
                const bool dot = recLive && !finishing;
                const double chipWidth = ui.textWidth(words, 13) + (dot ? 44 : 24), chipX = panelX / 2 - chipWidth / 2;
                ui.rect(chipX, 10, chipWidth, 28, back, 5);
                if (dot && std::fmod(frameStart, 1.0) < 0.6) ui.rect(chipX + 11, 10 + 9, 10, 10, white, 5);
                ui.text(chipX + (dot ? 32 : 12), 10 + (28 - 13 * 1.36) / 2, words, 13, white);
            }
            // From the gripper on screen to the ball, while they are apart: the arm is
            // on its way there, or, in amber, cannot get there.
            if (ikShown) {
                const Vec3 tip{world[tipLink].at(0, 3), world[tipLink].at(1, 3), world[tipLink].at(2, 3)};
                double fromX = 0, fromY = 0, toX = 0, toY = 0, depth = 0;
                if (length(ikTarget - tip) > 0.004 && toView(tip, panelX, windowHeight, fromX, fromY, depth) &&
                    toView(ikTarget, panelX, windowHeight, toX, toY, depth) && toX < panelX && fromX < panelX) {
                    ui.line(fromX, fromY, toX, toY, 1.5, ikMiss > 0.003 ? theme::warning : Color{1, 1, 1, 0.7f});
                }
            }
            // Bottom middle, while a recording plays: how far through it is.
            if (playTotal > 0 && (source == Source::Recording || source == Source::ArmPlayback)) {
                // The real arm says where it is twice a second; in between, the clock carries it on.
                double shownAt = source == Source::ArmPlayback ? playAt + (frameStart - playHeardAt) : playAt;
                shownAt = std::max(0.0, std::min(shownAt, playTotal));
                const double stripWidth = std::min(440.0, panelX - 240), stripTop = windowHeight - 42;
                if (stripWidth > 160) {
                    const double stripLeft = (panelX - stripWidth) / 2;
                    const std::string total = clockTime(playTotal);
                    ui.rect(stripLeft, stripTop, stripWidth, 26, {0.122f, 0.129f, 0.137f, 0.86f}, 4);
                    ui.text(stripLeft + 12, stripTop + (26 - 12 * 1.36) / 2, clockTime(shownAt), 12, theme::text);
                    ui.text(stripLeft + stripWidth - 12 - ui.textWidth(total, 12), stripTop + (26 - 12 * 1.36) / 2, total, 12, theme::text);
                    double fraction = shownAt / playTotal;
                    ui.progress(101, stripLeft + 52, stripTop + 5, stripWidth - 104, fraction, false);
                }
            }
            // Bottom left: which way the world's axes point from here. X red, Y green, Z blue.
            {
                const Vec3 above = cross(sideways, facing);  // the camera's up
                struct Axis {
                    Vec3 direction;
                    Color color;
                    const char* name;
                };
                Axis axes[3] = {{{1, 0, 0}, {0.90f, 0.27f, 0.24f, 1}, "X"},
                                {{0, 1, 0}, {0.50f, 0.76f, 0.16f, 1}, "Y"},
                                {{0, 0, 1}, {0.26f, 0.56f, 0.93f, 1}, "Z"}};
                // The ones pointing away from the camera first, so the nearer ones are drawn over them.
                std::sort(axes, axes + 3, [&](const Axis& a, const Axis& b) { return dot(a.direction, facing) > dot(b.direction, facing); });
                const double originX = 54, originY = windowHeight - 54, reach = 36;
                for (const Axis& axis : axes) {
                    const double dx = dot(axis.direction, sideways) * reach, dy = -dot(axis.direction, above) * reach;
                    ui.line(originX, originY, originX + dx, originY + dy, 2.2, axis.color);
                    ui.text(originX + dx * 1.28 - 4, originY + dy * 1.28 - 8, axis.name, 12, axis.color);
                }
            }
            ui.end();
            if (const std::string label = ui.takeUnanswered(); !label.empty()) {
                std::fprintf(stderr, "[do] nothing on screen is labelled \"%s\"\n", label.c_str());
                scriptFailed = true;
            }
            // Shift-P: a picture of the whole window, panel and all.
            if (wantPicture == 2) {
                const std::string name = savePicture(width, height);
                toast = name.empty() ? "Could not save the picture" : "Saved screenshots/" + name;
                toastUntil = frameStart + 3;
                wantPicture = 0;
            }
            g_editing = ui.editing();
            // What Cmd-C or Cmd-X took from a name goes to the system clipboard.
            if (const std::string copied = ui.takeCopied(); !copied.empty()) glfwSetClipboardString(window, copied.c_str());
        }
        // The film: begun or ended if asked, and otherwise given this frame, the
        // whole window as it now is, if a sixtieth of a second has gone by since the last.
        if (wantVideo) {
            wantVideo = false;
            if (video.filming()) {
                stopVideo("");
            } else {
                startVideo(width, height);
            }
        }
        if (video.filming()) {
            if (width != videoWidth || height != videoHeight) {
                stopVideo(": the window changed size");
            } else if (frameStart - videoPictureAt >= 1 / kVideoRate - 0.002) {
                renderer.readForFilm(width, height, videoPixels);
                video.add(videoPixels.data(), frameStart - videoStartedAt);
                videoPictureAt = frameStart;
            }
        }
        ++frames;
        if (!shotPath.empty()) {  // --do shot: this frame, panel and all
            if (!writePng(shotPath, width, height, renderer.readPixels(width, height))) {
                std::fprintf(stderr, "[do] could not save %s\n", shotPath.c_str());
                scriptFailed = true;
            }
            shotPath.clear();
        }

        const double now = glfwGetTime();
        if (!options.screenshot.empty() && frames >= 3 && now - started >= options.after) {
            saved = writePng(options.screenshot, width, height, renderer.readPixels(width, height));
            break;
        }
        workMs = (glfwGetTime() - frameStart) * 1000;  // everything this program did for the frame, before waiting for the screen
        glfwSwapBuffers(window);
        // The swap normally waits for the screen's next refresh. macOS skips
        // that wait for a window that is covered or in the background, and the
        // loop would then spin thousands of times a second. Wait it out here.
        if (glfwGetTime() - frameStart < 0.9 * framePeriod) {
            std::this_thread::sleep_for(std::chrono::duration<double>(frameStart + framePeriod - glfwGetTime()));
        }

        if (now - statusAt >= 1) {  // once a second, put the rates in the title bar
            char title[200];
            const double seconds = now - statusAt;
            const double fps = (frames - framesAtStatus) / seconds;
            if (options.fixedPose) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | fixed pose | %.0f fps", fps);
            } else if (receiver.received == samplesAtStatus) {
                std::snprintf(title, sizeof title, "SO-101 Simulator | no samples arriving | %.0f fps", fps);
            } else {
                std::snprintf(title, sizeof title,
                              "SO-101 Simulator | %.0f samples/s in | %.0f fps | latency %.1f ms | lost %lld",
                              (receiver.received - samplesAtStatus) / seconds, fps,
                              latencyCount ? latencySum / latencyCount * 1000 : 0.0, receiver.lost);
            }
            // The title bar is the one place that is not in the film, so it says a film is being made.
            const std::string shown = video.filming() ? std::string(title) + " | recording video " + clockTime(now - videoStartedAt) : title;
            glfwSetWindowTitle(window, shown.c_str());
            latencyTotal += latencySum;
            latencyTotalCount += latencyCount;
            shownRate = (receiver.received - samplesAtStatus) / seconds;
            shownFps = fps;
            shownLatency = latencyCount ? latencySum / latencyCount * 1000 : 0;
            statusAt = now, framesAtStatus = frames, samplesAtStatus = receiver.received;
            latencySum = 0, latencyCount = 0;
        }
    }

    if (video.filming()) stopVideo(": the simulator was closed");
    const double seconds = glfwGetTime() - started;
    latencyTotal += latencySum;
    latencyTotalCount += latencyCount;
    std::printf("Drew %lld frames in %.1f s (%.1f fps).\n", frames, seconds, frames / seconds);
    if (frameTimes.size() >= 2) {
        std::vector<double> sorted = frameTimes;
        std::sort(sorted.begin(), sorted.end());
        const double median = sorted[sorted.size() / 2], high = sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))];
        std::printf("Frame time: median %.2f ms (%.0f fps), 95th percentile %.2f ms, longest %.2f ms.\n", median,
                    1000 / median, high, sorted.back());
    }
    if (frameLog) {
        std::fclose(frameLog);
        std::printf("Wrote %zu frames to %s\n", frameTimes.size(), options.frameLog.c_str());
    }
    if (!options.fixedPose) {
        std::printf("Received %lld samples (%.1f per second), %lld lost, %lld unreadable.\n", receiver.received,
                    receiver.received / seconds, receiver.lost, receiver.malformed);
        if (latencyTotalCount) {
            std::printf("Sample age when a frame picked it up: %.2f ms on average over %lld frames.\n",
                        latencyTotal / latencyTotalCount * 1000, fresh);
            std::printf("Last sample: seq %lld,", sample.seq);
            for (int k = 0; k < 5; ++k) std::printf(" %s %+.1f deg,", kStreamJoints[k], sample.values[k] / kDegrees);
            std::printf(" gripper %.0f%%\n", sample.values[5] * 100);
        }
    }
    glfwTerminate();
    if (scriptFailed) return 3;  // a step of --do could not be done
    if (!options.screenshot.empty()) {
        if (!saved) {
            std::fprintf(stderr, "Could not save %s\n", options.screenshot.c_str());
            return 1;
        }
        std::printf("Saved %s\n", options.screenshot.c_str());
    }
    return 0;
}
