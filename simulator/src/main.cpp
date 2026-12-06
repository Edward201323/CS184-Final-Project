// SO-101 Simulator: draws the arm and moves it with the joint
// angles that arrive on the streamer's UDP socket.
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>

#include "jointmap.h"
#include "kinematics.h"
#include "math3d.h"
#include "png.h"
#include "process.h"
#include "renderer.h"
#include "shapes.h"
#include "stl.h"
#include "udp.h"
#include "ui.h"
#include "urdf.h"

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
    int port = 18400;
    bool fixedPose = false;
    double pose[6] = {};                  // in datagram units: radians, gripper 0-1
    double azimuth = -55, elevation = 17;  // camera direction, degrees
    std::string screenshot;
    double after = 0;
    bool placed = false;       // --camera given
    double camera[7] = {};     // eye x y z, looked-at point x y z, vertical field of view in degrees
    bool dumpFk = false;
};

const char* const kUsage =
    "Usage: simulator [options]\n"
    "  (no options)             draw the arm and move it from the socket; pick a source from the menu\n"
    "                           (W A S D or the arrow keys move the camera, dragging the mouse turns it,\n"
    "                           Esc quits)\n"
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
    "  --scroll N               pretend the mouse wheel was turned N notches over the list of recordings\n"
    "                           (negative scrolls down). For testing the menu\n"
    "  --streamer DIR           folder holding stream_angles.py, drive_arm.py and recordings/\n"
    "  --dump-fk                print every link's transform for the pose and quit (no window)\n"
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

// How far the mouse wheel or trackpad has been scrolled and not yet used, in wheel notches; up is positive.
double g_scrolled = 0;

void onScroll(GLFWwindow*, double, double vertical) {
    g_scrolled += vertical;
}

void onKey(GLFWwindow* window, int key, int, int action, int) {
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) glfwSetWindowShouldClose(window, GLFW_TRUE);
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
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
    std::printf("Loaded %s: %zu links, %zu joints, %zu parts from %zu mesh files, %zu triangles.\n",
                robot.name.c_str(), robot.links.size(), robot.joints.size(), parts, meshFiles.size(), triangles);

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
    std::printf("W A S D or the arrow keys move the camera; drag with the mouse to turn it. Esc quits.\n");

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
    const double kPlatformHeight = 0.03;
    DrawItem platform, ground;
    platform.mesh = renderer.addMesh(makeSlab(0.52, 0.40, kPlatformHeight, 0.03, 0.003));
    platform.model = translation({0.09, 0, floorZ});
    platform.material.color = {0.66, 0.67, 0.68};
    platform.material.roughness = 0.62;
    ground.mesh = renderer.addMesh(makeGround(150));
    ground.model = translation({0, 0, floorZ - kPlatformHeight});
    ground.material.color = {0.30, 0.33, 0.37};
    ground.material.roughness = 0.62;
    ground.material.grid = true;
    ground.castsShadow = false;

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
    double movedAt = glfwGetTime();
    double mouseX = 0, mouseY = 0;
    bool dragging = false;

    // The menu and what it controls: at most one program from streamer/, run
    // by the simulator, feeding the socket. Whatever it sends arrives exactly
    // as it would from a program started in a terminal.
    const bool menuShown = !options.fixedPose;
    const double kMenuX = 14, kMenuY = 14, kMenuWidth = 256;
    double menuHeight = 0;       // as last drawn; a click inside it belongs to the menu
    bool wasHeld = false, menuHolds = false;
    enum class Source {
        None,
        Live,         // stream_angles.py live: the screen follows the real arm
        Recording,    // stream_angles.py replay: a recording plays on screen only
        Record,       // record.py: the arm, moved by hand, is saved as a new recording
        Compose,      // record_sliders.py: the sliders move a pretend arm, saved as a new recording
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
    bool noticeIsError = false;
    ChildProcess streamer;
    const std::string recordingsDir = options.streamerDir + "/recordings";
    const std::string port = std::to_string(options.port);
    std::vector<std::string> recordings;  // names, newest first
    double scannedAt = -10, recordStartedAt = 0;
    size_t firstShown = 0;       // how far the list of recordings is scrolled, in rows
    double scrollLeftOver = options.scroll;  // wheel movement not yet turned into whole rows
    bool withRealArm = true;     // a recording's Play also moves the real arm
    bool recordRealArm = true;   // a new recording is made by moving the real arm; off: with the sliders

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

    auto start = [&](Source kind, const std::string& name, const std::vector<std::string>& command) {
        notice.clear();
        noticeIsError = false;
        haveRanges = askedToFinish = needsGoAhead = backAtRest = false;
        farJoints.clear();
        armStatus = "Connecting to the arm...";
        armProblem.clear();
        armVoltage.clear();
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
            start(kind, name, {scripts + "/stream_angles.py", "--udp-port", port, "replay", recordingsDir + "/" + name + ".txt"});
        } else if (kind == Source::Record) {
            start(kind, name, {scripts + "/record.py", name, "--udp-port", port});
            recordStartedAt = glfwGetTime();
        } else if (kind == Source::Compose) {
            start(kind, name, {scripts + "/record_sliders.py", name, "--udp-port", port});
            recordStartedAt = glfwGetTime();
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
        armStatus = "Going back to rest...";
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
    // There is no monitor at all while the screen is asleep, and GLFW crashes if asked about one.
    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* screen = monitor ? glfwGetVideoMode(monitor) : nullptr;
    const double framePeriod = 1.0 / (screen && screen->refreshRate > 0 ? screen->refreshRate : 60);

    while (true) {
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

        glfwPollEvents();

        // A press of the left button that starts on the menu is a click for
        // the menu, and stays the menu's until the button comes up.
        double x = 0, y = 0;
        glfwGetCursorPos(window, &x, &y);
        const bool held = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        auto onMenu = [&](double px, double py) {
            return menuShown && px >= kMenuX && px < kMenuX + kMenuWidth && py >= kMenuY && py < kMenuY + menuHeight;
        };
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

        // Dragging with the left button anywhere else turns the camera where
        // it stands: drag right to look right, drag up to look up. While the
        // button is down the pointer is hidden and held in place, so it
        // neither moves across the screen nor runs into its edge, and it
        // comes back where it was on release.
        const bool turning = held && !menuHolds;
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
        const double step = kMoveSpeed * std::min(frameStart - movedAt, 0.1);
        movedAt = frameStart;
        scene.eye = scene.eye + facing * (step * (down(GLFW_KEY_W, GLFW_KEY_UP) - down(GLFW_KEY_S, GLFW_KEY_DOWN))) +
                    sideways * (step * (down(GLFW_KEY_D, GLFW_KEY_RIGHT) - down(GLFW_KEY_A, GLFW_KEY_LEFT)));
        scene.eye.z = std::max(scene.eye.z, kLowestEye);
        scene.target = scene.eye + facing;
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width == 0 || height == 0) {  // minimized
            glfwWaitEventsTimeout(0.1);
            continue;
        }

        // Take whatever has arrived; never wait for more. The arm is drawn
        // with the newest sample, and stays where it is when none came.
        if (!options.fixedPose && receiver.drain(sample) > 0) {
            applySample(sample.values);
            latencySum += unixNow() - sample.t;  // age of the sample when this frame picked it up
            ++latencyCount;
            ++fresh;
        }

        const std::vector<Mat4> world = forwardKinematics(robot, jointValues);
        items.clear();
        items.push_back(ground);
        items.push_back(platform);
        for (const Part& part : partsToDraw) {
            items.push_back({part.mesh, world[part.link] * part.origin, part.material, true});
        }
        renderer.render(width, height, scene, items);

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
                    return;
                }
                if (!motorsOn()) return;  // record_sliders.py only has those two things to say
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
                    if (!askedToFinish || first != "Motors") armStatus = line;
                    // The last thing it says that is not routine is what went wrong, if anything did.
                    if (!routine) armProblem = line;
                }
            };
            if (motorsOn() || source == Source::Compose) {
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
                } else if (source == Source::Record || source == Source::Compose) {
                    notice = noticeIsError ? "Could not record: " + streamer.lastLine() : "Saved " + playing + ".";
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
                for (const auto& recording : found) recordings.push_back(recording.second);
            }

            const double wheel = g_scrolled;  // wheel movement since the last frame; only the list uses it
            g_scrolled = 0;
            int windowWidth = 1, windowHeight = 1;
            glfwGetWindowSize(window, &windowWidth, &windowHeight);
            const Color white{0.96f, 0.97f, 0.98f, 1}, grey{0.72f, 0.75f, 0.79f, 1}, dim{0.52f, 0.56f, 0.61f, 1};
            const Color amber{1.0f, 0.74f, 0.30f, 1};
            const double left = kMenuX + 14, inner = kMenuWidth - 28;
            // While the camera is being turned the pointer is hidden, so nothing should light up under it.
            ui.begin(width, height, static_cast<double>(width) / windowWidth, dragging ? -1 : x, dragging ? -1 : y, clicked,
                     menuHolds || pretendHeld);
            double at = kMenuY + 14;
            ui.text(left, at, "SO-101 Simulator", 15, white);
            if (shownFps > 0) {  // frames drawn a second, measured over the last second, at the right of the title
                char fps[32];
                std::snprintf(fps, sizeof fps, "%.0f FPS", shownFps);
                ui.text(left + inner - ui.textWidth(fps, 11.5), at + 4, fps, 11.5, grey);
            }
            at += 26;

            // The line under the title: what is happening, or how the last thing ended.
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
            } else if (source == Source::Record) {
                char seconds[32];
                std::snprintf(seconds, sizeof seconds, "%.0f s", frameStart - recordStartedAt);
                status = "Recording " + playing + ", " + seconds + ". Move the arm by hand. Start and finish folded at rest"
                         " if you will play it on the real arm.";
            } else if (source == Source::Compose) {
                char seconds[32];
                std::snprintf(seconds, sizeof seconds, "%.0f s", frameStart - recordStartedAt);
                status = "Recording " + playing + ", " + seconds + ". The sliders move the arm on screen; the real arm is"
                         " not touched.";
            } else if (!notice.empty()) {
                status = notice;
                warn = noticeIsError;
            } else if (source == Source::Live) {
                status = shownRate > 0 ? std::string("Live: following the real arm, ") + rate + "." : "Live: connecting to the arm...";
            } else if (source == Source::Recording) {
                status = "Playing " + playing + " on screen only.";
            } else if (shownRate > 0) {
                status = std::string("Receiving ") + rate + " from a streamer started outside this window.";
            } else {
                status = "Nothing is arriving. Pick a source.";
            }
            // Room for two lines even when there is one, so the buttons do not jump about as the status changes.
            at += std::max(31.0, ui.paragraph(left, at, inner, status, 11.5, warn ? amber : grey)) + 12;

            // One slider per joint, for Edit servos and for recording with the
            // sliders. Moving one sends the whole pose to the script, which is
            // what moves the arm, real or pretend; the arm on screen shows where that arm has got to.
            auto drawSliders = [&]() {
                ui.text(left, at, "SERVOS", 9.5, dim);
                at += 17;
                bool moved = false;
                for (int k = 0; k < 6; ++k) {
                    double fraction = (sliderGoal[k] - sliderLow[k]) / (sliderHigh[k] - sliderLow[k]);
                    char value[32];
                    if (k == 5) {
                        std::snprintf(value, sizeof value, "%.0f%%", sliderGoal[k] * 100);
                    } else {
                        std::snprintf(value, sizeof value, "%+.0f deg", sliderGoal[k] / kDegrees);
                    }
                    if (ui.slider(k, left, at, inner, kJointLabels[k], value, fraction)) {
                        sliderGoal[k] = sliderLow[k] + fraction * (sliderHigh[k] - sliderLow[k]);
                        moved = true;
                    }
                    at += 40;
                }
                if (moved) {
                    char line[160];
                    std::snprintf(line, sizeof line, "%.5f %.5f %.5f %.5f %.5f %.5f\n", sliderGoal[0], sliderGoal[1],
                                  sliderGoal[2], sliderGoal[3], sliderGoal[4], sliderGoal[5]);
                    streamer.send(line);
                }
            };

            if (motorsOn()) {
                // The motors are on: only what belongs to that is offered.
                if (askedToFinish) {
                    // Nothing to press while the arm folds itself away.
                } else if (source == Source::ArmPlayback && needsGoAhead) {
                    if (ui.button(left, at, inner, 30, "Go ahead", false)) {
                        streamer.send("\n");  // the Enter play_on_arm.py is waiting for
                        needsGoAhead = false;
                    }
                    at += 34;
                    if (ui.button(left, at, inner, 30, "Cancel", false)) askToFinish();
                    at += 40;
                } else if (source == Source::ArmPlayback) {
                    if (ui.button(left, at, inner, 30, "Stop: back to rest", false)) askToFinish();
                    at += 40;
                } else if (haveRanges) {
                    drawSliders();
                    at += 4;
                    if (ui.button(left, at, inner, 30, "Done: back to rest", false)) askToFinish();
                    at += 40;
                }
            } else if (page == Page::ConfirmEdit || page == Page::ConfirmArmPlayback) {
                const bool edit = page == Page::ConfirmEdit;
                if (ui.button(left, at, inner, 30, edit ? "Switch the motors on" : "Switch the motors on and play", false)) {
                    page = edit ? Page::Main : Page::Recording;
                    startSource(edit ? Source::Edit : Source::ArmPlayback, edit ? "" : chosen);
                }
                at += 34;
                if (ui.button(left, at, inner, 30, "Cancel", false)) page = edit ? Page::Main : Page::Recording;
                at += 40;
            } else if (page == Page::ConfirmDelete) {
                if (ui.button(left, at, inner, 30, "Delete", false)) {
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
                at += 34;
                if (ui.button(left, at, inner, 30, "Cancel", false)) page = Page::Recording;
                at += 40;
            } else if (source == Source::Record) {
                if (ui.button(left, at, inner, 30, "Stop and save", false)) streamer.stop();
                at += 40;
            } else if (source == Source::Compose) {
                if (haveRanges) drawSliders();
                at += 4;
                // Told to finish, the script adds the way back to rest and saves by itself.
                if (ui.button(left, at, inner, 30, "Stop and save", false)) streamer.send("q\n");
                at += 40;
            } else if (page == Page::NewRecording) {
                // How to make it: by moving the real arm by hand, or with the sliders on screen.
                if (ui.button(left, at, inner, 26, "< Back", false)) page = Page::Main;
                at += 38;
                ui.text(left, at, "NEW RECORDING", 9.5, dim);
                at += 15;
                ui.text(left, at, chosen, 14, white);
                at += 28;
                if (ui.button(left, at, inner, 30, "Start", false)) {
                    page = Page::Main;
                    startSource(recordRealArm ? Source::Record : Source::Compose, chosen);
                }
                at += 36;
                ui.toggle(left + 12, at, inner - 24, "Use the real arm", recordRealArm);
                at += 30;
                at += ui.paragraph(left + 12, at, inner - 24,
                                   recordRealArm ? "Move the arm by hand. Its motors stay off."
                                                 : "Move sliders on screen. The real arm is not touched.",
                                   10.5, dim) + 8;
            } else if (page == Page::Recording) {
                // A recording's own page: what to do with it.
                if (ui.button(left, at, inner, 26, "< Back", false)) page = Page::Main;
                at += 38;
                ui.text(left, at, "RECORDING", 9.5, dim);
                at += 15;
                ui.text(left, at, chosen, 14, white);
                at += 28;
                // One Play button. With the switch on, the real arm plays the
                // recording and the arm on screen follows it, which needs a yes
                // first because it switches the motors on. With it off, only
                // the arm on screen moves.
                const bool onScreen = source == Source::Recording && playing == chosen;
                if (ui.button(left, at, inner, 30, "Play", onScreen)) {
                    if (withRealArm) {
                        page = Page::ConfirmArmPlayback;
                    } else {
                        startSource(Source::Recording, chosen);
                    }
                }
                at += 36;
                ui.toggle(left + 12, at, inner - 24, "Move the real arm", withRealArm);
                at += 36;
                if (source != Source::None) {
                    if (ui.button(left, at, inner, 30, "Stop", false)) {
                        streamer.stop();
                        source = Source::None;
                    }
                    at += 40;
                }
                if (ui.button(left, at, inner, 30, "Delete", false)) page = Page::ConfirmDelete;
                at += 40;
            } else {
                ui.text(left, at, "SOURCE", 9.5, dim);
                at += 17;
                if (ui.button(left, at, inner, 30, "Live arm", source == Source::Live) && source != Source::Live) {
                    startSource(Source::Live, "");
                }
                at += 40;

                ui.text(left, at, "CONTROL", 9.5, dim);
                at += 17;
                if (ui.button(left, at, inner, 30, "Edit servos (moves the real arm)", false)) page = Page::ConfirmEdit;
                at += 40;

                ui.text(left, at, "RECORDINGS", 9.5, dim);
                at += 17;
                if (ui.button(left, at, inner, 30, "+ New recording", false)) {
                    chosen = nextTakeName();
                    page = Page::NewRecording;
                }
                at += 34;
                // Eight rows show at a time; the mouse wheel over the list scrolls the rest into view.
                const size_t kRows = 8;
                const size_t hidden = recordings.size() > kRows ? recordings.size() - kRows : 0;
                const size_t rows = std::min(kRows, recordings.size());
                const double listTop = at, listHeight = rows * 34.0;
                if (ui.hovering(left, listTop, inner, listHeight)) scrollLeftOver += wheel;
                const int whole = static_cast<int>(scrollLeftOver);  // whole rows; a trackpad sends fractions
                scrollLeftOver -= whole;
                // Scrolling up (positive) brings earlier rows back.
                const long wanted = static_cast<long>(firstShown) - whole;
                firstShown = static_cast<size_t>(std::max(0L, std::min(static_cast<long>(hidden), wanted)));
                const double rowWidth = hidden ? inner - 10 : inner;  // room for the scroll bar
                for (size_t row = 0; row < rows; ++row) {
                    const std::string& name = recordings[firstShown + row];
                    const bool current = source == Source::Recording && playing == name;
                    // Opens the recording's own page; the ">" says there is more behind it.
                    if (ui.button(left, at, rowWidth, 30, name, current)) {
                        chosen = name;
                        page = Page::Recording;
                    }
                    ui.text(left + rowWidth - 20, at + 6.5, ">", 13, current ? white : dim);
                    at += 34;
                }
                if (hidden) {
                    // A scroll bar: how much of the list is showing, and where.
                    const double barHeight = listHeight - 4, thumb = barHeight * kRows / recordings.size();
                    ui.rect(left + inner - 4, listTop, 4, barHeight, {1, 1, 1, 0.08f});
                    ui.rect(left + inner - 4, listTop + (barHeight - thumb) * firstShown / hidden, 4, thumb, {1, 1, 1, 0.42f});
                }
                at += 6;
                if (source != Source::None) {
                    if (ui.button(left, at, inner, 30, "Stop", false)) {
                        streamer.stop();
                        source = Source::None;
                    }
                    at += 40;
                }
            }
            at += ui.paragraph(left, at, inner, "W A S D or arrows move the camera. Drag to look around. Esc quits.", 10.5, dim);
            menuHeight = at - kMenuY + 12;
            ui.background(kMenuX, kMenuY, kMenuWidth, menuHeight, {0.07f, 0.08f, 0.10f, 0.84f});
            ui.end();
        }
        ++frames;

        const double now = glfwGetTime();
        if (!options.screenshot.empty() && frames >= 3 && now - started >= options.after) {
            saved = writePng(options.screenshot, width, height, renderer.readPixels(width, height));
            break;
        }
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
            glfwSetWindowTitle(window, title);
            latencyTotal += latencySum;
            latencyTotalCount += latencyCount;
            shownRate = (receiver.received - samplesAtStatus) / seconds;
            shownFps = fps;
            statusAt = now, framesAtStatus = frames, samplesAtStatus = receiver.received;
            latencySum = 0, latencyCount = 0;
        }
    }

    const double seconds = glfwGetTime() - started;
    latencyTotal += latencySum;
    latencyTotalCount += latencyCount;
    std::printf("Drew %lld frames in %.1f s (%.1f fps).\n", frames, seconds, frames / seconds);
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
    if (!options.screenshot.empty()) {
        if (!saved) {
            std::fprintf(stderr, "Could not save %s\n", options.screenshot.c_str());
            return 1;
        }
        std::printf("Saved %s\n", options.screenshot.c_str());
    }
    return 0;
}
