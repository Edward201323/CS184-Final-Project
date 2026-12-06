// SO-101 arm digital twin: draws the arm and moves it with the joint
// angles that arrive on the streamer's UDP socket.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>

#include "kinematics.h"
#include "math3d.h"
#include "png.h"
#include "renderer.h"
#include "shapes.h"
#include "stl.h"
#include "udp.h"
#include "urdf.h"

namespace {

const double kPi = 3.14159265358979323846;
const double kDegrees = kPi / 180;  // multiply degrees by this to get radians

// The fields of a datagram after `seq` and `t`, in order. The URDF's moving
// joints have the same names.
const char* const kStreamJoints[6] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                      "wrist_flex",   "wrist_roll",    "gripper"};

// How one streamed value becomes one URDF joint value: urdf = offset + scale * streamed.
struct JointMap {
    int joint = -1;  // index into Robot::joints
    double scale = 1, offset = 0;
};

struct Options {
    std::string urdf = DEFAULT_URDF;
    int port = 18400;
    bool fixedPose = false;
    double pose[6] = {};                  // in datagram units: radians, gripper 0-1
    double azimuth = -55, elevation = 17;  // camera direction, degrees
    std::string screenshot;
    double after = 0;
    bool dumpFk = false;
};

const char* const kUsage =
    "Usage: simulator [options]\n"
    "  (no options)             draw the arm and move it from the socket\n"
    "                           (W A S D or the arrow keys move the camera, dragging the mouse turns it,\n"
    "                           Esc quits)\n"
    "  --port N                 UDP port on 127.0.0.1 to listen on (default 18400)\n"
    "  --pose P L E W R G       hold one pose and ignore the socket: shoulder pan, shoulder lift,\n"
    "                           elbow flex, wrist flex, wrist roll in degrees, then gripper 0-1\n"
    "  --view AZIMUTH ELEVATION where the camera starts, in degrees around and above the arm (default -55 17)\n"
    "  --screenshot FILE.png    save one frame and quit\n"
    "  --after SECONDS          with --screenshot: run this long first\n"
    "  --dump-fk                print every link's transform for the pose and quit (no window)\n"
    "  --urdf FILE              robot description to load\n";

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
        } else if (flag == "--after" && left >= 1) {
            options.after = std::atof(argv[++i]);
        } else if (flag == "--dump-fk") {
            options.dumpFk = true;
        } else if (flag == "--urdf" && left >= 1) {
            options.urdf = argv[++i];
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

void onKey(GLFWwindow* window, int key, int, int action, int) {
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) glfwSetWindowShouldClose(window, GLFW_TRUE);
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parseOptions(argc, argv, options)) return 2;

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
    // The five arm joints are shown exactly as measured. Matching their sign
    // and zero to the real arm is a later step; it belongs in this table.
    // The gripper arrives as 0-1 (0 = closed) and is spread over the URDF joint's travel.
    const Joint& gripper = robot.joints[maps[5].joint];
    maps[5].offset = gripper.lower;
    maps[5].scale = gripper.upper - gripper.lower;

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
        std::printf("Listening on 127.0.0.1:%d. Start the streamer in another terminal.\n", options.port);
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
    GLFWwindow* window = glfwCreateWindow(1280, 800, "SO-101 digital twin", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Could not open an OpenGL 4.1 window.\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);  // one frame per screen refresh
    glfwSetKeyCallback(window, onKey);
    std::printf("W A S D or the arrow keys move the camera; drag with the mouse to turn it. Esc quits.\n");

    Renderer renderer;
    if (!renderer.init(error)) {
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
    double movedAt = glfwGetTime();
    double mouseX = 0, mouseY = 0;
    bool dragging = false;
    scene.verticalFov = 38 * kDegrees;
    scene.shadowCenter = {0.08, 0, 0.12};  // shadows cover the arm's whole reach and the platform
    scene.shadowRadius = 0.62;
    std::vector<DrawItem> items;

    long long frames = 0, framesAtStatus = 0, samplesAtStatus = 0, fresh = 0;
    double latencySum = 0, latencyTotal = 0;
    long long latencyCount = 0, latencyTotalCount = 0;
    const double started = glfwGetTime();
    double statusAt = started;
    bool saved = false;
    const GLFWvidmode* screen = glfwGetVideoMode(glfwGetPrimaryMonitor());
    const double framePeriod = 1.0 / (screen && screen->refreshRate > 0 ? screen->refreshRate : 60);

    while (!glfwWindowShouldClose(window)) {
        const double frameStart = glfwGetTime();

        glfwPollEvents();

        // Dragging with the left button turns the camera where it stands:
        // drag right to look right, drag up to look up.
        double x = 0, y = 0;
        glfwGetCursorPos(window, &x, &y);
        const bool held = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        if (held && dragging) {
            heading -= (x - mouseX) * kTurnPerPixel;
            pitch -= (y - mouseY) * kTurnPerPixel;
            pitch = std::max(-89 * kDegrees, std::min(89 * kDegrees, pitch));
        }
        dragging = held, mouseX = x, mouseY = y;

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
                std::snprintf(title, sizeof title, "SO-101 digital twin | fixed pose | %.0f fps", fps);
            } else if (receiver.received == samplesAtStatus) {
                std::snprintf(title, sizeof title, "SO-101 digital twin | no samples arriving | %.0f fps", fps);
            } else {
                std::snprintf(title, sizeof title,
                              "SO-101 digital twin | %.0f samples/s in | %.0f fps | latency %.1f ms | lost %lld",
                              (receiver.received - samplesAtStatus) / seconds, fps,
                              latencyCount ? latencySum / latencyCount * 1000 : 0.0, receiver.lost);
            }
            glfwSetWindowTitle(window, title);
            latencyTotal += latencySum;
            latencyTotalCount += latencyCount;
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
