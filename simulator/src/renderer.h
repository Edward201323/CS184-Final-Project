// OpenGL 4.1 renderer: physically based materials, studio-style lighting from
// a sky, one main light with soft shadows, and a grid ground plane.
#pragma once

#include <string>
#include <vector>

#include "math3d.h"
#include "stl.h"

// How a surface looks.
struct Material {
    Vec3 color{0.7, 0.7, 0.7};  // as in a URDF: sRGB, 0-1
    double roughness = 0.5;     // 0 = mirror-smooth, 1 = fully matte
    double metallic = 0;        // 0 = plastic, 1 = bare metal
    bool grid = false;          // draw ground-plane grid lines over the colour and fade into the distance
};

// One mesh to draw this frame. `model` takes the mesh's own frame to the world frame.
struct DrawItem {
    int mesh = 0;
    Mat4 model;
    Material material;
    bool castsShadow = true;
};

// Where the picture is taken from, and which part of the world gets shadows.
struct Scene {
    Vec3 eye, target;                 // the world is Z-up, in metres
    double verticalFov = 0.6;         // radians
    Vec3 shadowCenter;                // shadows are drawn inside a sphere around this point ...
    double shadowRadius = 1;          // ... of this radius
};

class Renderer {
public:
    // Call once, after an OpenGL context exists. Returns false and fills `error` if the shaders fail.
    bool init(std::string& error);

    // Copies a mesh to the graphics card and returns the number to draw it with.
    int addMesh(const Mesh& mesh);

    // Draws one whole frame, `width` x `height` pixels: shadow map, sky, then every item.
    void render(int width, int height, const Scene& scene, const std::vector<DrawItem>& items);

    // The frame just drawn, as width * height * 3 bytes of RGB, top row first.
    std::vector<unsigned char> readPixels(int width, int height);

    // The same frame for a film: width * height * 4 bytes of blue, green,
    // red, alpha, bottom row first, exactly as OpenGL keeps them, written
    // into `pixels`. Quicker than readPixels(), which matters once per frame.
    void readForFilm(int width, int height, std::vector<unsigned char>& pixels);

private:
    struct GpuMesh {
        unsigned int vertexArray = 0;
        int vertexCount = 0;
    };

    std::vector<GpuMesh> meshes_;
    unsigned int surfaceProgram_ = 0, depthProgram_ = 0, skyProgram_ = 0;
    unsigned int shadowFramebuffer_ = 0, shadowTexture_ = 0, skyVertexArray_ = 0;
};
