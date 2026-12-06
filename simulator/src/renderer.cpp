#include "renderer.h"

#include <algorithm>

#include <OpenGL/gl3.h>  // macOS ships OpenGL 4.1 core; no loader library is needed

namespace {

const int kShadowMapSize = 4096;
const Vec3 kTowardLight = normalize(Vec3{-0.45, -0.60, 0.70});  // the main light: above, and left of the default camera

// ---------------------------------------------------------------------------
// Shader text shared by the sky's and the surfaces' pixel shaders, so
// reflections show the same sky that is drawn behind the scene.
// ---------------------------------------------------------------------------
const char* kVersion = "#version 410 core\n";

const char* kCommon = R"(
const float PI = 3.14159265;

// Everything below is linear light, not sRGB.
const vec3 kHorizon = vec3(0.56, 0.62, 0.70);
const vec3 kZenith = vec3(0.13, 0.19, 0.30);
const vec3 kGroundBounce = vec3(0.060, 0.066, 0.075);  // what the sky's light looks like coming back off the floor
const vec3 kSkyLight = vec3(0.40, 0.45, 0.52);         // the sky averaged over the upper half
const vec3 kSoftboxA = normalize(vec3(-0.25, -0.45, 0.85));  // two large studio lights, seen in reflections
const vec3 kSoftboxB = normalize(vec3(0.75, 0.50, 0.42));

// The backdrop: paler at the horizon, deeper overhead.
vec3 skyColor(vec3 direction) {
    return mix(kHorizon, kZenith, pow(clamp(direction.z, 0.0, 1.0), 0.55));
}

// Light arriving from all around, gathered by a matte surface facing `normal`.
vec3 ambientDiffuse(vec3 normal) {
    return mix(kGroundBounce, kSkyLight, 0.5 + 0.5 * normal.z);
}

// Light arriving from `direction`, as a surface of the given roughness
// reflects it: rougher surfaces see a blurrier sky.
vec3 ambientSpecular(vec3 direction, float roughness) {
    float blur = roughness * roughness;
    float aboveFloor = smoothstep(-0.03 - blur, 0.03 + blur, direction.z);
    float tightness = mix(90.0, 4.0, pow(roughness, 0.6));
    vec3 softboxes = vec3(1.00, 0.98, 0.95) * 5.0 * pow(max(dot(direction, kSoftboxA), 0.0), tightness)
                   + vec3(0.85, 0.92, 1.00) * 3.0 * pow(max(dot(direction, kSoftboxB), 0.0), tightness);
    vec3 sharp = mix(kGroundBounce, skyColor(direction) + softboxes * mix(1.0, 0.25, roughness), aboveFloor);
    return mix(sharp, ambientDiffuse(direction), blur);
}

// Interleaved gradient noise: a different number in 0-1 for every pixel.
float pixelNoise() {
    return fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
}

// Squeezes bright light into what a screen can show (ACES filmic curve), then encodes it as sRGB.
vec3 toScreen(vec3 light) {
    vec3 x = light * 1.15;
    x = clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
    return pow(x, vec3(1.0 / 2.2)) + (pixelNoise() - 0.5) / 255.0;  // the noise hides banding in smooth gradients
}
)";

// ---------------------------------------------------------------------------
// Sky: one triangle that covers the screen, coloured by the direction each pixel looks in.
// ---------------------------------------------------------------------------
const char* kSkyVertex = R"(
uniform vec3 uRight;    // camera axes in world space, scaled by the field of view
uniform vec3 uUp;
uniform vec3 uForward;
out vec3 vDirection;

void main() {
    vec2 corner = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vDirection = uForward + corner.x * uRight + corner.y * uUp;
    gl_Position = vec4(corner, 1.0, 1.0);
}
)";

const char* kSkyFragment = R"(
in vec3 vDirection;
out vec4 fragColor;

void main() {
    fragColor = vec4(toScreen(skyColor(normalize(vDirection))), 1.0);
}
)";

// ---------------------------------------------------------------------------
// Shadow map: the scene's depth as the main light sees it.
// ---------------------------------------------------------------------------
const char* kDepthVertex = R"(
layout(location = 0) in vec3 aPosition;
uniform mat4 uModel;
uniform mat4 uLightViewProjection;

void main() {
    gl_Position = uLightViewProjection * uModel * vec4(aPosition, 1.0);
}
)";

const char* kDepthFragment = R"(
void main() {}
)";

// ---------------------------------------------------------------------------
// Surfaces.
// ---------------------------------------------------------------------------
const char* kSurfaceVertex = R"(
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat4 uViewProjection;

out vec3 vPosition;  // world space
out vec3 vNormal;

void main() {
    vec4 world = uModel * vec4(aPosition, 1.0);
    vPosition = world.xyz;
    // The model matrix only rotates, moves and uniformly scales, so its 3x3
    // part is enough for normals once they are normalized again.
    vNormal = mat3(uModel) * aNormal;
    gl_Position = uViewProjection * world;
}
)";

// Physically based shading (the Cook-Torrance model with a GGX highlight):
// the main light with a soft shadow, plus light from the whole sky.
const char* kSurfaceFragment = R"(
in vec3 vPosition;
in vec3 vNormal;

uniform vec3 uColor;  // sRGB
uniform float uRoughness;
uniform float uMetallic;
uniform int uGrid;    // 1 for the ground plane
uniform vec3 uEye;
uniform vec3 uTowardLight;
uniform mat4 uLightViewProjection;
uniform float uShadowTexel;   // one shadow-map texel, in metres
uniform float uShadowSoftness;  // radius the shadow edge is blurred over, in shadow-map texture units
uniform sampler2DShadow uShadowMap;

out vec4 fragColor;

const vec3 kLightColor = vec3(1.00, 0.97, 0.92) * 3.2;

// How much of the main light reaches this point: 0 in shadow, 1 in the open.
// Averages many depth comparisons spread over a disc, which blurs the edge.
float lightReaching(vec3 normal) {
    // Step off the surface a little, so it does not shadow itself.
    float facing = max(dot(normal, uTowardLight), 0.0);
    vec3 from = vPosition + normal * uShadowTexel * (1.0 + 2.5 * (1.0 - facing));
    vec4 clip = uLightViewProjection * vec4(from, 1.0);
    vec3 spot = clip.xyz * 0.5 + 0.5;
    if (any(lessThan(spot, vec3(0.0))) || any(greaterThan(spot, vec3(1.0)))) return 1.0;

    const int kTaps = 32;
    float turn = pixelNoise() * 2.0 * PI;  // a different rotation per pixel turns banding into fine grain
    float sum = 0.0;
    for (int i = 0; i < kTaps; ++i) {
        float radius = sqrt((float(i) + 0.5) / float(kTaps));  // a sunflower-seed spiral covers the disc evenly
        float angle = float(i) * 2.39996323 + turn;
        vec2 offset = vec2(cos(angle), sin(angle)) * radius * uShadowSoftness;
        sum += texture(uShadowMap, vec3(spot.xy + offset, spot.z));
    }
    return sum / float(kTaps);
}

// 1 on a grid line `width` metres wide that repeats every `cell` metres, 0 elsewhere, with smooth edges.
float gridLine(vec2 position, float cell, float width) {
    vec2 pixel = fwidth(position);  // how many metres one pixel covers
    vec2 fromLine = abs(fract(position / cell - 0.5) - 0.5) * cell;
    vec2 covered = 1.0 - smoothstep(vec2(width * 0.5) - pixel, vec2(width * 0.5) + pixel, fromLine);
    float fade = 1.0 - clamp(max(pixel.x, pixel.y) / (cell * 0.35), 0.0, 1.0);  // no shimmer where cells get tiny
    return max(covered.x, covered.y) * fade;
}

void main() {
    vec3 normal = normalize(vNormal);
    if (!gl_FrontFacing) normal = -normal;
    vec3 toEye = normalize(uEye - vPosition);
    float distanceToEye = length(uEye - vPosition);

    vec3 base = pow(uColor, vec3(2.2));
    float roughness = uRoughness;
    if (uGrid == 1) {
        float fine = gridLine(vPosition.xy, 0.1, 0.0012);
        float coarse = gridLine(vPosition.xy, 0.5, 0.0035);
        base = mix(base, base * 2.1 + 0.035, max(0.55 * fine, coarse));
    }

    // Plastic reflects 4% of light as a mirror would and scatters the rest in
    // its own colour; metal reflects everything, tinted by its colour.
    vec3 mirror = mix(vec3(0.04), base, uMetallic);
    vec3 matte = base * (1.0 - uMetallic);
    float alpha = max(roughness * roughness, 0.002);
    float alpha2 = alpha * alpha;
    float nv = max(dot(normal, toEye), 1e-4);

    // The main light.
    vec3 light = vec3(0.0);
    float nl = dot(normal, uTowardLight);
    if (nl > 0.0) {
        vec3 halfway = normalize(uTowardLight + toEye);
        float nh = max(dot(normal, halfway), 0.0);
        float vh = max(dot(toEye, halfway), 0.0);
        float spread = nh * nh * (alpha2 - 1.0) + 1.0;
        float highlight = alpha2 / (PI * spread * spread);                         // GGX distribution
        float visible = 0.5 / (nl * sqrt(nv * nv * (1.0 - alpha2) + alpha2) +
                               nv * sqrt(nl * nl * (1.0 - alpha2) + alpha2));      // Smith masking
        vec3 fresnel = mirror + (1.0 - mirror) * pow(1.0 - vh, 5.0);               // Schlick
        vec3 reflected = highlight * visible * fresnel;
        vec3 scattered = matte * (1.0 - fresnel) / PI;
        light += (scattered + reflected) * kLightColor * nl * lightReaching(normal);
    }

    // The sky. The two numbers in `environment` say how much of a blurred
    // reflection survives at this roughness and viewing angle (Karis' fit).
    vec4 r = roughness * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04);
    float a004 = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
    vec2 environment = vec2(-1.04, 1.04) * a004 + r.zw;
    light += matte * ambientDiffuse(normal);
    light += (mirror * environment.x + environment.y) * ambientSpecular(reflect(-toEye, normal), roughness);

    if (uGrid == 1) {
        // The ground runs on to the horizon; let it melt into the sky there.
        float haze = 1.0 - exp(-pow(distanceToEye / 28.0, 2.0));
        light = mix(light, kHorizon, haze);
    }
    fragColor = vec4(toScreen(light), 1.0);
}
)";

unsigned int compile(GLenum type, const std::string& source, std::string& error) {
    unsigned int shader = glCreateShader(type);
    const char* text = source.c_str();
    glShaderSource(shader, 1, &text, nullptr);
    glCompileShader(shader);
    int ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(shader, sizeof log, nullptr, log);
        error = std::string("shader did not compile: ") + log;
        return 0;
    }
    return shader;
}

unsigned int link(const std::string& vertexSource, const std::string& fragmentSource, std::string& error) {
    unsigned int vertex = compile(GL_VERTEX_SHADER, vertexSource, error);
    unsigned int fragment = compile(GL_FRAGMENT_SHADER, fragmentSource, error);
    if (!vertex || !fragment) return 0;
    unsigned int program = glCreateProgram();
    glAttachShader(program, vertex);
    glAttachShader(program, fragment);
    glLinkProgram(program);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    int ok = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(program, sizeof log, nullptr, log);
        error = std::string("shaders did not link: ") + log;
        return 0;
    }
    return program;
}

void setMatrix(unsigned int program, const char* name, const Mat4& matrix) {
    float values[16];
    std::copy(matrix.m, matrix.m + 16, values);  // double -> float
    glUniformMatrix4fv(glGetUniformLocation(program, name), 1, GL_FALSE, values);
}

void setVector(unsigned int program, const char* name, Vec3 v) {
    glUniform3f(glGetUniformLocation(program, name), static_cast<float>(v.x), static_cast<float>(v.y),
                static_cast<float>(v.z));
}

void setNumber(unsigned int program, const char* name, double value) {
    glUniform1f(glGetUniformLocation(program, name), static_cast<float>(value));
}

}  // namespace

bool Renderer::init(std::string& error) {
    const std::string version = kVersion, common = version + kCommon;
    surfaceProgram_ = link(version + kSurfaceVertex, common + kSurfaceFragment, error);
    skyProgram_ = link(version + kSkyVertex, common + kSkyFragment, error);
    depthProgram_ = link(version + kDepthVertex, version + kDepthFragment, error);
    if (!surfaceProgram_ || !skyProgram_ || !depthProgram_) return false;

    // The shadow map: a depth-only picture. Reading it compares a depth with
    // the stored one and blends the four nearest answers.
    glGenTextures(1, &shadowTexture_);
    glBindTexture(GL_TEXTURE_2D, shadowTexture_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowMapSize, kShadowMapSize, 0, GL_DEPTH_COMPONENT,
                 GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const float lit[4] = {1, 1, 1, 1};  // outside the map nothing is in shadow
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, lit);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &shadowFramebuffer_);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFramebuffer_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTexture_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    const bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!complete) {
        error = "could not create the shadow map";
        return false;
    }

    glGenVertexArrays(1, &skyVertexArray_);  // the sky's triangle is made in its shader; it needs no data
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    return true;
}

int Renderer::addMesh(const Mesh& mesh) {
    GpuMesh gpu;
    gpu.vertexCount = static_cast<int>(mesh.vertices.size() / 6);
    unsigned int buffer = 0;
    glGenVertexArrays(1, &gpu.vertexArray);
    glGenBuffers(1, &buffer);
    glBindVertexArray(gpu.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    glBufferData(GL_ARRAY_BUFFER, mesh.vertices.size() * sizeof(float), mesh.vertices.data(), GL_STATIC_DRAW);
    const int stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);  // position
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
    glEnableVertexAttribArray(1);  // normal
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0);
    meshes_.push_back(gpu);
    return static_cast<int>(meshes_.size()) - 1;
}

void Renderer::render(int width, int height, const Scene& scene, const std::vector<DrawItem>& items) {
    // The main light is so far away that its rays are parallel, so its view
    // of the scene is a box, sized to hold the sphere that gets shadows.
    const double r = scene.shadowRadius;
    const Mat4 lightView = lookAt(scene.shadowCenter + kTowardLight * (2 * r), scene.shadowCenter, {0, 0, 1});
    const Mat4 lightViewProjection = orthographic(-r, r, -r, r, r, 3 * r) * lightView;

    // Pass 1: depth from the light.
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFramebuffer_);
    glViewport(0, 0, kShadowMapSize, kShadowMapSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);  // push the stored depth back a little, against self-shadowing
    glPolygonOffset(1.5f, 2.0f);
    glUseProgram(depthProgram_);
    setMatrix(depthProgram_, "uLightViewProjection", lightViewProjection);
    for (const DrawItem& item : items) {
        if (!item.castsShadow) continue;
        setMatrix(depthProgram_, "uModel", item.model);
        glBindVertexArray(meshes_[item.mesh].vertexArray);
        glDrawArrays(GL_TRIANGLES, 0, meshes_[item.mesh].vertexCount);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    // Pass 2: the picture.
    glViewport(0, 0, width, height);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const double aspect = static_cast<double>(width) / height;
    const Mat4 view = lookAt(scene.eye, scene.target, {0, 0, 1});
    const Mat4 projection = perspective(scene.verticalFov, aspect, 0.03, 400);

    // The sky goes first, ignoring and leaving alone the depth buffer, so everything else draws over it.
    const double reach = std::tan(scene.verticalFov / 2);
    const Vec3 right{view.at(0, 0), view.at(0, 1), view.at(0, 2)};  // the view matrix's rows are the camera's axes
    const Vec3 up{view.at(1, 0), view.at(1, 1), view.at(1, 2)};
    const Vec3 forward{-view.at(2, 0), -view.at(2, 1), -view.at(2, 2)};
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glUseProgram(skyProgram_);
    setVector(skyProgram_, "uRight", right * (reach * aspect));
    setVector(skyProgram_, "uUp", up * reach);
    setVector(skyProgram_, "uForward", forward);
    glBindVertexArray(skyVertexArray_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);

    glUseProgram(surfaceProgram_);
    setMatrix(surfaceProgram_, "uViewProjection", projection * view);
    setMatrix(surfaceProgram_, "uLightViewProjection", lightViewProjection);
    setVector(surfaceProgram_, "uEye", scene.eye);
    setVector(surfaceProgram_, "uTowardLight", kTowardLight);
    setNumber(surfaceProgram_, "uShadowTexel", 2 * r / kShadowMapSize);
    setNumber(surfaceProgram_, "uShadowSoftness", 0.006 / (2 * r));  // edges blurred over 6 mm
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, shadowTexture_);
    glUniform1i(glGetUniformLocation(surfaceProgram_, "uShadowMap"), 0);
    for (const DrawItem& item : items) {
        setMatrix(surfaceProgram_, "uModel", item.model);
        setVector(surfaceProgram_, "uColor", item.material.color);
        setNumber(surfaceProgram_, "uRoughness", item.material.roughness);
        setNumber(surfaceProgram_, "uMetallic", item.material.metallic);
        glUniform1i(glGetUniformLocation(surfaceProgram_, "uGrid"), item.material.grid ? 1 : 0);
        glBindVertexArray(meshes_[item.mesh].vertexArray);
        glDrawArrays(GL_TRIANGLES, 0, meshes_[item.mesh].vertexCount);
    }
}

std::vector<unsigned char> Renderer::readPixels(int width, int height) {
    std::vector<unsigned char> bottomUp(static_cast<size_t>(width) * height * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, bottomUp.data());
    // OpenGL's first row is the bottom one; images are stored top row first.
    std::vector<unsigned char> image(bottomUp.size());
    const size_t rowBytes = static_cast<size_t>(width) * 3;
    for (int y = 0; y < height; ++y) {
        std::copy_n(&bottomUp[(height - 1 - y) * rowBytes], rowBytes, &image[y * rowBytes]);
    }
    return image;
}

void Renderer::readForFilm(int width, int height, std::vector<unsigned char>& pixels) {
    pixels.resize(static_cast<size_t>(width) * height * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
}
