#include "ui.h"

#include <cmath>
#include <fstream>
#include <iterator>
#include <sstream>

#include <OpenGL/gl3.h>

namespace {

const char* kVertexShader = R"(#version 410 core
layout(location = 0) in vec2 aPosition;  // framebuffer pixels, from the top left
layout(location = 1) in vec2 aTexture;
layout(location = 2) in vec4 aColor;
uniform vec2 uSize;  // of the framebuffer
out vec2 vTexture;
out vec4 vColor;

void main() {
    vTexture = aTexture;
    vColor = aColor;
    gl_Position = vec4(aPosition.x / uSize.x * 2.0 - 1.0, 1.0 - aPosition.y / uSize.y * 2.0, 0.0, 1.0);
}
)";

// A plain rectangle has no place in the font picture; it says so with a
// coordinate of -1. The test is against -0.5 because, at the edge of a letter
// in the picture's first column, the coordinate can come out a hair below 0.
const char* kFragmentShader = R"(#version 410 core
in vec2 vTexture;
in vec4 vColor;
uniform sampler2D uFont;
out vec4 fragColor;

void main() {
    float ink = vTexture.x < -0.5 ? 1.0 : texture(uFont, vTexture).r;
    fragColor = vec4(vColor.rgb, vColor.a * ink);
}
)";

unsigned int compile(GLenum type, const char* source, std::string& error) {
    unsigned int shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    int ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(shader, sizeof log, nullptr, log);
        error = std::string("menu shader did not compile: ") + log;
        return 0;
    }
    return shader;
}

}  // namespace

bool Ui::init(const std::string& fontFile, std::string& error) {
    // The font is a binary PGM: "P5", width, height, 255, then one byte per pixel.
    std::ifstream file(fontFile, std::ios::binary);
    std::string magic;
    int maximum = 0;
    if (!(file >> magic >> atlasWidth_ >> atlasHeight_ >> maximum) || magic != "P5" || maximum != 255) {
        error = "cannot read the menu font " + fontFile + " (make it with simulator/tools/make_font.py)";
        return false;
    }
    file.get();  // the single whitespace character before the pixels
    std::string pixels((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (pixels.size() != static_cast<size_t>(atlasWidth_) * atlasHeight_ || atlasWidth_ < 100) {
        error = fontFile + " is not a font made by simulator/tools/make_font.py";
        return false;
    }
    // Its first row holds numbers, not pixels: see tools/make_font.py.
    auto number = [&](int index) { return static_cast<unsigned char>(pixels[index]); };
    for (int i = 0; i < 95; ++i) advance_[i] = number(i) / 4.0;
    cellWidth_ = number(95), cellHeight_ = number(96), padding_ = number(97), fontSize_ = number(98);
    for (int i = 0; i < 100; ++i) pixels[i] = 0;

    glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, atlasWidth_, atlasHeight_, 0, GL_RED, GL_UNSIGNED_BYTE, pixels.data());
    glGenerateMipmap(GL_TEXTURE_2D);  // smaller copies, for clean text on a non-Retina screen
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    unsigned int vertex = compile(GL_VERTEX_SHADER, kVertexShader, error);
    unsigned int fragment = compile(GL_FRAGMENT_SHADER, kFragmentShader, error);
    if (!vertex || !fragment) return false;
    program_ = glCreateProgram();
    glAttachShader(program_, vertex);
    glAttachShader(program_, fragment);
    glLinkProgram(program_);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    int ok = 0;
    glGetProgramiv(program_, GL_LINK_STATUS, &ok);
    if (!ok) {
        error = "menu shaders did not link";
        return false;
    }

    glGenVertexArrays(1, &vertexArray_);
    glGenBuffers(1, &buffer_);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    const int stride = 8 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(4 * sizeof(float)));
    glBindVertexArray(0);
    return true;
}

void Ui::begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held) {
    width_ = width, height_ = height, scale_ = scale;
    mouseX_ = mouseX, mouseY_ = mouseY, clicked_ = clicked, held_ = held;
    if (!held && !clicked) draggedSlider_ = -1;
    vertices_.clear();
}

// Adds a rectangle of two triangles. Positions are in points; `u`, `v` are in font pixels.
void Ui::quad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color) {
    const double left = x * scale_, top = y * scale_, right = (x + w) * scale_, bottom = (y + h) * scale_;
    const double corners[6][4] = {{left, top, u0, v0},     {right, top, u1, v0}, {right, bottom, u1, v1},
                                  {left, top, u0, v0}, {right, bottom, u1, v1}, {left, bottom, u0, v1}};
    for (const auto& c : corners) {
        vertices_.insert(vertices_.end(),
                         {static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2] / atlasWidth_),
                          static_cast<float>(c[3] / atlasHeight_), color.r, color.g, color.b, color.a});
    }
}

void Ui::rect(double x, double y, double w, double h, Color color) {
    quad(x, y, w, h, -atlasWidth_, 0, -atlasWidth_, 0, color);
}

void Ui::background(double x, double y, double w, double h, Color color) {
    std::vector<float> front;
    front.swap(vertices_);
    rect(x, y, w, h, color);
    vertices_.insert(vertices_.end(), front.begin(), front.end());
}

double Ui::textWidth(const std::string& words, double size) const {
    double width = 0;
    for (unsigned char c : words) width += advance_[c >= 32 && c <= 126 ? c - 32 : '?' - 32];
    return width * size / fontSize_;
}

void Ui::text(double x, double y, const std::string& words, double size, Color color) {
    const double k = size / fontSize_;  // points per font pixel
    // Start on a whole pixel, so the letters are not smeared across two.
    double pen = std::round(x * scale_) / scale_;
    const double top = std::round(y * scale_) / scale_;
    for (unsigned char c : words) {
        const int index = c >= 32 && c <= 126 ? c - 32 : '?' - 32;
        const double u = (index % 16) * cellWidth_, v = 1 + (index / 16) * cellHeight_;
        quad(pen - padding_ * k, top, cellWidth_ * k, cellHeight_ * k, u, v, u + cellWidth_, v + cellHeight_, color);
        pen += advance_[index] * k;
    }
}

double Ui::paragraph(double x, double y, double width, const std::string& words, double size, Color color) {
    const double lineHeight = size * 1.35;
    std::istringstream in(words);
    std::string word, line;
    double used = 0;
    auto flush = [&]() {
        if (line.empty()) return;
        text(x, y + used, line, size, color);
        used += lineHeight;
        line.clear();
    };
    while (in >> word) {
        if (!line.empty() && textWidth(line + " " + word, size) > width) flush();
        // A word too long for a line by itself, such as a file path, is cut where the line ends.
        while (textWidth(word, size) > width) {
            size_t fits = 1;
            while (fits < word.size() && textWidth(word.substr(0, fits + 1), size) <= width) ++fits;
            line = word.substr(0, fits);
            flush();
            word.erase(0, fits);
        }
        line += (line.empty() ? "" : " ") + word;
    }
    flush();
    return used;
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, bool active) {
    const bool hovered = mouseX_ >= x && mouseX_ < x + w && mouseY_ >= y && mouseY_ < y + h;
    const Color chosen{0.10f, 0.57f, 0.77f, 1.0f};  // the blue Isaac Sim marks a selection with
    Color fill{1, 1, 1, hovered ? 0.20f : 0.09f};
    if (active) fill = chosen;
    rect(x, y, w, h, fill);
    const double size = 13;
    const Color ink = active ? Color{1, 1, 1, 1} : Color{0.93f, 0.94f, 0.95f, 1.0f};
    text(x + 12, y + (h - size * 1.3) / 2, label, size, ink);
    return hovered && clicked_;
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction) {
    const Color grey{0.80f, 0.82f, 0.85f, 1.0f}, white{0.96f, 0.97f, 0.98f, 1.0f}, blue{0.10f, 0.57f, 0.77f, 1.0f};
    text(x, y, label, 11.5, grey);
    text(x + w - textWidth(value, 11.5), y, value, 11.5, white);

    const double trackTop = y + 24, trackHeight = 5, handleWidth = 8;
    const bool onTrack = mouseX_ >= x && mouseX_ < x + w && mouseY_ >= trackTop - 7 && mouseY_ < trackTop + trackHeight + 7;
    if (clicked_ && onTrack) draggedSlider_ = id;
    bool changed = false;
    if (draggedSlider_ == id && (held_ || clicked_)) {
        // The handle's middle follows the pointer, and stops at the track's ends.
        double wanted = (mouseX_ - x - handleWidth / 2) / (w - handleWidth);
        wanted = wanted < 0 ? 0 : wanted > 1 ? 1 : wanted;
        changed = wanted != fraction;
        fraction = wanted;
    }
    const double handleLeft = x + fraction * (w - handleWidth);
    rect(x, trackTop, w, trackHeight, {1, 1, 1, 0.14f});
    rect(x, trackTop, handleLeft - x + handleWidth / 2, trackHeight, blue);
    rect(handleLeft, trackTop - 5, handleWidth, trackHeight + 10, draggedSlider_ == id || onTrack ? white : grey);
    return changed;
}

bool Ui::hovering(double x, double y, double w, double h) const {
    return mouseX_ >= x && mouseX_ < x + w && mouseY_ >= y && mouseY_ < y + h;
}

bool Ui::toggle(double x, double y, double w, const std::string& label, bool& on) {
    const double height = 26, pillWidth = 34, pillHeight = 16, knob = 12;
    const bool hovered = hovering(x, y, w, height);
    const bool flipped = hovered && clicked_;
    if (flipped) on = !on;
    text(x, y + (height - 13 * 1.3) / 2, label, 13, {0.93f, 0.94f, 0.95f, hovered ? 1.0f : 0.9f});
    const double pillLeft = x + w - pillWidth, pillTop = y + (height - pillHeight) / 2;
    rect(pillLeft, pillTop, pillWidth, pillHeight, on ? Color{0.10f, 0.57f, 0.77f, 1.0f} : Color{1, 1, 1, hovered ? 0.26f : 0.18f});
    rect(on ? pillLeft + pillWidth - knob - 2 : pillLeft + 2, pillTop + 2, knob, knob, {0.96f, 0.97f, 0.98f, 1.0f});
    return flipped;
}

void Ui::end() {
    if (vertices_.empty()) return;
    glViewport(0, 0, width_, height_);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(program_);
    glUniform2f(glGetUniformLocation(program_, "uSize"), static_cast<float>(width_), static_cast<float>(height_));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glUniform1i(glGetUniformLocation(program_, "uFont"), 1);
    glBindVertexArray(vertexArray_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, vertices_.size() * sizeof(float), vertices_.data(), GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertices_.size() / 8));
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
