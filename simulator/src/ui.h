// A small on-screen menu: rectangles, text and buttons drawn over the 3D view.
//
// It works the "immediate" way: every frame the program says what is on the
// menu, and a button's call answers whether it was just clicked. Nothing is
// remembered between frames.
#pragma once

#include <string>
#include <vector>

struct Color {
    float r, g, b, a;
};

class Ui {
public:
    // Call once, after an OpenGL context exists. `fontFile` is the picture of
    // the letters made by tools/make_font.py. Returns false and fills `error`
    // if it cannot be read or the shader fails.
    bool init(const std::string& fontFile, std::string& error);

    // Starts a frame. Positions and sizes given to the calls below are in
    // window points, measured from the top left; `scale` is how many
    // framebuffer pixels one point covers (2 on a Retina screen). `clicked`
    // says the mouse button went down this frame, at (`mouseX`, `mouseY`), and
    // `held` that it is down now.
    void begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held);

    void rect(double x, double y, double w, double h, Color color);

    // A rectangle that goes behind everything drawn so far this frame: the
    // menu's backdrop, whose height is only known once its contents are laid out.
    void background(double x, double y, double w, double h, Color color);

    // Draws one line of text whose top is at `y`. `size` is the letter height in points.
    void text(double x, double y, const std::string& words, double size, Color color);
    double textWidth(const std::string& words, double size) const;

    // Draws text broken into lines no wider than `width`. Returns the height it took.
    double paragraph(double x, double y, double width, const std::string& words, double size, Color color);

    // Draws a button. Returns true if it was clicked this frame. `active` marks the current choice.
    bool button(double x, double y, double w, double h, const std::string& label, bool active);

    // Draws a slider, 36 points high, with `label` and `value` written above
    // its track. `fraction` is where its handle is, from 0 at the left to 1 at
    // the right; clicking or dragging on the track changes it. Returns true if
    // it changed. `id` tells one slider from another while it is dragged.
    bool slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction);

    // Draws a switch, 26 points high: `label` on the left and a pill on the
    // right that is lit when `on`. A click anywhere on the row flips it.
    // Returns true if it was flipped this frame.
    bool toggle(double x, double y, double w, const std::string& label, bool& on);

    // True if the pointer is inside this rectangle.
    bool hovering(double x, double y, double w, double h) const;

    // Draws everything asked for since begin().
    void end();

private:
    void quad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color);

    std::vector<float> vertices_;  // x, y, u, v, r, g, b, a per corner, in framebuffer pixels
    unsigned int program_ = 0, vertexArray_ = 0, buffer_ = 0, texture_ = 0;
    int width_ = 1, height_ = 1;
    double scale_ = 1, mouseX_ = 0, mouseY_ = 0;
    bool clicked_ = false, held_ = false;
    int draggedSlider_ = -1;  // the slider being dragged, or -1

    // The font picture: characters 32-126, sixteen to a row, one cell each.
    int atlasWidth_ = 1, atlasHeight_ = 1, cellWidth_ = 1, cellHeight_ = 1, padding_ = 0, fontSize_ = 1;
    double advance_[95] = {};  // how far each character moves the pen, in font pixels
};
