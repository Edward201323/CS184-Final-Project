// The simulator's panel and viewport overlays: rectangles, lines, text and
// the controls built from them, drawn over the 3D view.
//
// It works the "immediate" way: every frame the program says what is on
// screen, and a control's call answers whether it was just used. Almost
// nothing is remembered between frames.
//
// The look follows NVIDIA Isaac Sim's panels: neutral dark greys, one blue
// for whatever is selected, Open Sans, small rounded corners.
#pragma once

#include <string>
#include <vector>

struct Color {
    float r, g, b, a;
};

// What a key does to a text box: type a character, or edit what is there.
enum class Key { Left, Right, Home, End, Backspace, Delete, SelectAll, Copy, Cut, Type };

struct KeyPress {
    Key key;
    bool shift = false;  // held: the selection stretches instead of the cursor just moving
    bool word = false;   // Left and Right jump a whole word; Backspace and Delete remove one
    char character = 0;  // for Key::Type: the character typed
};

// The palette, taken from Isaac Sim's default dark style.
namespace theme {
const Color panel{0.271f, 0.271f, 0.271f, 1};    // #454545  a panel's background
const Color bar{0.161f, 0.161f, 0.161f, 1};      // #292929  the strip a panel's tab sits on; buttons
const Color header{0.204f, 0.204f, 0.196f, 1};   // #343432  a section's header
const Color field{0.122f, 0.129f, 0.137f, 1};    // #1F2123  anything that holds a value: boxes, lists, sliders
const Color hover{0.227f, 0.227f, 0.227f, 1};    // #3A3A3A  a button or row under the pointer
const Color accent{0.102f, 0.569f, 0.773f, 1};   // #1A91C5  what is selected or switched on
const Color fill{0.165f, 0.369f, 0.482f, 1};     // #2A5E7B  the filled part of a slider
const Color text{0.80f, 0.80f, 0.80f, 1};        // #CCCCCC
const Color label{0.62f, 0.62f, 0.62f, 1};       // #9E9E9E  names of things, less prominent than their values
const Color faint{0.47f, 0.47f, 0.47f, 1};       // #787878  hints
const Color warning{1.0f, 0.74f, 0.30f, 1};      // amber, for anything that needs a second look
}  // namespace theme

class Ui {
public:
    // Call once, after an OpenGL context exists. `fontFile` is the picture of
    // the letters made by tools/make_font.py. Returns false and fills `error`
    // if it cannot be read or the shader fails.
    bool init(const std::string& fontFile, std::string& error);

    // The keys pressed since the last frame, in the order they were pressed,
    // for the text box that has the keyboard: characters typed and the keys
    // that edit. Pasted text counts as typed. Call before begin().
    void keys(const std::vector<KeyPress>& presses, bool enter, bool escape);

    // The text a Copy or Cut key took from a text box this frame, for the
    // clipboard; empty if there was none. Call after end().
    std::string takeCopied();

    // Starts a frame. Positions and sizes given to the calls below are in
    // window points, measured from the top left; `scale` is how many
    // framebuffer pixels one point covers (2 on a Retina screen). `clicked`
    // says the mouse button went down this frame, at (`mouseX`, `mouseY`), and
    // `held` that it is down now.
    void begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held);

    // ---- Shapes and text ----

    // A filled rectangle; `radius` rounds its corners.
    void rect(double x, double y, double w, double h, Color color, double radius = 0);
    void line(double x0, double y0, double x1, double y1, double width, Color color);
    void triangle(double x0, double y0, double x1, double y1, double x2, double y2, Color color);

    // Draws one line of text whose top is at `y`. `size` is the letter height in points.
    void text(double x, double y, const std::string& words, double size, Color color);
    double textWidth(const std::string& words, double size) const;

    // Draws text broken into lines no wider than `width`. Returns the height it took.
    double paragraph(double x, double y, double width, const std::string& words, double size, Color color);
    // The height paragraph() would take, without drawing anything.
    double paragraphHeight(double width, const std::string& words, double size);

    // ---- Controls ----

    // A button with its label in the middle. Returns true if it was clicked
    // this frame. `active` draws it in the selection colour.
    bool button(double x, double y, double w, double h, const std::string& label, bool active);

    // One row of a list: flat, label on the left, lit under the pointer, in
    // the selection colour when `selected`. Returns true if it was clicked.
    bool row(double x, double y, double w, double h, const std::string& label, bool selected);

    // A section's header, 24 points high, with a small triangle that points
    // down while the section is open. A click flips `open`. Returns `open`.
    bool section(double x, double y, double w, const std::string& label, bool& open);

    // A slider as one row, 22 points high: `label` on the left, and on the
    // right a box that fills from the left, with `value` written in it.
    // `fraction` is how full it is, 0 to 1; clicking or dragging in the box
    // changes it. Returns true if it changed. `id` tells one slider from
    // another while it is dragged.
    bool slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction);

    // A thin bar that fills from the left, in a row 16 points high, showing
    // how far along something is. `fraction` is how full it is, 0 to 1. With
    // `seekable`, clicking or dragging on it changes `fraction`, and it
    // returns true while that is happening. `id` tells one bar from another
    // while it is dragged; it shares its numbers with the sliders.
    bool progress(int id, double x, double y, double w, double& fraction, bool seekable);

    // A tick box as one row, 22 points high: `label` on the left, the box on
    // the right, ticked when `on`. A click anywhere on the row flips it.
    // Returns true if it was flipped this frame. With `enabled` false it is
    // drawn faded and cannot be flipped.
    bool toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled = true);

    // A one-line text box, 26 points high, holding `text`. A click on it
    // gives it the keyboard; a click anywhere else takes the keyboard away.
    // While it has the keyboard it edits as a text box usually does: a click
    // puts the cursor where it lands, a drag or Shift with the arrow keys
    // selects, a double click selects a word, typing or pasting replaces
    // what is selected, and the arrow, Home, End, Backspace and Delete keys
    // do what they do elsewhere. Only letters, digits, spaces, "-" and "_"
    // go in, up to `longest` characters. Returns +1 on the frame Enter is
    // pressed in it, -1 on the frame Escape is, otherwise 0. `id` tells one
    // box from another.
    int textField(int id, double x, double y, double w, std::string& text, size_t longest);

    // Gives the keyboard to the text box with this id, with all its text
    // selected, ready to be typed over.
    void focus(int id) { focused_ = id, fieldClicked_ = true, selectAll_ = true; }

    // True while a text box has the keyboard, so the keys mean typing and nothing else.
    bool editing() const { return focused_ >= 0; }

    // True while the text box with this id has the keyboard.
    bool typingIn(int id) const { return focused_ == id; }

    // ---- For tests: working the controls by name, without a mouse ----

    // As if the button, row, tick box or section header with this label were
    // clicked in the coming frame. Call before begin(). A tick box that
    // cannot be used ignores it, as it would a real click.
    void pretendClick(const std::string& label) { pretendLabel_ = label; }
    // As if the slider with this label were dragged to `fraction` in the coming frame.
    void pretendSlide(const std::string& label, double fraction) { pretendSlider_ = label, pretendFraction_ = fraction; }
    // As if a progress bar that can be dragged were dragged to `fraction` in the coming frame.
    void pretendSeek(double fraction) { pretendSeek_ = fraction; }
    // The label of a pretend click or slide that no control answered to in
    // the frame just drawn; empty if there was none. Call after end().
    std::string takeUnanswered();
    // The labels of the controls drawn in the frame just finished, in the order they were drawn.
    const std::vector<std::string>& drawn() const { return drawnLast_; }

    // True if the pointer is inside this rectangle.
    bool hovering(double x, double y, double w, double h) const;

    // Draws everything asked for since begin().
    void end();

private:
    // One corner of a shape. `localX/Y`, `halfW/H` and `radius` describe the
    // rounded rectangle the corner belongs to, in pixels; a negative radius
    // means there is none and the shape is drawn as it is.
    void vertex(double x, double y, double u, double v, Color color, double localX = 0, double localY = 0, double halfW = 0,
                double halfH = 0, double radius = -1);
    void glyphQuad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color);

    std::vector<float> vertices_;  // thirteen numbers per corner, positions in framebuffer pixels
    unsigned int program_ = 0, vertexArray_ = 0, buffer_ = 0, texture_ = 0;
    int width_ = 1, height_ = 1;
    double scale_ = 1, mouseX_ = 0, mouseY_ = 0;
    bool clicked_ = false, held_ = false;
    int draggedSlider_ = -1;  // the slider being dragged, or -1
    int focused_ = -1;        // the text box that has the keyboard, or -1
    bool fieldClicked_ = false;
    long frame_ = 0;          // counts frames, to blink the text cursor
    std::string copied_;
    std::vector<KeyPress> presses_;
    // The focused text box's cursor, and where its selection started; the
    // selected text is whatever lies between the two.
    size_t cursor_ = 0, anchor_ = 0;
    bool selectAll_ = false;      // select everything the next time the focused box is drawn
    bool selecting_ = false;      // the mouse is being dragged across the focused box
    double lastClickAt_ = -10;    // when the focused box was last clicked, to spot a double click
    bool enter_ = false, escape_ = false;
    std::string pretendLabel_, pretendSlider_, unanswered_;
    double pretendFraction_ = 0, pretendSeek_ = -1;
    bool pretendAnswered_ = false;  // a pretend click found its control this frame
    std::vector<std::string> drawn_, drawnLast_;

    // The font picture: characters 32-126, sixteen to a row, one cell each.
    int atlasWidth_ = 1, atlasHeight_ = 1, cellWidth_ = 1, cellHeight_ = 1, padding_ = 0, fontSize_ = 1;
    double advance_[95] = {};  // how far each character moves the pen, in font pixels
};
