#include "ui.h"

#include <algorithm>
#include <chrono>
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
layout(location = 3) in vec2 aLocal;     // where this corner is from the middle of its rounded rectangle
layout(location = 4) in vec3 aShape;     // that rectangle's half width, half height and corner radius
uniform vec2 uSize;  // of the framebuffer
out vec2 vTexture;
out vec4 vColor;
out vec2 vLocal;
out vec3 vShape;

void main() {
    vTexture = aTexture;
    vColor = aColor;
    vLocal = aLocal;
    vShape = aShape;
    gl_Position = vec4(aPosition.x / uSize.x * 2.0 - 1.0, 1.0 - aPosition.y / uSize.y * 2.0, 0.0, 1.0);
}
)";

// A plain shape has no place in the font picture; it says so with a texture
// coordinate of -1. The test is against -0.5 because, at the edge of a letter
// in the picture's first column, the coordinate can come out a hair below 0.
//
// A rounded rectangle is one plain quad. Each pixel works out how far it is
// from the rounded outline and fades out across the last pixel, which gives
// smooth corners without any extra triangles.
const char* kFragmentShader = R"(#version 410 core
in vec2 vTexture;
in vec4 vColor;
in vec2 vLocal;
in vec3 vShape;
uniform sampler2D uFont;
out vec4 fragColor;

void main() {
    float ink = vTexture.x < -0.5 ? 1.0 : texture(uFont, vTexture).r;
    if (vShape.z >= 0.0) {
        vec2 beyond = abs(vLocal) - vShape.xy + vShape.z;
        float outside = length(max(beyond, 0.0)) + min(max(beyond.x, beyond.y), 0.0) - vShape.z;
        ink *= clamp(0.5 - outside, 0.0, 1.0);
    }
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

Color faded(Color color, float by) {
    color.a *= by;
    return color;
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
    const int stride = 13 * sizeof(float);
    const int sizes[5] = {2, 2, 4, 2, 3};  // position, texture, colour, local, shape
    size_t offset = 0;
    for (int i = 0; i < 5; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, sizes[i], GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offset * sizeof(float)));
        offset += sizes[i];
    }
    glBindVertexArray(0);
    return true;
}

void Ui::keys(const std::vector<KeyPress>& presses, bool enter, bool escape) {
    presses_ = presses, enter_ = enter, escape_ = escape;
}

std::string Ui::takeCopied() {
    std::string copied;
    copied.swap(copied_);
    return copied;
}

void Ui::begin(int width, int height, double scale, double mouseX, double mouseY, bool clicked, bool held) {
    width_ = width, height_ = height, scale_ = scale;
    mouseX_ = mouseX, mouseY_ = mouseY, clicked_ = clicked, held_ = held;
    if (!held && !clicked) draggedSlider_ = -1;
    fieldClicked_ = false;
    ++frame_;
    vertices_.clear();
    drawn_.clear();
}

std::string Ui::takeUnanswered() {
    std::string label;
    label.swap(unanswered_);
    return label;
}

void Ui::vertex(double x, double y, double u, double v, Color color, double localX, double localY, double halfW,
                double halfH, double radius) {
    vertices_.insert(vertices_.end(),
                     {static_cast<float>(x), static_cast<float>(y), static_cast<float>(u), static_cast<float>(v), color.r,
                      color.g, color.b, color.a, static_cast<float>(localX), static_cast<float>(localY),
                      static_cast<float>(halfW), static_cast<float>(halfH), static_cast<float>(radius)});
}

// A rectangle showing part of the font picture. Positions are in points; `u`, `v` are in font pixels.
void Ui::glyphQuad(double x, double y, double w, double h, double u0, double v0, double u1, double v1, Color color) {
    const double left = x * scale_, top = y * scale_, right = (x + w) * scale_, bottom = (y + h) * scale_;
    const double corners[6][4] = {{left, top, u0, v0},  {right, top, u1, v0},    {right, bottom, u1, v1},
                                  {left, top, u0, v0},  {right, bottom, u1, v1}, {left, bottom, u0, v1}};
    for (const auto& c : corners) vertex(c[0], c[1], c[2] / atlasWidth_, c[3] / atlasHeight_, color);
}

void Ui::rect(double x, double y, double w, double h, Color color, double radius) {
    // Edges on whole pixels, so a rectangle is never a blurred half pixel wide.
    const double left = std::round(x * scale_), top = std::round(y * scale_);
    const double right = std::round((x + w) * scale_), bottom = std::round((y + h) * scale_);
    const double halfW = (right - left) / 2, halfH = (bottom - top) / 2;
    const double r = radius > 0 ? std::min(radius * scale_, std::min(halfW, halfH)) : -1;
    const double corners[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    for (const auto& c : corners) {
        vertex(left + halfW + c[0] * halfW, top + halfH + c[1] * halfH, -1, 0, color, c[0] * halfW, c[1] * halfH, halfW, halfH, r);
    }
}

void Ui::line(double x0, double y0, double x1, double y1, double width, Color color) {
    const double dx = x1 - x0, dy = y1 - y0, length = std::sqrt(dx * dx + dy * dy);
    if (length <= 0) return;
    // A thin rectangle along the line: step sideways by half the width at each end.
    const double sx = -dy / length * width / 2, sy = dx / length * width / 2;
    const double corners[6][2] = {{x0 + sx, y0 + sy}, {x1 + sx, y1 + sy}, {x1 - sx, y1 - sy},
                                  {x0 + sx, y0 + sy}, {x1 - sx, y1 - sy}, {x0 - sx, y0 - sy}};
    for (const auto& c : corners) vertex(c[0] * scale_, c[1] * scale_, -1, 0, color);
}

void Ui::triangle(double x0, double y0, double x1, double y1, double x2, double y2, Color color) {
    vertex(x0 * scale_, y0 * scale_, -1, 0, color);
    vertex(x1 * scale_, y1 * scale_, -1, 0, color);
    vertex(x2 * scale_, y2 * scale_, -1, 0, color);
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
        const int column = index % 16, line = index / 16;
        const double u = column * cellWidth_, v = 1 + line * cellHeight_;
        glyphQuad(pen - padding_ * k, top, cellWidth_ * k, cellHeight_ * k, u, v, u + cellWidth_, v + cellHeight_, color);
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

double Ui::paragraphHeight(double width, const std::string& words, double size) {
    const size_t before = vertices_.size();
    const double height = paragraph(0, 0, width, words, size, {0, 0, 0, 0});
    vertices_.resize(before);  // drawn only to be measured
    return height;
}

bool Ui::hovering(double x, double y, double w, double h) const {
    return mouseX_ >= x && mouseX_ < x + w && mouseY_ >= y && mouseY_ < y + h;
}

bool Ui::button(double x, double y, double w, double h, const std::string& label, bool active) {
    const bool hovered = hovering(x, y, w, h);
    drawn_.push_back(label);
    const bool pretended = !pretendLabel_.empty() && pretendLabel_ == label;
    if (pretended) pretendLabel_.clear(), pretendAnswered_ = true;
    rect(x, y, w, h, active ? theme::accent : hovered ? theme::hover : theme::bar, 3);
    const double size = 12.5;
    const Color ink = active || hovered ? Color{1, 1, 1, 1} : theme::text;
    text(x + (w - textWidth(label, size)) / 2, y + (h - size * 1.36) / 2, label, size, ink);
    return (hovered && clicked_) || pretended;
}

bool Ui::row(double x, double y, double w, double h, const std::string& label, bool selected) {
    const bool hovered = hovering(x, y, w, h);
    drawn_.push_back(label);
    const bool pretended = !pretendLabel_.empty() && pretendLabel_ == label;
    if (pretended) pretendLabel_.clear(), pretendAnswered_ = true;
    if (selected || hovered) rect(x, y, w, h, selected ? theme::accent : theme::hover, 2);
    const double size = 12.5;
    text(x + 10, y + (h - size * 1.36) / 2, label, size, selected || hovered ? Color{1, 1, 1, 1} : theme::text);
    return (hovered && clicked_) || pretended;
}

bool Ui::section(double x, double y, double w, const std::string& label, bool& open) {
    const double height = 24;
    const bool hovered = hovering(x, y, w, height);
    drawn_.push_back(label);
    const bool pretended = !pretendLabel_.empty() && pretendLabel_ == label;
    if (pretended) pretendLabel_.clear(), pretendAnswered_ = true;
    if ((hovered && clicked_) || pretended) open = !open;
    rect(x, y, w, height, hovered ? theme::hover : theme::header, 2);
    // The triangle points down when the section is open, and right when it is closed.
    const double cx = x + 12, cy = y + height / 2, r = 4;
    if (open) {
        triangle(cx - r, cy - r * 0.6, cx + r, cy - r * 0.6, cx, cy + r * 0.8, theme::label);
    } else {
        triangle(cx - r * 0.6, cy - r, cx + r * 0.8, cy, cx - r * 0.6, cy + r, theme::label);
    }
    text(x + 24, y + (height - 12 * 1.36) / 2, label, 12, theme::text);
    return open;
}

bool Ui::slider(int id, double x, double y, double w, const std::string& label, const std::string& value, double& fraction) {
    const double height = 22, size = 12;
    const double boxLeft = x + w * 0.40, boxWidth = w * 0.60;  // name on the left, value box on the right
    text(x + 2, y + (height - size * 1.36) / 2, label, size, theme::label);

    const bool onBox = hovering(boxLeft, y, boxWidth, height);
    if (clicked_ && onBox) draggedSlider_ = id;
    bool changed = false;
    drawn_.push_back(label);
    if (!pretendSlider_.empty() && pretendSlider_ == label) {
        pretendSlider_.clear();
        const double wanted = pretendFraction_ < 0 ? 0 : pretendFraction_ > 1 ? 1 : pretendFraction_;
        changed = wanted != fraction;
        fraction = wanted;
    }
    if (draggedSlider_ == id && (held_ || clicked_)) {
        double wanted = (mouseX_ - boxLeft) / boxWidth;
        wanted = wanted < 0 ? 0 : wanted > 1 ? 1 : wanted;
        changed = wanted != fraction;
        fraction = wanted;
    }
    const bool lit = draggedSlider_ == id || onBox;
    rect(boxLeft, y, boxWidth, height, theme::field, 3);
    if (fraction > 0) rect(boxLeft, y, std::max(6.0, boxWidth * fraction), height, lit ? theme::accent : theme::fill, 3);
    text(boxLeft + (boxWidth - textWidth(value, size)) / 2, y + (height - size * 1.36) / 2, value, size, {1, 1, 1, 1});
    return changed;
}

bool Ui::progress(int id, double x, double y, double w, double& fraction, bool seekable) {
    const double height = 16, bar = 6;
    const bool over = seekable && hovering(x, y, w, height);
    if (clicked_ && over) draggedSlider_ = id;
    bool changed = false;
    if (seekable && draggedSlider_ == id && (held_ || clicked_)) {
        double wanted = (mouseX_ - x) / w;
        wanted = wanted < 0 ? 0 : wanted > 1 ? 1 : wanted;
        changed = wanted != fraction;
        fraction = wanted;
    }
    if (seekable && pretendSeek_ >= 0) {
        changed = pretendSeek_ != fraction;
        fraction = pretendSeek_ > 1 ? 1 : pretendSeek_;
        pretendSeek_ = -1;
    }
    const bool lit = seekable && (draggedSlider_ == id || over);
    const double top = y + (height - bar) / 2;
    rect(x, top, w, bar, theme::field, bar / 2);
    if (fraction > 0) rect(x, top, std::max(bar, w * fraction), bar, theme::accent, bar / 2);
    // A knob where it has got to, while the pointer is on it: something to take hold of.
    if (lit) rect(x + w * fraction - 5, y + height / 2 - 5, 10, 10, {1, 1, 1, 1}, 5);
    return changed;
}

bool Ui::toggle(double x, double y, double w, const std::string& label, bool& on, bool enabled) {
    const double height = 22, box = 14, size = 12;
    const bool hovered = enabled && hovering(x, y, w, height);
    drawn_.push_back(label);
    const bool pretended = !pretendLabel_.empty() && pretendLabel_ == label;
    if (pretended) pretendLabel_.clear(), pretendAnswered_ = true;
    const bool flipped = (hovered && clicked_) || (pretended && enabled);
    if (flipped) on = !on;
    const float fade = enabled ? 1.0f : 0.4f;  // a box that cannot be used is drawn faint
    text(x + 2, y + (height - size * 1.36) / 2, label, size, faded(hovered ? theme::text : theme::label, fade));
    const double left = x + w - box, top = y + (height - box) / 2;
    rect(left, top, box, box, faded(hovered ? theme::accent : theme::faint, fade), 3);  // its outline ...
    rect(left + 1, top + 1, box - 2, box - 2, faded(on ? theme::accent : theme::field, fade), 2);  // ... and inside
    if (on) {  // the tick: a short stroke down, then a long one up
        const Color white{1, 1, 1, fade};
        line(left + 3.2, top + 7.2, left + 5.9, top + 10.0, 1.6, white);
        line(left + 5.9, top + 10.0, left + 10.8, top + 4.2, 1.6, white);
    }
    return flipped;
}

int Ui::textField(int id, double x, double y, double w, std::string& text, size_t longest) {
    const double height = 26, size = 13, textLeft = x + 8;
    // Where in the text a point across the box falls: between which two letters.
    auto indexAt = [&](double px) {
        size_t best = 0;
        double nearest = 1e9;
        for (size_t i = 0; i <= text.size(); ++i) {
            const double away = std::abs(textLeft + textWidth(text.substr(0, i), size) - px);
            if (away < nearest) nearest = away, best = i;
        }
        return best;
    };
    // The ends of the word, or run of spaces, that `index` is in.
    auto wordStart = [&](size_t index) {
        while (index > 0 && (text[index - 1] == ' ') == (text[std::min(index, text.size() - 1)] == ' ')) --index;
        return index;
    };
    auto wordEnd = [&](size_t index) {
        while (index < text.size() && (text[index] == ' ') == (text[index > 0 ? index - 1 : 0] == ' ')) ++index;
        return index;
    };

    const bool inside = hovering(x, y, w, height);
    if (clicked_ && inside) {
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        const bool again = focused_ == id && now - lastClickAt_ < 0.4;
        lastClickAt_ = now;
        focused_ = id;
        fieldClicked_ = true;
        selectAll_ = false;
        cursor_ = anchor_ = indexAt(mouseX_);
        if (again && !text.empty()) {  // a double click takes the whole word
            const size_t on = std::min(cursor_, text.size() - 1);
            anchor_ = on, cursor_ = on + 1;
            while (anchor_ > 0 && (text[anchor_ - 1] == ' ') == (text[on] == ' ')) --anchor_;
            while (cursor_ < text.size() && (text[cursor_] == ' ') == (text[on] == ' ')) ++cursor_;
        } else {
            selecting_ = true;
        }
    }
    const bool mine = focused_ == id;
    int result = 0;
    if (mine) {
        if (selectAll_) anchor_ = 0, cursor_ = text.size(), selectAll_ = false;
        cursor_ = std::min(cursor_, text.size());
        anchor_ = std::min(anchor_, text.size());
        if (!held_) selecting_ = false;
        if (selecting_ && !clicked_) cursor_ = indexAt(mouseX_);  // dragging stretches the selection

        // Removes what is selected, if anything is. Returns whether it did.
        auto removeSelection = [&]() {
            const size_t from = std::min(cursor_, anchor_), to = std::max(cursor_, anchor_);
            if (from == to) return false;
            text.erase(from, to - from);
            cursor_ = anchor_ = from;
            return true;
        };
        for (const KeyPress& press : presses_) {
            const size_t from = std::min(cursor_, anchor_), to = std::max(cursor_, anchor_);
            switch (press.key) {
                case Key::Left:
                    // With something selected, an unshifted arrow goes to that end of it.
                    if (!press.shift && from != to) cursor_ = from;
                    else if (press.word) cursor_ = cursor_ > 0 ? wordStart(cursor_ - 1) : 0;
                    else if (cursor_ > 0) --cursor_;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Right:
                    if (!press.shift && from != to) cursor_ = to;
                    else if (press.word) cursor_ = cursor_ < text.size() ? wordEnd(cursor_ + 1) : text.size();
                    else if (cursor_ < text.size()) ++cursor_;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Home:
                    cursor_ = 0;
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::End:
                    cursor_ = text.size();
                    if (!press.shift) anchor_ = cursor_;
                    break;
                case Key::Backspace:
                    if (!removeSelection() && cursor_ > 0) {
                        const size_t start = press.word ? wordStart(cursor_ - 1) : cursor_ - 1;
                        text.erase(start, cursor_ - start);
                        cursor_ = anchor_ = start;
                    }
                    break;
                case Key::Delete:
                    if (!removeSelection() && cursor_ < text.size()) {
                        const size_t stop = press.word ? wordEnd(cursor_ + 1) : cursor_ + 1;
                        text.erase(cursor_, stop - cursor_);
                    }
                    break;
                case Key::SelectAll:
                    anchor_ = 0, cursor_ = text.size();
                    break;
                case Key::Copy:
                case Key::Cut:
                    if (from != to) copied_ = text.substr(from, to - from);
                    if (press.key == Key::Cut) removeSelection();
                    break;
                case Key::Type: {
                    // Typing, or pasting, replaces what is selected and goes in at the cursor.
                    const char c = press.character;
                    const bool allowed = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' ||
                                         c == '_' || c == ' ';
                    if (!allowed) break;
                    removeSelection();
                    if (text.size() >= longest) break;
                    text.insert(text.begin() + static_cast<long>(cursor_), c);
                    anchor_ = ++cursor_;
                    break;
                }
            }
        }
        if (enter_) result = 1;
        if (escape_) result = -1;
        if (result) focused_ = -1;
    }
    // A box with a one-pixel outline, blue while it has the keyboard.
    rect(x, y, w, height, mine ? theme::accent : inside ? theme::faint : theme::field, 3);
    rect(x + 1, y + 1, w - 2, height - 2, theme::field, 2);
    if (mine && cursor_ != anchor_) {  // the selection, behind the letters
        const double from = textLeft + textWidth(text.substr(0, std::min(cursor_, anchor_)), size);
        const double to = textLeft + textWidth(text.substr(0, std::max(cursor_, anchor_)), size);
        rect(from, y + 4, to - from, height - 8, theme::accent, 1);
    }
    this->text(textLeft, y + (height - size * 1.36) / 2, text, size, {1, 1, 1, 1});
    if (mine && (frame_ / 30 % 2 == 0 || selecting_)) {  // the cursor, blinking
        rect(textLeft + textWidth(text.substr(0, cursor_), size), y + 5, 1.5, height - 10, {1, 1, 1, 1});
    }
    return result;
}

void Ui::end() {
    // A pretend click or slide that nothing answered to is remembered, to be reported.
    if (!pretendLabel_.empty()) unanswered_ = pretendLabel_;
    if (!pretendSlider_.empty()) unanswered_ = pretendSlider_;
    pretendLabel_.clear();
    pretendSlider_.clear();
    pretendSeek_ = -1;
    drawnLast_ = drawn_;
    // A click elsewhere takes the keyboard away from a text box. So does a pretend one.
    if ((clicked_ || pretendAnswered_) && !fieldClicked_) focused_ = -1;
    pretendAnswered_ = false;
    presses_.clear();
    enter_ = escape_ = false;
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
    glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertices_.size() / 13));
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
