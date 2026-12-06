// Films the simulator's own window into a movie file.
//
// The pictures come from the simulator itself, frame by frame, so nothing
// else on the screen is in the film and macOS does not have to be asked for
// permission to record the screen. Squeezing them into an H.264 movie is the
// one part that is not the project's code: macOS's own encoder does it
// (AVFoundation), as GLFW opens the window and OpenGL fills it.
#pragma once

#include <string>

class VideoWriter {
public:
    VideoWriter();
    ~VideoWriter();  // finishes a film still being made

    // Begins a film `width` by `height` pixels in the file at `path`, an
    // .mp4, replacing any file already there. Both sizes are rounded down to
    // even numbers, as the encoder needs. Returns false and fills `error` if
    // it cannot.
    bool start(const std::string& path, int width, int height, std::string& error);

    // Adds one picture, taken `seconds` after the film began: `width` by
    // `height` pixels as given to start(), four bytes each in the order
    // blue, green, red, alpha, bottom row first, which is how OpenGL hands
    // them over. Returns false if it was left out because the encoder had
    // not caught up; the film then just holds the picture before a little longer.
    bool add(const unsigned char* bgra, double seconds);

    // Ends the film and waits for the file to be complete. Returns false and
    // fills `error` if the file could not be finished.
    bool finish(std::string& error);

    bool filming() const { return state_ != nullptr; }
    int width() const { return width_; }    // of the film: even numbers
    int height() const { return height_; }
    long frames() const { return frames_; }  // pictures in the film so far

private:
    struct State;
    State* state_ = nullptr;
    int width_ = 0, height_ = 0, sourceWidth_ = 0, sourceHeight_ = 0;
    long frames_ = 0;
    double last_ = -1;
};
