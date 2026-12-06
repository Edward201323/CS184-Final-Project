// Runs another program alongside the simulator: the Python streamer that
// reads the arm or plays a recording into the socket.
#pragma once

#include <string>
#include <vector>

class ChildProcess {
public:
    ~ChildProcess();

    // Starts `command` (the program's path, then its arguments), stopping any
    // earlier one first. Returns false and fills `error` if it cannot start.
    //
    // `finishesItself` is for a program that must never be cut short: the one
    // holding the real arm up. It is told to finish by closing its input, and
    // is then left to fold the arm away and switch the motors off, even if
    // the simulator has quit by then.
    bool start(const std::vector<std::string>& command, std::string& error, bool finishesItself = false);

    // Writes to the program's standard input. Does nothing if it has gone.
    void send(const std::string& text);

    // Closes the program's standard input, which tells it nothing more is coming.
    void closeInput();

    // Does to the program what one press of Ctrl-C would, and does not wait.
    void interrupt();

    // Asks the program to finish the way Ctrl-C would, so it can close the
    // arm's serial port, waits up to two seconds, then ends it by force.
    // A program started with `finishesItself` is never forced: its input is
    // closed and it is left to finish by itself, without being waited for.
    void stop();

    // True while the program is running. Also collects what it has printed;
    // call it every frame.
    bool running();

    int exitCode() const { return exitCode_; }                // once it has stopped; 0 means it finished normally
    const std::string& lastLine() const { return lastLine_; }  // the last thing it printed

    // Every complete line it has printed since this was last called.
    std::vector<std::string> takeLines();

private:
    void readOutput();
    void finish(int status);
    void letGo();

    int pid_ = -1, output_ = -1, input_ = -1, exitCode_ = 0;
    bool finishesItself_ = false;
    std::string partial_, lastLine_;
    std::vector<std::string> lines_;
};
