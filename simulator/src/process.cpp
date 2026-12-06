#include "process.h"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <thread>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

ChildProcess::~ChildProcess() {
    stop();
}

// Lets go of a program that must never be cut short: its input is closed,
// which it takes as "finish", and it is left to carry on by itself. What it
// prints from now on goes nowhere.
void ChildProcess::letGo() {
    closeInput();
    if (output_ >= 0) close(output_);
    output_ = -1;
    pid_ = -1;
    finishesItself_ = false;
}

bool ChildProcess::start(const std::vector<std::string>& command, std::string& error, bool finishesItself) {
    stop();
    lastLine_.clear();
    partial_.clear();
    lines_.clear();
    exitCode_ = 0;

    // One pipe carries everything the program prints back to the simulator,
    // another carries what the simulator tells it.
    int ends[2], inputEnds[2];
    if (pipe(ends) != 0 || pipe(inputEnds) != 0) {
        error = std::string("cannot create a pipe: ") + std::strerror(errno);
        return false;
    }
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, inputEnds[0], STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions, ends[1], STDERR_FILENO);
    for (int end : {ends[0], ends[1], inputEnds[0], inputEnds[1]}) posix_spawn_file_actions_addclose(&actions, end);

    std::vector<char*> arguments;
    for (const std::string& part : command) arguments.push_back(const_cast<char*>(part.c_str()));
    arguments.push_back(nullptr);
    // The simulator's own environment, plus a setting that makes Python print
    // each line at once instead of saving lines up while writing to a pipe.
    std::vector<char*> environment;
    for (char** variable = environ; *variable; ++variable) environment.push_back(*variable);
    char unbuffered[] = "PYTHONUNBUFFERED=1";
    environment.push_back(unbuffered);
    environment.push_back(nullptr);

    // Ctrl-C must mean something to the program, whatever it means to the
    // simulator: started in the background of a shell, the simulator has
    // Ctrl-C switched off, and the program would inherit that and never hear
    // interrupt() or stop().
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    sigset_t usual;
    sigemptyset(&usual);
    sigaddset(&usual, SIGINT);
    posix_spawnattr_setsigdefault(&attributes, &usual);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);

    pid_t pid = -1;
    const int failed = posix_spawn(&pid, command[0].c_str(), &actions, &attributes, arguments.data(), environment.data());
    posix_spawnattr_destroy(&attributes);
    posix_spawn_file_actions_destroy(&actions);
    close(ends[1]);
    close(inputEnds[0]);
    if (failed) {
        close(ends[0]);
        close(inputEnds[1]);
        error = "cannot start " + command[0] + ": " + std::strerror(failed);
        return false;
    }
    pid_ = pid;
    output_ = ends[0];
    input_ = inputEnds[1];
    finishesItself_ = finishesItself;
    fcntl(output_, F_SETFL, O_NONBLOCK);  // reading its output never holds up a frame
    fcntl(input_, F_SETFL, O_NONBLOCK);   // nor does writing to it
    // A program started later must not inherit these ends: its copy of this
    // one's input would keep that input open after the simulator closes it.
    fcntl(output_, F_SETFD, FD_CLOEXEC);
    fcntl(input_, F_SETFD, FD_CLOEXEC);
    return true;
}

void ChildProcess::send(const std::string& text) {
    if (input_ >= 0 && write(input_, text.data(), text.size()) < 0 && errno == EPIPE) closeInput();
}

void ChildProcess::closeInput() {
    if (input_ >= 0) close(input_);
    input_ = -1;
}

void ChildProcess::interrupt() {
    if (pid_ >= 0) kill(pid_, SIGINT);
}

std::vector<std::string> ChildProcess::takeLines() {
    std::vector<std::string> lines;
    lines.swap(lines_);
    return lines;
}

void ChildProcess::readOutput() {
    char buffer[1024];
    while (output_ >= 0) {
        const ssize_t size = read(output_, buffer, sizeof buffer);
        if (size <= 0) break;  // nothing more for now, or the program closed its end
        for (ssize_t i = 0; i < size; ++i) {
            // A line ends at a newline, or at a carriage return, which programs use to redraw a status line.
            if (buffer[i] == '\n' || buffer[i] == '\r') {
                if (!partial_.empty()) {
                    lastLine_ = partial_;
                    lines_.push_back(partial_);
                }
                partial_.clear();
            } else {
                partial_ += buffer[i];
            }
        }
    }
}

void ChildProcess::finish(int status) {
    readOutput();
    if (!partial_.empty()) {
        lastLine_ = partial_;
        lines_.push_back(partial_);
        partial_.clear();
    }
    if (output_ >= 0) close(output_);
    output_ = -1;
    closeInput();
    pid_ = -1;
    finishesItself_ = false;
    exitCode_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

bool ChildProcess::running() {
    if (pid_ < 0) return false;
    readOutput();
    int status = 0;
    if (waitpid(pid_, &status, WNOHANG) == pid_) {
        finish(status);
        return false;
    }
    return true;
}

void ChildProcess::stop() {
    if (pid_ < 0) return;
    if (finishesItself_) {  // never by force: it is holding the arm up
        letGo();
        return;
    }
    int status = 0;
    kill(pid_, SIGINT);
    for (int tries = 0; tries < 200; ++tries) {
        if (waitpid(pid_, &status, WNOHANG) == pid_) {
            finish(status);
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    kill(pid_, SIGKILL);
    waitpid(pid_, &status, 0);
    finish(status);
}
