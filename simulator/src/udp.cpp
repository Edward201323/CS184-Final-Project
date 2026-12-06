#include "udp.h"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

UdpReceiver::~UdpReceiver() {
    if (socket_ >= 0) close(socket_);
}

bool UdpReceiver::open(int port, std::string& error) {
    socket_ = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr*>(&address), sizeof address) < 0 ||
        fcntl(socket_, F_SETFL, O_NONBLOCK) < 0 ||  // non-blocking: reading never holds up a frame
        fcntl(socket_, F_SETFD, FD_CLOEXEC) < 0) {  // not passed on to programs the simulator starts
        error = "cannot listen on 127.0.0.1:" + std::to_string(port) + " (" + std::strerror(errno) + ")";
        if (socket_ >= 0) close(socket_);
        socket_ = -1;
        return false;
    }
    return true;
}

int UdpReceiver::drain(Sample& latest) {
    int count = 0;
    char text[512];
    while (socket_ >= 0) {
        ssize_t size = recv(socket_, text, sizeof text - 1, 0);
        if (size < 0) break;  // nothing left to read
        text[size] = '\0';
        Sample sample;
        double* v = sample.values;
        int fields = std::sscanf(text, "%lld %lf %lf %lf %lf %lf %lf %lf", &sample.seq, &sample.t, &v[0], &v[1],
                                 &v[2], &v[3], &v[4], &v[5]);
        if (fields != 8) {
            ++malformed;
            continue;
        }
        // A lower number than expected means the sender restarted, not a loss.
        if (expectedSeq_ >= 0 && sample.seq > expectedSeq_) lost += sample.seq - expectedSeq_;
        expectedSeq_ = sample.seq + 1;
        latest = sample;
        ++received;
        ++count;
    }
    return count;
}
