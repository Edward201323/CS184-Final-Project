// Receives the streamer's joint-angle datagrams without ever waiting for one.
#pragma once

#include <string>

// One datagram: "seq t shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper".
struct Sample {
    long long seq = 0;
    double t = 0;          // Unix time in seconds when the sample was taken
    double values[6] = {};  // five joints in radians, then the gripper as 0-1
};

class UdpReceiver {
public:
    ~UdpReceiver();

    // Starts listening on 127.0.0.1:`port`. Returns false and fills `error` if the port is taken.
    bool open(int port, std::string& error);

    // Takes everything that has arrived since the last call and returns how
    // many samples that was. The newest one is left in `latest`. Returns at
    // once when nothing is waiting.
    int drain(Sample& latest);

    long long received = 0;   // samples so far
    long long lost = 0;       // gaps in `seq`
    long long malformed = 0;  // datagrams that could not be read

private:
    int socket_ = -1;
    long long expectedSeq_ = -1;
};
