#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

class Robot {
public:
    Robot() = default;
    ~Robot();

    // Non-copyable because it owns a serial file descriptor and a thread.
    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    bool init(const char* port);

    void moveAngle(float degrees);

    void forward();
    void backward();
    void strafeRight();
    void strafeLeft();

    void rotateRight();
    void rotateLeft();

    void forwardRight();
    void forwardLeft();
    void backRight();
    void backLeft();

    void stop();
    void shutDown();

private:
    void send();
    void heartbeat();
    void set(float vx, float vy, float w);

    int fd_ = -1;

    std::thread thread_;
    std::atomic<bool> running_{false};

    std::mutex lock_;
    std::string command_ = "0 0 0\n";
    std::chrono::steady_clock::time_point setAt_ =
        std::chrono::steady_clock::now();
};
