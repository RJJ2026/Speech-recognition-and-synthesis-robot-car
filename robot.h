//robot.h

#ifndef ROBOT_H
#define ROBOT_H

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

// Drives the MOTION 2350 Pro over USB serial.
class Robot {
public:
    ~Robot();
    bool init(const char* port = "/dev/ttyACM0");

    void forward();
    void backward();
    void strafeRight();
    void strafeLeft();
    void rotateRight();
    void rotateLeft();
void forwardRight(); void forwardLeft();
void backRight();    void backLeft();
void moveAngle(float degrees);
    void stop();
    void shutDown();

private:
    void set(float vx, float vy, float w);
    void send();              // call with lock_ held
    void heartbeat();

    int fd_ = -1;
    std::string command_ = "0 0 0\n";
    std::chrono::steady_clock::time_point setAt_;
    std::mutex lock_;
    std::atomic<bool> running_{false};
    std::thread thread_;
};

#endif // ROBOT_H
