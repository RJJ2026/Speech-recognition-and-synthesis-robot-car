#include "robot.h"
#include <cstdio>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>
//lidar navigation classes 
#include <cerrno>
#include <chrono>
#include <mutex>
#include <thread>
#include <string>
#include <vector>
#include <limits>
#include <queue>
#include <algorithm>
#include "lidar.h"
#include "navigator.h"

static const float SPEED = 0.4f;
// Backup limit, in case the main program hangs while the robot is moving.
static const auto MAX_MOVE = std::chrono::seconds(6);

Robot::~Robot() { shutDown(); }

bool Robot::init(const char* port) {
    fd_ = open(port, O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
        perror(port);
        return false;
    }
    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        perror("tcgetattr");
        close(fd_);
        fd_ = -1;
        return false;
    }
    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd_, TCSANOW, &tty);

    running_ = true;
    thread_ = std::thread(&Robot::heartbeat, this);
    return true;
}
// Move in any direction. Angle is clockwise from straight ahead:
// 0 = forward, 45 = forward-right, 90 = strafe right, 180 = backward, 270 = strafe left.
void Robot::moveAngle(float degrees) {
    float rad = degrees * 3.14159265f / 180.0f;
    set(SPEED * cosf(rad), SPEED * sinf(rad), 0);
}

void Robot::send() {
    if (fd_ >= 0 && write(fd_, command_.data(), command_.size()) < 0)
        perror("serial write");
}

// The board stops if it hears nothing for 0.5 s, so repeat the command.
void Robot::heartbeat() {
    while (running_) {
        {
            std::lock_guard<std::mutex> guard(lock_);
            if (std::chrono::steady_clock::now() - setAt_ > MAX_MOVE)
                command_ = "0 0 0\n";
            send();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void Robot::set(float vx, float vy, float w) {
    char text[48];
    snprintf(text, sizeof(text), "%.2f %.2f %.2f\n", vx, vy, w);
    std::lock_guard<std::mutex> guard(lock_);
    command_ = text;
    setAt_ = std::chrono::steady_clock::now();
    send();
}

void Robot::forward()     { set(SPEED, 0, 0); }
void Robot::backward()    { set(-SPEED, 0, 0); }
void Robot::strafeRight() { set(0, SPEED, 0); }
void Robot::strafeLeft()  { set(0, -SPEED, 0); }
void Robot::rotateRight() { set(0, 0, SPEED); }
void Robot::rotateLeft()  { set(0, 0, -SPEED); }
void Robot::stop()        { set(0, 0, 0); }
void Robot::forwardRight()  { set(SPEED, SPEED, 0); }
void Robot::forwardLeft()   { set(SPEED, -SPEED, 0); }
void Robot::backRight() { set(-SPEED, SPEED, 0); }
void Robot::backLeft()  { set(-SPEED, -SPEED, 0); }
void Robot::shutDown() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) {
        stop();
        close(fd_);
        fd_ = -1;
    }
}
