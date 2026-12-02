#include "test.robot.h"

#include <cstdio>
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cmath>

#include <chrono>
#include <mutex>
#include <thread>
#include <string>

static const float SPEED = 0.4f;

// If the main program stops issuing motion commands, stop the robot
// after this amount of time.
static const auto MAX_MOVE = std::chrono::milliseconds(250);

Robot::~Robot() {
    shutDown();
}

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

    // Raw mode: no line editing, echo, or signal-character processing.
    cfmakeraw(&tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    // 8 data bits, no parity, 1 stop bit, no hardware flow control.
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_cflag |= CLOCAL | CREAD;

    // Nonblocking read settings. These matter if you later read
    // feedback from the robot controller.
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        perror("tcsetattr");
        close(fd_);
        fd_ = -1;
        return false;
    }

    running_ = true;
    thread_ = std::thread(&Robot::heartbeat, this);

    return true;
}

// Move in any direction.
// Angle is clockwise from straight ahead:
// 0 = forward, 45 = forward-right, 90 = strafe right,
// 180 = backward, 270 = strafe left.
void Robot::moveAngle(float degrees) {
    float rad = degrees * 3.14159265f / 180.0f;
    set(SPEED * cosf(rad), SPEED * sinf(rad), 0);
}

void Robot::send() {
    if (fd_ < 0)
        return;

    size_t sent = 0;

    // write() may transmit only part of the command, so keep writing
    // until the full command has been sent.
    while (sent < command_.size()) {
        ssize_t n = write(
            fd_,
            command_.data() + sent,
            command_.size() - sent
        );

        if (n < 0) {
            if (errno == EINTR)
                continue;

            perror("serial write");
            break;
        }

        sent += static_cast<size_t>(n);
    }
}

// The board stops if it hears nothing for 0.5 s, so repeat the command.
void Robot::heartbeat() {
    while (running_) {
        {
            std::lock_guard<std::mutex> guard(lock_);

            if (std::chrono::steady_clock::now() - setAt_ > MAX_MOVE) {
                command_ = "0 0 0\n";
            }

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

void Robot::forward() {
    set(SPEED, 0, 0);
}

void Robot::backward() {
    set(-SPEED, 0, 0);
}

void Robot::strafeRight() {
    set(0, SPEED, 0);
}

void Robot::strafeLeft() {
    set(0, -SPEED, 0);
}

void Robot::rotateRight() {
    set(0, 0, SPEED);
}

void Robot::rotateLeft() {
    set(0, 0, -SPEED);
}

void Robot::stop() {
    set(0, 0, 0);
}

void Robot::forwardRight() {
    set(SPEED, SPEED, 0);
}

void Robot::forwardLeft() {
    set(SPEED, -SPEED, 0);
}

void Robot::backRight() {
    set(-SPEED, SPEED, 0);
}

void Robot::backLeft() {
    set(-SPEED, -SPEED, 0);
}

void Robot::shutDown() {
    {
        std::lock_guard<std::mutex> guard(lock_);
        running_ = false;
    }

    if (thread_.joinable()) {
        thread_.join();
    }

    if (fd_ >= 0) {
        stop();
        tcdrain(fd_);
        close(fd_);
        fd_ = -1;
    }
}
