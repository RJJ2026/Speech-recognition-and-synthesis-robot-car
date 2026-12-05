//robot.h

#ifndef ROBOT_H   //indefined (robot_h hasnt been defined)
#define ROBOT_H   
// prevents headers from being included multiple times (header guards)
#include <atomic> //allows multiple threads to access and modify variables
#include <chrono> //for measuring time and creating durations
#include <mutex> //prevents multiple threads from accessing same shared data
#include <string>
#include <thread>

// Drives the MOTION 2350 Pro over USB serial.
class Robot {
public: //surface for real world
    ~Robot();
    bool init(const char* port = "/dev/ttyACM0"); // init opens serial port 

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
    void heartbeat(); //background thread function
// lock released
    int fd_ = -1; //file descriptor
    std::string command_ = "0 0 0\n";
    std::chrono::steady_clock::time_point setAt_; //last set command
    std::mutex lock_; //mutex protecting data from 2 threads, protects commands and setAt
    std::atomic<bool> running_{false}; //flag telling background thread to keep running
    std::thread thread_; //core background thread
};

#endif // ROBOT_H
