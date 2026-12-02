//main.cpp


#include <iostream>
#include <string>
#include <algorithm>
#include <ctime>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <chrono>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"
#include <unistd.h>
#include <vosk_api.h>
#include <pulse/simple.h>
#include <pulse/error.h>
#include <espeak-ng/speak_lib.h>

#include "robot.h"

using namespace std;
//Lidar parameters
const float MAX_RANGE = 3.0f; 
const float MIN_VALID = 0.05f;
const float ROBOT_RADIUS = 0.15f;
const float SAFETY_MARGIN = 0.10f;
const float FREE_DIST = 0.60f;
const float STOP_DIST = 0.30f;
const float SLOW_DIST = 0.90f;
const float MAX_PERCENT = 25.0f;
const float TURN_GAIN = 0.6f;
const int LOOP_MS = 100;
const int SCAN_STALE_MS = 400;

struct Scan {
    std::array<float, 360> r{};
};


// Safety: the robot stops by itself after this many seconds of movement.
// Set to 0 to disable.
static const int MOVE_TIMEOUT_SEC = 5;

// ---------------- Text-to-speech ----------------
void speak(const string& message) {
    cout << "Assistant: " << message << endl;

    espeak_Synth(
        message.c_str(),
        message.size() + 1,
        0,
        POS_CHARACTER,
        0,
        espeakCHARS_UTF8,
        nullptr,
        nullptr
    );

    espeak_Synchronize();
}

// ---------------- Extract text from Vosk JSON ----------------
string getRecognizedText(const string& result) {
    size_t start = result.find("\"text\"");
    if (start == string::npos) return "";

    start = result.find(':', start);
    if (start == string::npos) return "";

    start = result.find('"', start);
    if (start == string::npos) return "";

    size_t end = result.find('"', start + 1);
    if (end == string::npos) return "";

    return result.substr(start + 1, end - start - 1);
}

// ---------------- Time and date ----------------
string getTime() {
    time_t now = time(nullptr);
    char buffer[100];
    strftime(buffer, sizeof(buffer), "%I:%M %p", localtime(&now));
    return string(buffer);
}

string getDate() {
    time_t now = time(nullptr);
    char buffer[100];
    strftime(buffer, sizeof(buffer), "%A, %B %d, %Y", localtime(&now));
    return string(buffer);
}

// ---------------- Helper: does the text contain this phrase? ----------------
bool has(const string& text, const string& phrase) {
    return text.find(phrase) != string::npos;
}

// ---------------- Voice commands ----------------
// Returns false when the program should quit.
// 'moving' is true while the robot is driving (used by the auto-stop timer).
bool processCommand(string command, Robot& robot, bool& moving) {
    transform(command.begin(), command.end(), command.begin(),
              [](unsigned char c) { return static_cast<char>(tolower(c)); });

    cout << "You said: " << command << endl;

    // ----- Safety commands first -----
    if (has(command, "stop")) {
        robot.stop();
        moving = false;
        speak("Stopped.");
    }
    else if (has(command, "shut down") || has(command, "shutdown") ||
             has(command, "goodbye") || has(command, "exit")) {
        robot.stop();
        moving = false;
        speak("Goodbye! Shutting down.");
        return false;
    }

    // ----- Movement -----
    else if (has(command, "strafe right") || has(command, "slide right")) {
        speak("Strafing right.");
        robot.strafeRight();
        moving = true;
    }
    else if (has(command, "strafe left") || has(command, "slide left")) {
        speak("Strafing left.");
        robot.strafeLeft();
        moving = true;
    }
    else if (has(command, "rotate right") || has(command, "turn right")) {
        speak("Rotating right.");
        robot.rotateRight();
        moving = true;
    }
    else if (has(command, "rotate left") || has(command, "turn left")) {
        speak("Rotating left.");
        robot.rotateLeft();
        moving =#include "robot.h"
#include <cstdio>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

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

void Robot::shutDown() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) {
        stop();
        close(fd_);
        fd_ = -1;
    }
}
 true;
    }
    else if (has(command, "forward") || has(command, "ahead")) {
        speak("Moving forward.");
        robot.forward();
        moving = true;
    }
    else if (has(command, "back")) {
        speak("Moving backward.");
        robot.backward();
        moving = true;
    }

    // ----- General assistant commands -----
    else if (has(command, "hello") || command == "hi" || command.find("hi ") == 0) {
        speak("Hello! How can I help you?");
    }
    else if (has(command, "time")) {
        speak("The time is " + getTime());
    }
    else if (has(command, "date") || has(command, "today")) {
        speak("Today is " + getDate());
    }
    else if (has(command, "how are you")) {
        speak("I am doing great. Thank you for asking!");
    }
    else if (has(command, "your name")) {
        speak("I am your Raspberry Pi voice assistant.");
    }
    else if (has(command, "open terminal")) {
        speak("Opening terminal.");
        system("lxterminal >/dev/null 2>&1 &");
    }
    else if (has(command, "help")) {
        speak("You can say forward, back, strafe left, strafe right, "
              "rotate left, rotate right, stop, time, date, or goodbye.");
    }
    else {
        speak("Sorry, I did not understand that command.");
    }

    return true;
}

int main() {
    cout << "Starting Raspberry Pi Voice Assistant..." << endl;

    vosk_set_log_level(-1);

    const char* modelPath =
        "/home/rayat/voice-assistant/models/vosk-model-small-en-us-0.15";

    // ----- Vosk model and recognizer -----
    VoskModel* model = vosk_model_new(modelPath);
    if (!model) {
        cerr << "ERROR: Could not load Vosk model." << endl;
        return 1;
    }

    VoskRecognizer* recognizer = vosk_recognizer_new(model, 16000.0);
    if (!recognizer) {
        cerr << "ERROR: Could not create recognizer." << endl;
        vosk_model_free(model);
        return 1;
    }

    // ----- Microphone -----
    pa_sample_spec sampleSpec;
    sampleSpec.format = PA_SAMPLE_S16LE;
    sampleSpec.rate = 16000;
    sampleSpec.channels = 1;

    int error = 0;

    pa_simple* microphone = pa_simple_new(
        nullptr, "VoiceAssistant", PA_STREAM_RECORD, nullptr,
        "Microphone", &sampleSpec, nullptr, nullptr, &error
    );

    if (!microphone) {
        cerr << "Microphone error: " << pa_strerror(error) << endl;
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return 1;
    }

    // ----- Speech output -----
    if (espeak_Initialize(AUDIO_OUTPUT_PLAYBACK, 0, nullptr, 0) <= 0) {
        cerr << "ERROR: Could not initialize eSpeak NG." << endl;
        pa_simple_free(microphone);
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return 1;
    }

    // ----- Robot (motors) -----
    Robot robot;
    if (!robot.init()) {
        cerr << "ERROR: Could not initialise GPIO." << endl;
        espeak_Terminate();
        pa_simple_free(microphone);
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);
        return 1;
    }

    speak("Hello! Your robot is ready.");
    cout << "Listening. Speak into your microphone." << endl;

    int16_t audioBuffer[4000];
    bool running = true;
    bool moving = false;
    auto moveStart = chrono::steady_clock::now();

    // ----- Main listening loop -----
    while (running) {

        if (pa_simple_read(microphone, audioBuffer, sizeof(audioBuffer), &error) < 0) {
            cerr << "Microphone read error: " << pa_strerror(error) << endl;
            break;   // cleanup below stops the motors
        }

        // Auto-stop safety timer
        if (moving && MOVE_TIMEOUT_SEC > 0) {
            auto elapsed = chrono::duration_cast<chrono::seconds>(
                chrono::steady_clock::now() - moveStart).count();
            if (elapsed >= MOVE_TIMEOUT_SEC) {
                robot.stop();
                moving = false;
                cout << "Auto-stop: movement timeout." << endl;
            }
        }

        int accepted = vosk_recognizer_accept_waveform(
            recognizer,
            reinterpret_cast<const char*>(audioBuffer),
            sizeof(audioBuffer)
        );

        if (accepted) {
            const char* result = vosk_recognizer_result(recognizer);
            string recognized = getRecognizedText(result ? result : "");

            if (!recognized.empty()) {
                running = processCommand(recognized, robot, moving);
                if (moving) {
                    moveStart = chrono::steady_clock::now();  // restart timer
                }
                pa_simple_flush(microphone, &error);          // drop audio of our own voice
                vosk_recognizer_reset(recognizer);            // clear leftover state
            }
        }
    }

    // ----- Cleanup (motors first) -----
    robot.shutDown();
    pa_simple_free(microphone);
    vosk_recognizer_free(recognizer);
    vosk_model_free(model);
    espeak_Terminate();

    cout << "Voice assistant closed." << endl;
    return 0;
}
