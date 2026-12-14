
#include <iostream>
#include <string>
#include <algorithm>
#include <ctime>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <csignal>
#include <chrono>
#include <iomanip>
#include <thread>
#include <mutex>
#include <atomic>
#include <cmath>
#include <vosk_api.h>
#include <pulse/simple.h>
#include <pulse/error.h>
#include <espeak-ng/speak_lib.h>
#include <cmath>
#include <signal.h>
#include <atomic>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"
#include "robot.h"
#include "imu.h"

using namespace std;
using namespace sl;
// ---------------- LiDAR settings ----------------

// Set to true when autonomous obstacle avoidance is enabled.
static atomic<bool> autonomousMode(false);

// The RPLIDAR C1 uses 460800 baud.
static const int LIDAR_BAUDRATE = 460800;

// Robot stops and turns if an obstacle is closer than this.
static const float SAFE_DISTANCE_METRES = 0.5f;

// The forward area is -30 degrees to +30 degrees.
static const float FORWARD_MIN_ANGLE = -30.0f;
static const float FORWARD_MAX_ANGLE = 30.0f;

// Global LiDAR objects.
static IChannel* lidarChannel = nullptr;
static ILidarDriver* lidar = nullptr;
// =====================================================
// IMU SHARED DATA
// =====================================================

struct IMUData {
    float accelX = 0.0f;
    float accelY = 0.0f;
    float accelZ = 0.0f;

    float gyroX = 0.0f;
    float gyroY = 0.0f;
    float gyroZ = 0.0f;

    float magX = 0.0f;
    float magY = 0.0f;
    float magZ = 0.0f;

    bool magReady = false;
    bool valid = false;
};

static IMUData imuData;
static mutex imuMutex;
static atomic<bool> imuThreadRunning{false};
// =====================================================
// IMU BACKGROUND SAMPLING
// =====================================================

void imuSamplingLoop(IMU& imu) {

    using clock = chrono::steady_clock;

    const auto interval = chrono::milliseconds(10);

    auto nextSample = clock::now();

    while (imuThreadRunning.load()) {

        if (imu.read()) {

            lock_guard<mutex> lock(imuMutex);

            imuData.accelX = imu.accelX;
            imuData.accelY = imu.accelY;
            imuData.accelZ = imu.accelZ;

            imuData.gyroX = imu.gyroX;
            imuData.gyroY = imu.gyroY;
            imuData.gyroZ = imu.gyroZ;

            imuData.magX = imu.magX;
            imuData.magY = imu.magY;
            imuData.magZ = imu.magZ;

            imuData.magReady = imu.magReady;
            imuData.valid = true;
        }

        nextSample += interval;
        this_thread::sleep_until(nextSample);

        // Recover if sampling falls behind.
        if (clock::now() > nextSample + interval) {
            nextSample = clock::now();
        }
    }
}
// =====================================================
// SAFETY SETTINGS
// =====================================================

// Robot automatically stops after 5 seconds of movement.
static const int MOVE_TIMEOUT_SEC = 5;

// Handle Ctrl+C safely.
static volatile sig_atomic_t g_quit = 0;

void onSignal(int signalNumber) {
    (void)signalNumber;
    g_quit = 1;
}

// =====================================================
// TEXT TO SPEECH
// =====================================================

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
// ---------------- LiDAR setup ----------------

bool initLidar(const char* port)
{
    auto channelResult = createSerialPortChannel(port, LIDAR_BAUDRATE);

    if (!channelResult) {
        cerr << "ERROR: Could not open LiDAR port: " << port << endl;
        return false;
    }

    lidarChannel = *channelResult;

    auto driverResult = createLidarDriver();

    if (!driverResult) {
        cerr << "ERROR: Could not create LiDAR driver." << endl;
        return false;
    }

    lidar = *driverResult;

    if (!SL_IS_OK(lidar->connect(lidarChannel))) {
        cerr << "ERROR: Could not connect to RPLIDAR C1." << endl;
        return false;
    }

    lidar->setMotorSpeed();
    lidar->startScan(0, 1);

    cout << "LiDAR connected and scanning." << endl;

    return true;
    
}
// ---------------- Check if forward path is clear ----------------

bool isForwardClear()
{
    if (!lidar) {
        return false;
    }

    sl_lidar_response_measurement_node_hq_t points[8192];
    size_t numberOfPoints = 8192;

    if (!SL_IS_OK(lidar->grabScanDataHq(points, numberOfPoints))) {
        cout << "WARNING: Could not read LiDAR scan." << endl;
        return false;
    }

    float closestObstacle = 999999.0f;

    for (size_t i = 0; i < numberOfPoints; i++) {
        // Convert the SDK's raw angle into degrees.
        float angle =
            (points[i].angle_z_q14 * 90.0f) / 16384.0f;

        // Convert the SDK's raw distance into metres.
        float distanceMetres =
            (points[i].dist_mm_q2 / 4.0f) / 1000.0f;

        // Ignore invalid readings.
        if (distanceMetres <= 0) {
            continue;
        }

        // Convert angle into the range -180 to +180.
        while (angle > 180.0f) {
            angle -= 360.0f;
        }

        while (angle < -180.0f) {
            angle += 360.0f;
        }

        // Only look at obstacles in front of the robot.
        if (angle >= FORWARD_MIN_ANGLE && angle <= FORWARD_MAX_ANGLE) {
            if (distanceMetres < closestObstacle) {
                closestObstacle = distanceMetres;
            }
        }
    }

    // If no valid obstacle was found, assume the path is clear.
    if (closestObstacle == 999999.0f) {
        return true;
    }

    cout << "Closest obstacle ahead: "
         << closestObstacle
         << " metres"
         << endl;

    // If an obstacle is too close, the path is not clear.
    return closestObstacle >= SAFE_DISTANCE_METRES;
}
// ---------------- LiDAR cleanup ----------------

void shutDownLidar()
{
    if (lidar) {
        lidar->stop();
        lidar->setMotorSpeed(0);
        lidar->disconnect();

        delete lidar;
        lidar = nullptr;
    }

    if (lidarChannel) {
        delete lidarChannel;
        lidarChannel = nullptr;
    }
}
// ---------------- Autonomous obstacle avoidance ----------------

void runAutonomousMode(Robot& robot)
{
    speak("Autonomous mode enabled.");

    while (autonomousMode) {
        bool forwardClear = isForwardClear();

        if (forwardClear) {
            cout << "Forward path clear. Moving forward." << endl;

            robot.forward();
        }
        else {
            cout << "Obstacle ahead. Stopping and rotating left." << endl;

            robot.stop();
            robot.rotateLeft();
        }

        // Check LiDAR about 10 times per second.
        this_thread::sleep_for(chrono::milliseconds(100));
    }

    robot.stop();
    speak("Autonomous mode disabled.");
}
// =====================================================
// EXTRACT RECOGNIZED TEXT FROM VOSK
// =====================================================

string getRecognizedText(const string& result) {

    size_t start = result.find("\"text\"");

    if (start == string::npos)
        return "";

    start = result.find(':', start);

    if (start == string::npos)
        return "";

    start = result.find('"', start);

    if (start == string::npos)
        return "";

    size_t end = result.find('"', start + 1);

    if (end == string::npos)
        return "";

    return result.substr(start + 1, end - start - 1);
}

// =====================================================
// TIME AND DATE
// =====================================================

string getTime() {

    time_t now = time(nullptr);

    char buffer[100];

    strftime(
        buffer,
        sizeof(buffer),
        "%I:%M %p",
        localtime(&now)
    );

    return string(buffer);
}

string getDate() {

    time_t now = time(nullptr);

    char buffer[100];

    strftime(
        buffer,
        sizeof(buffer),
        "%A, %B %d, %Y",
        localtime(&now)
    );

    return string(buffer);
}

// =====================================================
// TEXT MATCHING
// =====================================================

bool has(const string& text, const string& phrase) {

    return text.find(phrase) != string::npos;
}

// =====================================================
// VOICE COMMAND PROCESSING
// =====================================================

bool processCommand(
    string command,
    Robot& robot,
    bool& moving,
    chrono::steady_clock::time_point& moveStart
) {

    transform(
        command.begin(),
        command.end(),
        command.begin(),
        [](unsigned char c) {
            return static_cast<char>(tolower(c));
        }
    );

    cout << "DEBUG - Recognized command: ["
         << command << "]" << endl;

    // Start or restart movement timer.
    auto go = [&]() {

        moving = true;

        moveStart = chrono::steady_clock::now();
    };

    // -------------------------------------------------
    // SAFETY COMMANDS
    // -------------------------------------------------

    if (has(command, "stop")) {

        robot.stop();

        moving = false;

        speak("Stopped.");
    }

    else if (
        has(command, "shut down") ||
        has(command, "shutdown") ||
        has(command, "goodbye") ||
        has(command, "exit")
    ) {

        robot.stop();

        moving = false;

        speak("Goodbye! Shutting down.");

        return false;
    }

    // -------------------------------------------------
    // DIAGONAL MOVEMENT
    // -------------------------------------------------

    else if (
        (has(command, "forward") || has(command, "ahead")) &&
        has(command, "right")
    ) {

        speak("Moving forward right.");

        robot.forwardRight();

        go();
    }

    else if (
        (has(command, "forward") || has(command, "ahead")) &&
        has(command, "left")
    ) {

        speak("Moving forward left.");

        robot.forwardLeft();

        go();
    }

    else if (
        has(command, "back") &&
        has(command, "right")
    ) {

        speak("Moving backward right.");

        robot.backRight();

        go();
    }

    else if (
        has(command, "back") &&
        has(command, "left")
    ) {

        speak("Moving backward left.");

        robot.backLeft();

        go();
    }

    // -------------------------------------------------
    // STRAFING
    // -------------------------------------------------

    else if (
        has(command, "strafe right") ||
        has(command, "slide right")
    ) {

        speak("Strafing right.");

        robot.strafeRight();

        go();
    }

    else if (
        has(command, "strafe left") ||
        has(command, "slide left")
    ) {

        speak("Strafing left.");

        robot.strafeLeft();

        go();
    }

    // -------------------------------------------------
    // ROTATION
    // -------------------------------------------------

    else if (
        has(command, "rotate right") ||
        has(command, "turn right")
    ) {

        speak("Rotating right.");

        robot.rotateRight();

        go();
    }

    else if (
        has(command, "rotate left") ||
        has(command, "turn left")
    ) {

        speak("Rotating left.");

        robot.rotateLeft();

        go();
    }

    // -------------------------------------------------
    // FORWARD AND BACKWARD
    // -------------------------------------------------

    else if (
        has(command, "forward") ||
        has(command, "ahead")
    ) {

        speak("Moving forward.");

        robot.forward();

        go();
    }

    else if (has(command, "back")) {

        speak("Moving backward.");

        robot.backward();

        go();
    }

    // -------------------------------------------------
    // GENERAL ASSISTANT COMMANDS
    // -------------------------------------------------

    else if (
        has(command, "hello") ||
        command == "hi" ||
        command.find("hi ") == 0
    ) {

        speak("Hello! How can I help you?");
    }

    else if (has(command, "time")) {

        speak("The time is " + getTime());
    }

    else if (
        has(command, "date") ||
        has(command, "today")
    ) {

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

        speak(
            "You can say forward, back, forward left, "
            "forward right, strafe left, strafe right, "
            "rotate left, rotate right, stop, time, date, "
            "or goodbye."
        );
              
    }
       // ----- LiDAR autonomous mode -----
    else if (has(command, "auto mode") ||
             has(command, "autonomous mode") ||
             has(command, "follow path") ||
             has(command, "avoid obstacles")) {
        autonomousMode = true;
        speak("Autonomous mode enabled.");
    }
    else if (has(command, "manual mode") ||
             has(command, "stop auto") ||
             has(command, "stop autonomous")) {
        autonomousMode = false;
        robot.stop();
        speak("Autonomous mode disabled.");
    }

    else {

        speak("Sorry, I did not understand that command.");
    }

    return true;
}

// =====================================================
// MAIN PROGRAM
// =====================================================

int main() {

    cout << "Starting Raspberry Pi Voice Assistant..."
         << endl;

    signal(SIGINT, onSignal);
    signal(SIGTERM, onSignal);

    vosk_set_log_level(-1);

    // -------------------------------------------------
    // VOSK MODEL
    // -------------------------------------------------

    const char* modelPath =
        "/home/rayat/voice-assistant/models/vosk-model-small-en-us-0.15";

    VoskModel* model = vosk_model_new(modelPath);

    if (!model) {

        cerr << "ERROR: Could not load Vosk model."
             << endl;

        return 1;
    }

    VoskRecognizer* recognizer =
        vosk_recognizer_new(model, 16000.0);

    if (!recognizer) {

        cerr << "ERROR: Could not create recognizer."
             << endl;

        vosk_model_free(model);

        return 1;
    }
  // ----- LiDAR -----
    if (!initLidar("/dev/ttyUSB0")) {
        cerr << "ERROR: Could not initialise LiDAR." << endl;

       
        return 1;
    }
    // -------------------------------------------------
    // MICROPHONE
    // -------------------------------------------------

    pa_sample_spec sampleSpec;

    sampleSpec.format = PA_SAMPLE_S16LE;
    sampleSpec.rate = 16000;
    sampleSpec.channels = 1;

    int error = 0;

    pa_simple* microphone = pa_simple_new(
        nullptr,
        "VoiceAssistant",
        PA_STREAM_RECORD,
        nullptr,
        "Microphone",
        &sampleSpec,
        nullptr,
        nullptr,
        &error
    );

    if (!microphone) {

        cerr << "Microphone error: "
             << pa_strerror(error) << endl;

        vosk_recognizer_free(recognizer);
        vosk_model_free(model);

        return 1;
    }

    // -------------------------------------------------
    // TEXT TO SPEECH INITIALIZATION
    // -------------------------------------------------

    if (
        espeak_Initialize(
            AUDIO_OUTPUT_PLAYBACK,
            0,
            nullptr,
            0
        ) <= 0
    ) {

        cerr << "ERROR: Could not initialize eSpeak NG."
             << endl;

        pa_simple_free(microphone);
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);

        return 1;
    }

    // -------------------------------------------------
    // ROBOT INITIALIZATION
    // -------------------------------------------------

    Robot robot;

    if (!robot.init()) {

        cerr << "ERROR: Could not initialise GPIO."
             << endl;

        espeak_Terminate();
        pa_simple_free(microphone);
        vosk_recognizer_free(recognizer);
        vosk_model_free(model);

        return 1;
    }

    // -------------------------------------------------
    // IMU INITIALIZATION
    // -------------------------------------------------

    cout << "\nInitializing IMU..." << endl;

    IMU imu;

    bool imuOk = imu.init();

    if (imuOk) {

        cout << "IMU initialized successfully."
             << endl;

        cout << "ICM20600 and AK09918 ready."
             << endl;
    }

    else {

        cerr << "WARNING: IMU initialization failed."
             << endl;

        cerr << "Continuing without IMU."
             << endl;
    }
// -------------------------------------------------
// START IMU BACKGROUND THREAD
// -------------------------------------------------

thread imuThread;

if (imuOk) {

    imuThreadRunning.store(true);

    imuThread = thread(imuSamplingLoop, ref(imu));

    cout << "IMU sampling thread started (100 Hz)."
         << endl;
}
    // -------------------------------------------------
    // START ASSISTANT
    // -------------------------------------------------

    speak("Hello! Your robot is ready.");

    cout << "\nListening. Speak into your microphone."
         << endl;

    int16_t audioBuffer[4000];

    bool running = true;
    bool moving = false;

    auto moveStart = chrono::steady_clock::now();

    // IMU diagnostic output interval.
    auto lastIMUPrint = chrono::steady_clock::now();
auto lastEncoderPrint = chrono::steady_clock::now();

    // =================================================
    // MAIN LOOP
    // =================================================

    while (running && !g_quit) {
    // Run autonomous obstacle avoidance if enabled.
        if (autonomousMode) {
            runAutonomousMode(robot);
        }
        // ---------------------------------------------
        // READ MICROPHONE
        // ---------------------------------------------

        if (
            pa_simple_read(
                microphone,
                audioBuffer,
                sizeof(audioBuffer),
                &error
            ) < 0
        ) {

            cerr << "Microphone read error: "
                 << pa_strerror(error) << endl;

            break;
        }

        // ---------------------------------------------
// DISPLAY LATEST IMU DATA
// ---------------------------------------------

if (imuOk) {

    IMUData snapshot;

    {
        lock_guard<mutex> lock(imuMutex);
        snapshot = imuData;
    }

    auto now = chrono::steady_clock::now();

    if (
        snapshot.valid &&
        chrono::duration_cast<chrono::seconds>(
            now - lastIMUPrint
        ).count() >= 1
    ) {

        cout << fixed << setprecision(2);

        cout << "\n---------- IMU DATA ----------"
             << endl;

        cout << "Accelerometer: "
             << "X=" << snapshot.accelX
             << " Y=" << snapshot.accelY
             << " Z=" << snapshot.accelZ
             << endl;

        cout << "Gyroscope: "
             << "X=" << snapshot.gyroX
             << " Y=" << snapshot.gyroY
             << " Z=" << snapshot.gyroZ
             << endl;

        cout << "Magnetometer: "
             << "X=" << snapshot.magX
             << " Y=" << snapshot.magY
             << " Z=" << snapshot.magZ
             << endl;

        cout << "------------------------------"
             << endl;

        lastIMUPrint = now;
    }
}
// ---------------------------------------------
// DISPLAY WHEEL ENCODER COUNTS
// ---------------------------------------------

auto encoderNow = chrono::steady_clock::now();

if (
    chrono::duration_cast<chrono::seconds>(
        encoderNow - lastEncoderPrint
    ).count() >= 1
) {
    int32_t fl, fr, rl, rr;

    if (robot.readEncoders(fl, fr, rl, rr)) {

        cout << "\n---------- ENCODER DATA ----------"
             << endl;

        cout << "Front Left:  " << fl << endl;
        cout << "Front Right: " << fr << endl;
        cout << "Rear Left:   " << rl << endl;
        cout << "Rear Right:  " << rr << endl;

        cout << "----------------------------------"
             << endl;
    }
    else {
        cout << "Encoder reading failed or timed out."
             << endl;
    }

    lastEncoderPrint = encoderNow;
}
        // ---------------------------------------------
        // AUTOMATIC MOVEMENT STOP
        // ---------------------------------------------

        if (moving && MOVE_TIMEOUT_SEC > 0) {

            auto elapsed =
                chrono::duration_cast<chrono::seconds>(
                    chrono::steady_clock::now() - moveStart
                ).count();

            if (elapsed >= MOVE_TIMEOUT_SEC) {

                robot.stop();

                moving = false;

                cout << "Auto-stop: movement timeout."
                     << endl;
            }
        }

        // ---------------------------------------------
        // VOICE RECOGNITION
        // ---------------------------------------------

        int accepted = vosk_recognizer_accept_waveform(
            recognizer,
            reinterpret_cast<const char*>(audioBuffer),
            sizeof(audioBuffer)
        );

        if (accepted) {

            const char* result =
                vosk_recognizer_result(recognizer);

            string recognized =
                getRecognizedText(result ? result : "");

            if (!recognized.empty()) {

                running = processCommand(
                    recognized,
                    robot,
                    moving,
                    moveStart
                );

                // Discard recorded audio after speaking.
                pa_simple_flush(microphone, &error);

                // Reset recognizer.
                vosk_recognizer_reset(recognizer);
            }
        }
    }

    // =================================================
    // CLEANUP
    // =================================================

    cout << "\nShutting down..." << endl;

    // Always stop motors before exiting.
    // Stop IMU sampling thread safely.
imuThreadRunning.store(false);

if (imuThread.joinable()) {
    imuThread.join();
}
    robot.shutDown();

    pa_simple_free(microphone);

    vosk_recognizer_free(recognizer);

    vosk_model_free(model);

    espeak_Terminate();

    cout << "Voice assistant closed." << endl;

    return 0;
}


