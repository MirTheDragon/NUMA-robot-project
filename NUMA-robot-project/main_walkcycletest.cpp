#include "face_renderer.hpp"
#include "gamepad.hpp"
#include "PathPlanner.hpp"
#include "Dancer.hpp"
#include <functional>
#include <vector>
#include <string>
#include <SDL2/SDL.h>
#include <iostream>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <csignal>
#include <cstdlib>

PathPlanner* pathPlanner = nullptr;
Dancer dancer;
std::vector<WalkCycle*> walkCycles;
size_t currentWalkCycleIndex = 0;

std::queue<GamepadEvent> gamepadEventQueue;
std::mutex eventQueueMutex;
std::condition_variable eventQueueCV;

extern GamepadController pad;
extern GamepadState sharedState;
GamepadController pad;
GamepadState      sharedState;
std::mutex stateMutex;
std::vector<ComboEvent> comboDefs = {
    {"X", {"Left"}, "X+Left"},
    {"X", {"Up"}, "X+Up"},
    {"X", {"Right"}, "X+Right"},
    {"X", {"Down"}, "X+Down"},
    {"Y", {"Up"}, "Y+Up"},
    {"Y", {"Down"}, "Y+Down"},
    {"Y", {"Left"}, "Y+Left"},
    {"Y", {"Right"}, "Y+Right"},
    {"B", {"Up"}, "B+Up"},
    {"B", {"Down"}, "B+Down"},
    {"B", {"Left"}, "B+Left"},
    {"B", {"Right"}, "B+Right"}
};

// Dances on the gamepad: hold B (circle) and tap an arrow
const std::vector<std::pair<std::string, Dance>> danceButtons = {
    {"B+Up", Dance::Headbang},
    {"B+Down", Dance::Corkscrew},
    {"B+Left", Dance::Wave},
    {"B+Right", Dance::TippyTaps}
};

// The same with a double tap on the arrow
const std::vector<std::pair<std::string, Dance>> doubleTapDances = {
    {"B+Up", Dance::Bop},
    {"B+Left", Dance::CrabRave}
};

// Face animations on a double tap: hold X. One tap on such an arrow waits for a second one first
const std::vector<std::pair<std::string, std::function<void()>>> doubleTapFaces = {
    {"X+Up", [] { playEmote(Emote::Joint); }},
    {"X+Down", playFlashWords}
};

// s a dance or face button waits when its arrow could still become a double tap. Just longer than DOUBLE_TAP_MS
constexpr float kDoubleTapWait = 0.45f;

std::atomic<bool> running(true);
std::atomic<bool> redEyes(false);  // red eyes chosen on the gamepad

std::mutex ikTimingMutex;
uint64_t ikDurationUs = 0;

std::mutex mainTimingMutex;
uint64_t mainLoopDurationUs = 0;
uint64_t pathPlannerDurationUs = 0;

bool showBootPrompt(SDL_Joystick*& joystick) {
    // — 1) Joystick for raw events. The window is the one the face uses —
    if (SDL_InitSubSystem(SDL_INIT_JOYSTICK) != 0) {
        std::cerr << "SDL joystick init failed: " << SDL_GetError() << "\n";
        return false;
    }

    // — 2) Eyes closed, instructions above them —
    if (!closeEyes({"Press A to boot NUMA hexapod", "Press B to exit"})) return false;

    // — 3) Setup gamepad combo definitions & state —
    std::vector<ComboEvent> comboDefs = {
        {"X", {"Left"},  "X+Left"},
        {"Y", {"Up"},    "Y+Up"},
        {"Y", {"Down"},  "Y+Down"},
        {"Y", {"Left"},  "Y+Left"},
        {"Y", {"Right"}, "Y+Right"}
    };
    bool padReady = false;

    // — 4) Main prompt loop —
    bool boot = false, done = false;
    while (!done) {
        // 4a) Attempt to initialize your GamepadController
        if (!padReady) {
            if (pad.initialize(comboDefs)) {
                padReady = true;
                std::cout << "Gamepad connected!\n";
            }
        }
        // 4b) Open SDL joystick for raw events (optional)
        if (padReady && SDL_NumJoysticks() > 0 && !joystick) {
            joystick = SDL_JoystickOpen(0);
        }

        // 4c) Poll SDL events
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) {
                boot = false;
                done = true;
            }
            if (e.type == SDL_KEYDOWN) {
                if (e.key.keysym.sym == SDLK_b) {
                    boot = false; done = true;
                }
                if (e.key.keysym.sym == SDLK_a && padReady) {
                    boot = true; done = true;
                }
            }
            if (e.type == SDL_JOYBUTTONDOWN && padReady) {
                // adjust these indices for your controller
                if (e.jbutton.button == 0) { // A
                    boot = true; done = true;
                }
                if (e.jbutton.button == 1) { // B, the circle position
                    boot = false; done = true;
                }
            }
        }

        // 4d) Poll your GamepadController for combo events
        pad.update(sharedState);
        auto evs = pad.pollEvents();
        for (auto& ev : evs) {
            if (ev.type == "click" && ev.name == "B") {
                boot = false; done = true;
            }
            if (ev.type == "click" && ev.name == "A" && padReady) {
                boot = true;  done = true;
            }
        }

        // 4e) Draw the closed eyes and the prompt
        updateAndDrawEyes();

        SDL_Delay(50);
    }

    // — 5) Cleanup. The window stays open for the face, so the screen never goes black in between —
    joystick = nullptr;
    SDL_QuitSubSystem(SDL_INIT_JOYSTICK);

    return boot;
}


// The gamepad is ignored for this long after the robot starts, so nothing pressed while booting moves it.
constexpr auto kBootInputLock = std::chrono::milliseconds(1000);

void gamepadPollingThread() {
    const auto unlockTime = std::chrono::steady_clock::now() + kBootInputLock;
    GamepadState padState;  // read into this first, so the walk never waits for the pad or sees half an update

    while (running) {
        // Still booting: read the pad to stay up to date, but throw the input away
        if (std::chrono::steady_clock::now() < unlockTime) {
            GamepadState ignored;
            pad.update(ignored);
            pad.pollEvents();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        const bool wasConnected = pad.isConnected();
        pad.update(padState);
        auto events = pad.pollEvents();

        {
            std::lock_guard<std::mutex> lock(stateMutex);
            sharedState.leftStick  = padState.leftStick;
            sharedState.rightStick = padState.rightStick;
            sharedState.triggers   = padState.triggers;
            if (wasConnected && !pad.isConnected()) {
                sharedState = GamepadState{};  // let go of the locks too
                dancer.stop();
            }
        }

        {
            std::lock_guard<std::mutex> lock(eventQueueMutex);
            for (auto& ev : events) {
                gamepadEventQueue.push(ev);
            }
        }
        eventQueueCV.notify_one();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

// Degrees the screen looks up and down from straight ahead. The Face_Tilt servo turns 180 degrees over
// the 120 in its config, so it is asked for two thirds.
constexpr float kFaceTiltDeg        = 30.0f;
constexpr float kFaceTiltServoScale = 120.0f / 180.0f;

// Degrees the body turns and tilts along with a look at full stick, standing and walking alike.
// Where the legs cannot reach that far, the steps get shorter and the body stops at their limit.
constexpr float kBodyTwistDeg = 30.0f;
constexpr float kBodyTiltDeg  = 30.0f;

// Point the body along with the look stick. The body eases to the new pose at its own limited speed
// (maxHeadingVelocityDegPerSec and maxTiltVelocityDegPerSec), so starting or stopping gives no jolt.
// In a sprint only the head turns: the legs need all their reach for the steps.
void updateBodyLook(RobotController& robot, const Joystick& lookJoy, bool sprinting) {
    const float share = sprinting ? 0.0f : 1.0f;
    robot.Body.targetHeadingDeg = -lookJoy.x_raw * kBodyTwistDeg * share;
    robot.Body.targetTiltAzimuthDeg = 90.0f;
    robot.Body.targetTiltPolarDeg   = -lookJoy.y_raw * kBodyTiltDeg * share;
}

// Two taps on the height buttons within this are a double tap
constexpr auto kHeightDoubleTap = std::chrono::milliseconds(500);

// One tap on a height button: the body goes one step up or down. Exactly two quick taps go to the preset
// height, if that lies in the direction of the taps. More quick taps are plain steps again, so tapping
// fast never turns the body around. Returns whether it went to the preset.
bool changeHeight(RobotBody& body, float step, float presetHeight) {
    static int taps = 0;              // quick taps in a row in the same direction
    static float lastStep = 0.0f;
    static float startHeight = 0.0f;  // target height before the first of them
    static std::chrono::steady_clock::time_point lastTap;

    const auto now = std::chrono::steady_clock::now();
    if (step != lastStep || now - lastTap > kHeightDoubleTap) {
        taps = 0;
        startHeight = body.targetPosition.z;
        // Going down starts from where the body is when it could not go as high as asked
        if (step < 0.0f && body.heightLimited) startHeight = std::min(startHeight, body.position.z);
    }
    ++taps;
    lastStep = step;
    lastTap = now;

    const bool toPreset = taps == 2 && (presetHeight - startHeight) * step > 0.0f;
    const float height = toPreset ? presetHeight : startHeight + taps * step;
    body.targetPosition.z = std::clamp(height, body.minHeight, body.maxHeight);
    return toPreset;
}

void ikThread(RobotController& robot) {
    const int ikLoopHz = 120;
    const auto ikLoopInterval = std::chrono::milliseconds(1000 / ikLoopHz);  // whole ms: 8 ms, so 125 Hz.
    // The walk counts 8 ms per round. If the servo bus makes a round take longer, the robot walks slower

    while (running) {
        auto start = std::chrono::steady_clock::now();

        // ——— LOOK (right stick) ———
        Joystick lookJoy;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (sharedState.lookLocked) {
                lookJoy = sharedState.lockedRightStick;
            } else {
                lookJoy = sharedState.rightStick;
            }
        }

        // Set face pan to ±70 servo degrees scaled by right stick X, about ±60° on the robot
        robot.Face.pan.value = robot.Face.pan.restDeg - lookJoy.x_raw * 70.0f;
        // Set face tilt scaled by right stick Y (invert Y if natural)
        robot.Face.tilt.value = robot.Face.tilt.restDeg + lookJoy.y_raw * kFaceTiltDeg * kFaceTiltServoScale;

        // ——— MOVEMENT (left stick) ———
        Joystick moveJoy;
        {
            std::lock_guard<std::mutex> lock(stateMutex);
            if (sharedState.movementLocked) {
                moveJoy = sharedState.lockedLeftStick;
            } else {
                moveJoy = sharedState.leftStick;
            }
        }
        
        Vec2 joystickCopy{ moveJoy.x, moveJoy.y };
        
        if (joystickCopy.length() < 0.05f)
            joystickCopy = {0.f, 0.f};


        // -- Steering of movement (Differential LT and RT) --
        float lt, rt;
        {
            std::lock_guard<std::mutex> lk(stateMutex);
            lt = sharedState.triggers.left;  // assume 0…1
            rt = sharedState.triggers.right;  // assume 0…1
        }
        // differential: LT=1, RT=0 → +1 turn left; LT=0, RT=1 → -1 turn right
        float turnInput = lt - rt;
        // clamp in case
        turnInput = std::max(-1.0f, std::min(1.0f, turnInput));
        // A trigger that does not rest exactly at zero must not start a turn
        if (std::abs(turnInput) < 0.05f) turnInput = 0.0f;

        // A dance ends when a stick is moved. The sticks work again once the robot stands as before
        const bool sticksUsed = joystickCopy.length() > 0.01f || std::abs(turnInput) > 0.01f;
        if (sticksUsed) dancer.makeWayForWalk();
        if (dancer.isStandingStill()) {
            joystickCopy = {0.f, 0.f};
            turnInput = 0.0f;
        }

        // Body orientation: joins in with the look, except in a sprint
        const bool walking = joystickCopy.length() > 0.01f || std::abs(turnInput) > 0.01f;
        updateBodyLook(robot, lookJoy, walking && pathPlanner->sprintRequested);

        // Time PathPlanner update + IK update combined
        auto pathStart = std::chrono::steady_clock::now();

        pathPlanner->update(joystickCopy, turnInput, ikLoopInterval.count() / 1000.0f);
        dancer.update(robot, pathPlanner->isStanding() && !sticksUsed, ikLoopInterval.count() / 1000.0f);
        // pathPlanner->printDebugStatus(); // Debug print for foot status
        // Squint at high speed, except with the red eyes
        setEyeMode(redEyes ? EyeMode::Red : pathPlanner->isFasterThanWalk() ? EyeMode::Sprint : EyeMode::Normal);

        robot.updateKinematicsAndApply();


        auto pathEnd = std::chrono::steady_clock::now();
        uint64_t durationUs = std::chrono::duration_cast<std::chrono::microseconds>(pathEnd - pathStart).count();

        {
            std::lock_guard<std::mutex> lock(ikTimingMutex);
            ikDurationUs = durationUs;
        }

        // Sleep to maintain loop rate
        std::this_thread::sleep_until(start + ikLoopInterval);
    }
}

int main() {
    std::cout << "Starting robot controller..." << std::endl;

    const int mainLoopHz = 30;
    const auto mainLoopInterval = std::chrono::milliseconds(1000 / mainLoopHz);

    std::cout << "GamepadController created." << std::endl;

    if (!pad.initialize(comboDefs)) {
        std::cerr << "Warning: Gamepad not detected!\n";
    } else {
        std::cout << "Gamepad initialized successfully.\n";
    }

    if (!initGraphics()) return 1;

    SDL_Joystick* joystick = nullptr;
    bool boot = showBootPrompt(joystick);


    if (!boot) {
        std::cout << "User exited before boot.\n";
        shutdownGraphics();
        return 0;
    }
    // At this point you have a window‐based prompt, user pressed A,
    // and the window stays open with the eyes still closed.
    
    {   // 1) Drain raw SDL events
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            // discard
        }
    }

    // 2) Purge GamepadController’s queued clicks
    pad.update(sharedState);
    pad.pollEvents();  // drop them on the floor
    sharedState = GamepadState{};  // forget the sticks and buttons of the boot prompt

    // 3) Empty your main queue of any boot‐phase events
    {
        std::lock_guard<std::mutex> lk(eventQueueMutex);
        while (!gamepadEventQueue.empty()) {
            gamepadEventQueue.pop();
        }
    }
    
    // The last number is the top speed as a fraction of the robot's top speed: 1, 1/2 and 1/5
    static WalkCycle walkCycle3Set({ {0, 2, 4}, {1, 3, 5} }, 2.0f, 1.0f, 1.0f, 1.0f);
    static WalkCycle walkCycle2Set({ {0, 3}, {1, 4}, {2, 5} }, 3.f, 1.0f, 0.5f, 0.5f);
    // The legs lift in this order, so that the next one is never beside the last one
    static WalkCycle walkCycle1Set({ {0}, {2}, {5}, {3}, {1}, {4} }, 6.f, 1.0f, 0.2f, 0.2f);

    walkCycles = { &walkCycle3Set, &walkCycle2Set, &walkCycle1Set };

    RobotController robot(6);
    if (robot.initialize() != 0) {
        std::cerr << "Failed to initialize robot controller." << std::endl;
        return 1;
    }

    robot.Face.lightBrightness = 0.2f;

    // Start with the belly on the floor. From there the body rises to the crouch
    robot.Body.position = { 0.f, 0.f, robot.Body.minHeight};
    pathPlanner = new PathPlanner(robot);
    pathPlanner->currentWalkCycle_ = walkCycles[0];
    currentWalkCycleIndex = 0;

    SDL_Event e;
    openEyes();  // the face wakes up while the body rises

    std::thread padThread(gamepadPollingThread);
    std::thread ikWorkerThread(ikThread, std::ref(robot));

    // What one tap on X + an arrow does to the face
    auto pressFaceButton = [&](const std::string& buttons) {
        if (buttons == "X+Up") {
            redEyes = !redEyes;
            std::cout << "[Eyes] " << (redEyes ? "Red\n" : "Blue\n");
        }
        if (buttons == "X+Right") { playEmote(Emote::Happy); dancer.stopHeadbob(); }
        if (buttons == "X+Down")  { playEmote(Emote::Sad);   dancer.stopHeadbob(); }
    };
    std::string waitingFace;  // tapped once, could still become a double tap
    std::chrono::steady_clock::time_point waitingFaceSince;

    while (running) {
        auto loopStart = std::chrono::steady_clock::now();

        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
            else if (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE) running = false;
        }

        {
            std::lock_guard<std::mutex> lock(eventQueueMutex);
            while (!gamepadEventQueue.empty()) {
                const auto& ev = gamepadEventQueue.front();

                // Stop on X Click: let go of the locked walk, and put the feet back to zero
                if (ev.type == "click" && ev.name == "X"){
                    std::lock_guard<std::mutex> lk(stateMutex);
                    sharedState.movementLocked = false;
                    pathPlanner->requestReturnToZero(true);
                    dancer.stop();
                }

                // Combo X + Left Walkcycle mode cycler
                if (ev.type == "combo" && ev.name == "X+Left") {
                    currentWalkCycleIndex = (currentWalkCycleIndex + 1) % walkCycles.size();
                    pathPlanner->requestWalkCycleSwitch(walkCycles[currentWalkCycleIndex]);
                    std::cout << "Switched to walk cycle index: " << currentWalkCycleIndex << std::endl;
                }

                // Toggle light on/off with Y click
                if (ev.type == "click" && ev.name == "Y") {
                    if (robot.Face.lightMode == LightMode::Off) {
                        robot.Face.lightMode = LightMode::Steady;
                        std::cout << "[Light] Turned ON (Steady mode)\n";
                    } else {
                        robot.Face.lightMode = LightMode::Off;
                        std::cout << "[Light] Turned OFF\n";
                    }
                }

                // Combo: Y + Up → increase brightness
                if (ev.type == "combo" && ev.name == "Y+Up") {
                    robot.Face.lightBrightness += 0.2f;
                    if (robot.Face.lightBrightness > 1.0f) robot.Face.lightBrightness = 0.0f;
                    std::cout << "[Light] Brightness increased to "
                            << static_cast<int>(robot.Face.lightBrightness * 100) << "%\n";
                }

                // Combo: Y + Down → decrease brightness
                if (ev.type == "combo" && ev.name == "Y+Down") {
                    robot.Face.lightBrightness -= 0.2f;
                    if (robot.Face.lightBrightness < 0.0f) robot.Face.lightBrightness = 1.0f;
                    std::cout << "[Light] Brightness decreased to "
                            << static_cast<int>(robot.Face.lightBrightness * 100) << "%\n";
                }

                // Combo: Y + Left → toggle strobe
                if (ev.type == "combo" && ev.name == "Y+Left") {
                    if (robot.Face.lightMode == LightMode::Steady) {
                        robot.Face.lightMode = LightMode::Strobe;
                        std::cout << "[Light] Switched to STROBE mode\n";
                    } else if (robot.Face.lightMode == LightMode::Strobe) {
                        robot.Face.lightMode = LightMode::Steady;
                        std::cout << "[Light] Switched to STEADY mode\n";
                    }
                }

                // Combo: Y + Right → reset
                if (ev.type == "combo" && ev.name == "Y+Right") {
                    robot.Face.lightBrightness = 0.0f;
                    robot.Face.lightMode = LightMode::Steady;
                    std::cout << "[Light] Reset brightness to 0%, mode to STEADY\n";
                }

                // ── Dances ──
                if (ev.type == "combo") {
                    bool hasDouble = false;
                    for (const auto& [buttons, dance] : doubleTapDances) hasDouble |= ev.name == buttons;
                    for (const auto& [buttons, dance] : danceButtons) {
                        if (ev.name == buttons) dancer.play(dance, hasDouble ? kDoubleTapWait : 0.f);
                    }
                }
                if (ev.type == "double") {
                    for (const auto& [buttons, dance] : doubleTapDances) if (ev.name == buttons) dancer.play(dance);
                }

                // Tap B alone: headbob on or off, also in a walk
                if (ev.type == "click" && ev.name == "B") dancer.toggleHeadbob();

                // Arrow key clicks handle stance opperations
                if (ev.type == "combo" && ev.name == "A+Up") {
                    // Body one step higher. Double tap → default standing height
                    if (changeHeight(robot.Body, robot.Body.heightStep, robot.Body.standingHeight)) dancer.stopHeadbob();
                }

                if (ev.type == "combo" && ev.name == "A+Down") {
                    // Body one step lower. Double tap → the crouch the robot boots in
                    if (changeHeight(robot.Body, -robot.Body.heightStep, robot.Body.originStartingHeight)) {
                        pathPlanner->stanceAdjustment = 0.0f;
                        dancer.stopHeadbob();
                    }
                }

                if (ev.type == "combo" && ev.name == "A+Right") {
                    // Feet 4 cm further out
                    pathPlanner->adjustStance(4.0f);
                }

                if (ev.type == "combo" && ev.name == "A+Left") {
                    // Feet 4 cm closer in
                    pathPlanner->adjustStance(-4.0f);
                }

                // ── Movement lock toggle ──
                if (ev.type == "click" && ev.name == "LB") {
                    std::lock_guard<std::mutex> lk(stateMutex);
                    sharedState.movementLocked = !sharedState.movementLocked;
                    if (sharedState.movementLocked) {
                        // snapshot the current left stick
                        sharedState.lockedLeftStick = sharedState.leftStick;
                        std::cout << "[Lock] Movement locked at ("
                                << sharedState.lockedLeftStick.x << ", "
                                << sharedState.lockedLeftStick.y << ")\n";
                    } else {
                        std::cout << "[Lock] Movement unlocked\n";
                    }
                }

                // ── Face: X + arrows. The arrow cancels the click of X, so this never stops the robot ──
                if (ev.type == "combo") {
                    if (ev.name != waitingFace) pressFaceButton(waitingFace);  // another arrow: do not wait any longer
                    waitingFace.clear();
                    bool hasDouble = false;
                    for (const auto& [buttons, play] : doubleTapFaces) hasDouble |= ev.name == buttons;
                    if (hasDouble) {
                        waitingFace = ev.name;
                        waitingFaceSince = std::chrono::steady_clock::now();
                    }
                    else pressFaceButton(ev.name);
                }
                if (ev.type == "double") {
                    for (const auto& [buttons, play] : doubleTapFaces) {
                        if (ev.name != buttons) continue;
                        waitingFace.clear();
                        play();
                    }
                }

                // ── Look lock toggle ──
                if (ev.type == "click" && ev.name == "RB") {
                    std::lock_guard<std::mutex> lk(stateMutex);
                    sharedState.lookLocked = !sharedState.lookLocked;
                    if (sharedState.lookLocked) {
                        // snapshot the current right stick
                        sharedState.lockedRightStick = sharedState.rightStick;
                        std::cout << "[Lock] Look locked at ("
                                << sharedState.lockedRightStick.x_raw << ", "
                                << sharedState.lockedRightStick.y_raw << ")\n";
                    } else {
                        std::cout << "[Lock] Look unlocked\n";
                    }
                }
                

                gamepadEventQueue.pop();
            }
        }


        // No second tap came: do what one tap on this arrow does
        if (!waitingFace.empty() && std::chrono::steady_clock::now() - waitingFaceSince > std::chrono::duration<float>(kDoubleTapWait)) {
            pressFaceButton(waitingFace);
            waitingFace.clear();
        }

        // Drawing at ~30 Hz
        auto now = std::chrono::steady_clock::now();
        auto drawStart = now;
        updateAndDrawEyes();
        auto drawEnd = std::chrono::steady_clock::now();
        auto drawDurationUs = std::chrono::duration_cast<std::chrono::microseconds>(drawEnd - drawStart).count();

        //std::cout << "Drawing time (us): " << drawDurationUs << std::endl;

        auto loopEnd = std::chrono::steady_clock::now();
        uint64_t loopDurationUs = std::chrono::duration_cast<std::chrono::microseconds>(loopEnd - loopStart).count();

        {
            std::lock_guard<std::mutex> lock(mainTimingMutex);
            mainLoopDurationUs = loopDurationUs;
        }

        {
            std::lock_guard<std::mutex> lock(mainTimingMutex);
            std::lock_guard<std::mutex> lock2(ikTimingMutex);
            //std::cout << "Timing (us): PathPlanner=" << pathPlannerDurationUs
            //          << " IK=" << ikDurationUs
            //          << " MainLoop=" << mainLoopDurationUs << std::endl;
        }

        std::this_thread::sleep_until(loopStart + mainLoopInterval);
    }

    running = false;

    eventQueueCV.notify_all();

    padThread.join();
    ikWorkerThread.join();

    std::cout << "Shutting down robot controller." << std::endl;
    shutdownGraphics();
    std::cout << "Graphics shutdown complete." << std::endl;

    SDL_Quit();
    std::cout << "SDL cleanup complete." << std::endl;

    delete pathPlanner;
    return 0;
}
