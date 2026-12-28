
#include "gamepad.hpp"
#include <libevdev/libevdev.h>
#include <thread>
#include <chrono>
#include <vector>
#include <map>
#include <unordered_map>
#include <fcntl.h>
#include <unistd.h>
#include <linux/joystick.h>
#include <cmath>
#include <dirent.h>
#include <cstring>
#include <iostream>
#include <algorithm>

static constexpr float EPSILON = 0.01f;             
static constexpr int DEBOUNCE_MS = 50;              // Button debounce ms
static constexpr int DOUBLE_TAP_MS = 400;           // Two taps of a button or combo within this are a double tap
static constexpr float JOYSTICK_DEADZONE = 0.02f;   // 2% deadzone


GamepadController::GamepadController() {
    fd = -1;
    scanDevices();
}

GamepadController::~GamepadController() {
    if (fd != -1) {
        close(fd);
    }
}

bool GamepadController::isConnected() const {
    return fd != -1;
}

bool contains_case_insensitive(const std::string& haystack, const std::string& needle) {
    std::string haystack_lower = haystack;
    std::string needle_lower = needle;
    std::transform(haystack_lower.begin(), haystack_lower.end(), haystack_lower.begin(), ::tolower);
    std::transform(needle_lower.begin(), needle_lower.end(), needle_lower.begin(), ::tolower);
    return haystack_lower.find(needle_lower) != std::string::npos;
}

void GamepadController::scanDevices() {
    DIR* dir = opendir("/dev/input");
    if (!dir) return;

    struct dirent* ent;
    while ((ent = readdir(dir)) != nullptr) {
        if (strncmp(ent->d_name, "event", 5) == 0) {
            std::string path = "/dev/input/" + std::string(ent->d_name);
            int fd_test = open(path.c_str(), O_RDONLY | O_NONBLOCK);
            if (fd_test < 0) continue;

            struct libevdev *dev = nullptr;
            int rc = libevdev_new_from_fd(fd_test, &dev);
            if (rc < 0) {
                close(fd_test);
                continue;
            }

            const char* dev_name = libevdev_get_name(dev);
            if (dev_name) {
                std::string name_str(dev_name);

                if (contains_case_insensitive(name_str, "mouse") ||
                    contains_case_insensitive(name_str, "keyboard")) {
                    libevdev_free(dev);
                    close(fd_test);
                    continue;
                }

                if (contains_case_insensitive(name_str, "8BitDo")) {
                    fd = fd_test;
                    devicePath = path;
                    libevdev_free(dev);
                    std::cout << "Using gamepad device: " << devicePath << std::endl;
                    break;
                }
            }

            libevdev_free(dev);
            close(fd_test);
        }
    }
    closedir(dir);

    buttonMap[304] = "A";
    buttonMap[305] = "B";
    buttonMap[307] = "X";
    buttonMap[308] = "Y";
    buttonMap[310] = "LB";
    buttonMap[311] = "RB";
    buttonMap[314] = "Minus";
    buttonMap[315] = "Plus";
    buttonMap[316] = "Star";
    buttonMap[317] = "L3";
    buttonMap[318] = "R3";
    buttonMap[9991] = "L4";
    buttonMap[9992] = "R4";
}

bool GamepadController::initialize(const std::vector<ComboEvent>& combos) {
    scanDevices();
    if (fd == -1) {
        std::cerr << "No compatible gamepad found.";
        return false;
    }

    std::cout << "Opened device: " << devicePath << std::endl;

    for (const auto& combo : combos) {
        addCombo(combo.holdButton, combo.sequence, combo.name);
    }

    /*
    std::cout << "Press any button to continue...";
    input_event ev;

    while (true) {
        ssize_t n = read(fd, &ev, sizeof(ev));
        if (n == sizeof(ev)) {
            if (ev.type == EV_KEY && ev.value == 1) {
                break;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    */

    return true;
}

void GamepadController::update(GamepadState &state) {
    static auto lastReconnectAttempt = std::chrono::steady_clock::now();

    if (fd == -1) {
        auto now = std::chrono::steady_clock::now();
        if (now - lastReconnectAttempt > std::chrono::milliseconds(500)) {
            lastReconnectAttempt = now;
            scanDevices();
            if (fd != -1) {
                std::cout << "✅ Controller reconnected: " << devicePath << std::endl;
            }
        }
        return;
    }

    input_event ev;
    ssize_t readSize;

    while ((readSize = read(fd, &ev, sizeof(ev))) > 0) {
        if (ev.type == EV_KEY) {
            auto it = buttonMap.find(ev.code);
            if (it != buttonMap.end()) {
                // Remember the newest value, so a change that comes too soon after the last one
                // is applied later instead of being lost.
                rawButtonStates[it->second] = ev.value != 0;
                applyButton(it->second, ev.value != 0);
            }
        } else {
            handleEvent(ev);  // ABS events (D-pad, joystick, triggers)
        }
    }

    if (readSize < 0 && (errno == ENODEV || errno == EIO)) {
        std::cerr << "⚠️ Controller disconnected.";
        close(fd);
        fd = -1;
        forgetInput(state);
        return;
    }

    // Apply changes that were held back by the debounce time
    for (const auto& [name, down] : rawButtonStates) applyButton(name, down);
    updateDpad();

    updateJoysticks();
    //detectCombos();  // This uses recentInputs, no timing limit

    // Populate GamepadState
    state.buttonEvents.clear();
    for (const auto& [name, val] : buttonStates) {
        if (val == 1) state.buttonEvents[name] = ButtonEvent::Pressed;
        else if (val == 0) state.buttonEvents[name] = ButtonEvent::Released;
    }
    state.leftStick = leftStick;
    state.rightStick = rightStick;
    state.triggers = triggers;
    state.sprintHeld = buttonStates["B"];
}


// Let go of every stick, button and lock. Without a gamepad the robot would otherwise keep walking on
// the last input, also after a reconnect, because the pad only reports changes.
void GamepadController::forgetInput(GamepadState& state) {
    std::fill(std::begin(absState), std::end(absState), 0);
    buttonStates.clear();
    rawButtonStates.clear();
    pendingEvents.clear();
    leftStick = rightStick = Joystick{};
    triggers = Triggers{};
    state = GamepadState{};
}

// Update one button, unless its last change was less than DEBOUNCE_MS ago.
// Called again on every update, so a held back change goes through as soon as it may.
void GamepadController::applyButton(const std::string& name, bool down) {
    static std::unordered_map<std::string, std::chrono::steady_clock::time_point> lastEventTimes;
    const auto now = std::chrono::steady_clock::now();
    auto& lastTime = lastEventTimes[name];

    if (down == buttonStates[name] || (now - lastTime) < std::chrono::milliseconds(DEBOUNCE_MS)) return;
    buttonStates[name] = down;
    lastTime = now;

    if (down) {
        // Pressed twice quickly: a double tap. Counted from press to press, so a long hold is never the first tap
        const bool isDouble = now - pressStartTime[name] < std::chrono::milliseconds(DOUBLE_TAP_MS);
        if (isDouble) pendingEvents.push_back({"double", name});
        pressStartTime[name] = isDouble ? std::chrono::steady_clock::time_point{} : now;  // a third tap starts anew
        invalidClick[name] = false;

        // Invalidate other clicks in progress
        for (auto& [other, held] : buttonStates) {
            if (other != name && held) {
                invalidClick[name] = true;
                invalidClick[other] = true;
            }
        }

        // Queue normal press event
        pendingEvents.push_back({"button", name, "pressed"});
        recentInputs.push_back(name);
        if (recentInputs.size() > 10) recentInputs.erase(recentInputs.begin());
    } else {
        if (!invalidClick[name]) pendingEvents.push_back({"click", name});

        // Combo detection: was any other button held at this moment?
        for (const auto& [other, held] : buttonStates) {
            if (other != name && held) pendingEvents.push_back({"combo", other + "+" + name});
        }
    }
}

// Bring the arrow pad buttons in line with the pad's two hat axes.
void GamepadController::updateDpad() {
    static std::unordered_map<std::string, std::chrono::steady_clock::time_point> lastEventTimes;
    const auto now = std::chrono::steady_clock::now();

    auto follow = [&](const std::string& name, bool down) {
        if (down) simulateButton(name, now, lastEventTimes);
        else simulateRelease(name, now, lastEventTimes);
    };
    follow("Left",  absState[ABS_HAT0X] < 0);
    follow("Right", absState[ABS_HAT0X] > 0);
    follow("Up",    absState[ABS_HAT0Y] < 0);
    follow("Down",  absState[ABS_HAT0Y] > 0);
}

void GamepadController::printJoystickAndTriggerChanges() {
    // Calculate magnitude and angle for left stick
    leftStick.magnitude = std::sqrt(leftStick.x * leftStick.x + leftStick.y * leftStick.y);
    leftStick.angle = std::atan2(leftStick.y, leftStick.x);

    // Same for right stick
    rightStick.magnitude = std::sqrt(rightStick.x * rightStick.x + rightStick.y * rightStick.y);
    rightStick.angle = std::atan2(rightStick.y, rightStick.x);

    // Only print if there are meaningful changes (to avoid spam)
    bool leftChanged =
        std::fabs(leftStick.x - prevLeftStick.x) > 0.01f ||
        std::fabs(leftStick.y - prevLeftStick.y) > 0.01f;
    bool rightChanged =
        std::fabs(rightStick.x - prevRightStick.x) > 0.01f ||
        std::fabs(rightStick.y - prevRightStick.y) > 0.01f;
    bool triggersChanged =
        std::fabs(triggers.left - prevTriggers.left) > 0.01f ||
        std::fabs(triggers.right - prevTriggers.right) > 0.01f;

    if (leftChanged || rightChanged || triggersChanged) {
        printf("\n-- Joystick & Trigger State --\n");

        printf("Left Stick  - X: %+ .6f | Y: %+ .6f | Mag: %.6f | Angle: %.2f°\n",
            leftStick.x, leftStick.y, leftStick.magnitude, leftStick.angle * (180.0f / M_PI));

        printf("Right Stick - X: %+ .6f | Y: %+ .6f | Mag: %.6f | Angle: %.2f°\n",
            rightStick.x, rightStick.y, rightStick.magnitude, rightStick.angle * (180.0f / M_PI));

        printf("Triggers    - LT: %.3f | RT: %.3f\n",
            triggers.left, triggers.right);

        printf("-------------------------------\n");
    }

    // Update previous state
    prevLeftStick = leftStick;
    prevRightStick = rightStick;
    prevTriggers = triggers;
}


std::vector<GamepadEvent> GamepadController::pollEvents() {
    auto events = pendingEvents;
    pendingEvents.clear();
    return events;
}

void GamepadController::addCombo(const std::string& hold, const std::vector<std::string>& sequence, const std::string& name) {
    activeCombos[name] = {hold};
    activeCombos[name].insert(activeCombos[name].end(), sequence.begin(), sequence.end());
}

void GamepadController::detectCombosAndClicks() {
    std::unordered_map<std::string, bool> pressed;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> pressTime;

    for (const auto& ev : eventHistory) {
        if (ev.type == "pressed") {
            pressed[ev.name] = true;
            pressTime[ev.name] = ev.time;
        } else if (ev.type == "released" && pressed[ev.name]) {
            // Look for "clean" click: no other button between press/release
            bool clean = true;
            for (const auto& between : eventHistory) {
                if (between.time > pressTime[ev.name] && between.time < ev.time &&
                    between.name != ev.name) {
                    clean = false;
                    break;
                }
            }

            if (clean) {
                pendingEvents.push_back({"click", ev.name});
                // Also check for combos: is someone else held down now?
                for (const auto& [btn, state] : buttonStates) {
                    if (state == 1 && btn != ev.name) {
                        pendingEvents.push_back({"combo", btn + "+" + ev.name});
                    }
                }
            }

            pressed[ev.name] = false;
        }
    }

    eventHistory.clear();  // Clear after processing
}


void GamepadController::simulateButton(const std::string& name,
    const std::chrono::steady_clock::time_point& now,
    std::unordered_map<std::string, std::chrono::steady_clock::time_point>& lastEventTimes)
{
    if (buttonStates[name] != 1 && (now - lastEventTimes[name]) >= std::chrono::milliseconds(DEBOUNCE_MS)) {
        buttonStates[name] = 1;
        lastEventTimes[name] = now;

        // Simulate press
        pendingEvents.push_back({"button", name, "pressed"});

        // Add to recent input buffer
        recentInputs.push_back(name);
        if (recentInputs.size() > 10) recentInputs.erase(recentInputs.begin());

        // Mark this as a potential clean click start (assume clean unless interrupted)
        pressStartTime[name] = now;
        invalidClick[name] = false;

        // Invalidate any other concurrent presses
        for (auto& [other, state] : buttonStates) {
            if (other != name && state == 1) {
                invalidClick[name] = true;
                invalidClick[other] = true;
            }
        }
    }
}



void GamepadController::simulateRelease(const std::string& name,
    const std::chrono::steady_clock::time_point& now,
    std::unordered_map<std::string, std::chrono::steady_clock::time_point>& lastEventTimes)
{
    if (buttonStates[name] == 1 && (now - lastEventTimes[name]) >= std::chrono::milliseconds(DEBOUNCE_MS)) {
        buttonStates[name] = 0;
        lastEventTimes[name] = now;
        pendingEvents.push_back({"button", name, "released"});

        // Simple click logic — assumes D-pad clicks are clean
        pendingEvents.push_back({"click", name});

        // Detect combos with other currently held buttons
        for (const auto& [other, held] : buttonStates) {
            if (other != name && held == 1) {
                std::string comboName = other + "+" + name;
                pendingEvents.push_back({"combo", comboName});

                // Tapped twice quickly: a double tap follows the second combo event
                auto& lastTap = lastComboTime[comboName];
                const bool isDouble = now - lastTap < std::chrono::milliseconds(DOUBLE_TAP_MS);
                if (isDouble) pendingEvents.push_back({"double", comboName});
                lastTap = isDouble ? std::chrono::steady_clock::time_point{} : now;
            }
        }
    }
}



void GamepadController::handleEvent(const input_event& ev) {
    if (ev.type == EV_ABS && ev.code < ABS_CNT) {
        absState[ev.code] = ev.value;
        if (ev.code == ABS_HAT0X || ev.code == ABS_HAT0Y) updateDpad();
    }

    if (ev.type == EV_ABS) {
        switch (ev.code) {
            case 0: leftStick.x_raw = ev.value / 32767.0f; break;
            case 1: leftStick.y_raw = ev.value / 32767.0f; break;
            case 2: triggers.left = ev.value / 255.0f; break;
            case 3: rightStick.x_raw = ev.value / 32767.0f; break;
            case 4: rightStick.y_raw = ev.value / 32767.0f; break;
            case 5: triggers.right = ev.value / 255.0f; break;
        }
    }
}

void GamepadController::updateJoysticks() {
    auto normalizeAxis = [](int16_t value) -> float {
        return static_cast<float>(value) / 32768.0f;
    };

    // Normalize and store raw stick input
    leftStick.x_raw = normalizeAxis(absState[ABS_X]);
    leftStick.y_raw = -normalizeAxis(absState[ABS_Y]);     // ← invert Y
    rightStick.x_raw = normalizeAxis(absState[ABS_RX]);
    rightStick.y_raw = -normalizeAxis(absState[ABS_RY]);     // ← invert Y

    // Convert square to circular mapping
    squareToCircle(leftStick.x_raw, leftStick.y_raw, leftStick.x, leftStick.y);
    squareToCircle(rightStick.x_raw, rightStick.y_raw, rightStick.x, rightStick.y);

    // Calculate magnitude
    leftStick.magnitude = std::sqrt(leftStick.x * leftStick.x + leftStick.y * leftStick.y);
    rightStick.magnitude = std::sqrt(rightStick.x * rightStick.x + rightStick.y * rightStick.y);

    // Apply deadzone by zeroing out small values
    if (leftStick.magnitude < JOYSTICK_DEADZONE) {
        leftStick.x = leftStick.y = leftStick.magnitude = 0.0f;
    }

    if (rightStick.magnitude < JOYSTICK_DEADZONE) {
        rightStick.x = rightStick.y = rightStick.magnitude = 0.0f;
    }

    // Calculate angles (if needed)
    leftStick.angle = (leftStick.magnitude > 0.0f) ? std::atan2(leftStick.y, leftStick.x) : 0.0f;
    rightStick.angle = (rightStick.magnitude > 0.0f) ? std::atan2(rightStick.y, rightStick.x) : 0.0f;
}


void GamepadController::squareToCircle(float x_in, float y_in, float &x_out, float &y_out) {
    float x = std::max(-1.0f, std::min(1.0f, x_in));
    float y = std::max(-1.0f, std::min(1.0f, y_in));

    x_out = x * std::sqrt(1.0f - (y * y) / 2.0f);
    y_out = y * std::sqrt(1.0f - (x * x) / 2.0f);
}
