#pragma once
#include <vector>
#include <array>
#include "ThreePointLeg.hpp"
#include <algorithm>
#include "chrono"


enum class LightMode {
    Off,
    Steady,
    Strobe
};

struct FaceServo {
    float value = 0.f;
    float minDeg;
    float maxDeg;
    float restDeg;
    float retractDeg;
    bool isRetracted = false;

    float getClampedPosition() const {
        return isRetracted ? retractDeg : std::clamp(value, minDeg, maxDeg);
    }

    void resetToRest() {
        value = restDeg;
        isRetracted = false;
    }

    void retract() {
        isRetracted = true;
    }
};

struct FaceState {
    FaceServo pan = { 0.f, -70.f, 70.f, 0.f, 0.f };
    FaceServo tilt = { 40.f, 10.f, 70.f, 40.f, -70.f };

    LightMode lightMode = LightMode::Off;
    float lightBrightness = 1.0f;   // base brightness (0–1)
    float strobePWM = 1.0f;         // modulation for strobe "on" state (0–1)

    // internal state
    bool strobeLightOn = false;
    std::chrono::steady_clock::time_point lastToggle = std::chrono::steady_clock::now();

    bool isRetracted() const {
        return tilt.isRetracted;  // defines retract state for face and light logic
    }

    bool lightShouldBeOn() const {
        return isRetracted() && lightMode != LightMode::Off && lightBrightness > 0.f;
    }

    // Final computed output brightness (0–1)
    float getLightOutput() const {
        if (!lightShouldBeOn()) return 0.0f;

        switch (lightMode) {
            case LightMode::Steady:
                return lightBrightness;
            case LightMode::Strobe:
                return strobeLightOn ? (lightBrightness * strobePWM) : 0.0f;
            default:
                return 0.0f;
        }
    }

    void updateStrobeState() {
        if (lightMode != LightMode::Strobe || !isRetracted()) return;

        const int strobeRateHz = 10;
        const float strobeDuty = 0.30f;  // share of each flash period the light is on
        const float periodMs = 1000.0f / strobeRateHz;
        const float intervalMs = periodMs * (strobeLightOn ? strobeDuty : 1.0f - strobeDuty);

        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastToggle).count();

        if (elapsed > intervalMs) {
            strobeLightOn = !strobeLightOn;
            lastToggle = now;
        }
    }

};


// What a dance adds to the way the robot stands, for one tick. See Dancer
struct DancePose {
    Vec3 shift;                 // cm the body moves
    float headingDeg = 0.f;     // turn to the left
    Vec3 dipDeg;                // degrees the body leans: x to the right, y to the front. z is not used
    float headPanDeg = 0.f;     // servo degrees, + is to the left. The head turns about a third of it
    float headTiltDeg = 0.f;    // servo degrees, + is up
    std::array<Vec3, 6> feet{}; // cm each foot moves from where it stands
};


class RobotBody {
public:
            
    // Hardcoded collision geometry parameters, all in cm now
    float originStartingHeight = 12.2f;      // 12.2 cm above ground (was 0.122 m)
    float standingHeight = 27.0f;            // default standing height, chosen on the robot
    float minHeight = 9.2f;                  // lowest the buttons go: the belly rests on the floor, as at the start
    float maxHeight = 45.0f;                 // highest the buttons go. The body stops where the legs are stretched, about 38 cm
    float heightStep = 5.0f;                 // cm per tap on the height buttons
    float bodyBottomFromOrigin = -11.6f;     // bottom plate is 11.6 cm below origin (was -0.116 m)
    float bottomPlateRadius = 14.6f;         // 14.6 cm radius bottom plate (was 0.146 m)
    float legPlaneFromOrigin = -6.74f;     // 6.74 cm from origin to hip plane (was 0.0674 m)


    Vec3 position = {0.f, 0.f, originStartingHeight};
    Vec3 targetPosition = {0.f, 0.f, originStartingHeight};
    
    // cm the body stands at least, whatever the target height. A sprint raises the body with it
    float raisedHeight = 0.f;
    float walkingHeight = 12.2f;             // the legs cannot lift their feet when the body is lower than this

    // cm the body stands at most, whatever the target height. Steps need legs that are not stretched yet
    float loweredHeight = maxHeight;
    float maxWalkingHeight = 30.0f;
    bool heightLimited = false;              // the body cannot go as high as asked right now

    // Heading (yaw)
    float headingDeg = 0.f;
    float targetHeadingDeg = 0.f;

    // Tilt
    float tiltAzimuthDeg = 0.f;
    float tiltPolarDeg = 0.f;
    float targetTiltAzimuthDeg = 0.f;
    float targetTiltPolarDeg   = 0.f;

    // cm above the body's origin of the point it tilts around. When the front tips up, the body then
    // also moves forward, so the back legs do not have to fold and carry more than the others.
    float tiltPivotHeight = 10.0f;

    // Limits
    float maxPositionVelocityCmPerSec = 5.0f;
    float maxHeadingVelocityDegPerSec = 30.f;
    float maxTiltVelocityDegPerSec = 30.f;

    // Timing
    float maxUpdateTime = 0.05f;             // s of movement at most in one update
    std::chrono::steady_clock::time_point lastUpdate = std::chrono::steady_clock::now();


    Vec3 worldToBodyCoords(const Vec3& worldPos) const;
    Vec3 worldToLegPlaneCoords(const Vec3& footWorld) const;
    void updateSmoothedPose();
    void addDancePose(const DancePose& dance);

    RobotBody() = default;
};
