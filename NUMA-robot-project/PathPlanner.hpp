#pragma once

#include <array>
#include <cmath>
#include "RobotController.hpp"

// Simple 2D vector for planar foot movement
struct Vec2 {
    float x = 0.f, y = 0.f;

    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}

    float length() const {
        return std::sqrt(x * x + y * y);
    }

    Vec2 normalized() const {
        float l = length();
        return l > 0 ? Vec2(x / l, y / l) : Vec2(0, 0);
    }

    Vec2 operator+(const Vec2& other) const {
        return Vec2(x + other.x, y + other.y);
    }

    Vec2 operator-(const Vec2& other) const {
        return Vec2(x - other.x, y - other.y);
    }

    Vec2 operator*(float s) const {
        return Vec2(x * s, y * s);
    }

    void operator+=(const Vec2& other) {
        x += other.x;
        y += other.y;
    }
};

// Rotates a Vec2 vector by angleDegrees CCW around origin (0,0)
inline Vec2 rotateZ(const Vec2& vec, float angleDegrees) {
    const float rad = angleDegrees * 3.14159265358979323846f / 180.f;
    float cosA = std::cos(rad);
    float sinA = std::sin(rad);

    float xNew = vec.x * cosA - vec.y * sinA;
    float yNew = vec.x * sinA + vec.y * cosA;

    return Vec2{xNew, yNew};
}

// A turn around the body's origin followed by a shift. The slow sine and cosine are worked out once,
// so moving all six feet costs hardly more than moving one.
struct PlaneMotion {
    float cosA, sinA;
    Vec2 shift;
    PlaneMotion(float angleDegrees, const Vec2& shiftCm)
        : cosA(std::cos(angleDegrees * float(M_PI) / 180.f)), sinA(std::sin(angleDegrees * float(M_PI) / 180.f)), shift(shiftCm) {}
    Vec2 apply(const Vec2& v) const { return Vec2{v.x * cosA - v.y * sinA, v.x * sinA + v.y * cosA} + shift; }
};

// Foot states simplified: either on ground or lifting (in air)
enum class FootState {
    Grounded,
    Lifted
};

class WalkCycle;  // Forward declaration before PathPlanner class definition


class PathPlanner {
    struct FootStatusInternal {
        FootState state = FootState::Grounded;
        Vec3 currentPosition;   // Current position in 3D (world coords)
        Vec3 desiredTarget;   // Desired target in 3D (world coords)
        Vec2 stepAreaCenter;     // Center of allowed step area circle
        Vec2 stepAreaVector;   // Vector from step area center to foot target
        Vec2 stepAreaTarget;     // Target position in 2D (XY plane)
        Vec2 landingTarget;      // Where a lifted foot is going to be put down (XY plane)
        float stepProgress = 0.f;   // Progress along step path [0..1]
        Vec2 planarVelocity;        // Current speed over the ground plane in cm/s, relative to the body
        bool clearOfGround = false; // True once a lifted foot has let go of its load and may swing
        float verticalSpeed = 0.f;  // Current lift (+) or lowering (-) speed in cm/s
        float airTime = 0.f;        // s since the foot was lifted
        Vec2 liftOffPosition;       // Where the foot left the ground, while sprinting (XY plane)
    };

public:
    static constexpr size_t kNumLegs = 6;  // fixed leg count
    
    // Pass robot controller reference in constructor
    PathPlanner(RobotController& robot);
    float stepAreaPlacementDistance = 32.f; // cm step center from robot body center, follows the height
    float stanceAdjustment = 0.f;           // cm added to it by hand, see adjustStance()
    float minStance = 28.f, maxStance = 40.f; // cm the feet may stand from the center: the legs reach no further

    // Feet further out (+) or closer in (-), by hand
    void adjustStance(float cm) { stanceAdjustment = std::clamp(stanceAdjustment + cm, -4.f, 8.f); }

    // Stance that suits a body height: 36 cm in the crouch, narrowing to 32 cm from 15.2 cm up
    static float stanceForHeight(float heightCm) {
        return std::clamp(36.f - (heightCm - 12.2f) * 4.f / 3.f, 32.f, 36.f);
    }
    bool returnToZeroRequested_ = false;
    bool comingDown_ = false;            // the walk waits for the body to come down to maxWalkingHeight
    float returnToZeroSpacingDistance = 1.0f;
    

    // Max robot speed in cm/s (grounded feet move this fast)
    // This is the top speed of 3 legs at a time; other walk cycles use a fraction, see WalkCycle::speedFraction_
    float maxRobotSpeedCmPerSec = 25.0f;
    float maxRobotSteeringDeltaDegperSec = 45; // reached with 3 legs at a time. With 2 or 1 the servos limit it to 25 or 8
    float RobotSpeedCmPerSec = 0.0f; // Current speed based on joystick input

    float stepHeight = 5.0f; // Default step height in cm, adjustable on the fly. On the robot 4 cm made the feet drag

    // Soft lift and landing, to spare the knees
    float maxVerticalSpeed = 50.0f;     // cm/s while the foot is well clear of the ground
    float verticalAcceleration = 500.0f; // cm/s^2 when a foot starts, slows or stops its vertical move
    float touchdownSpeed = 10.0f;        // cm/s while the foot takes on or gives up its load
    float clearHeight = 1.0f;           // cm a foot must be up before it swings. The hip suspension still
                                        // presses it to the ground below that, and it would brake the body
    float softZone = 0.3f;              // cm above the ground where touchdownSpeed applies, because the
                                        // loaded legs and frame give a few mm
    // A faster swing gives a higher top speed, but the hip and knee servos are already near their rated
    // speed here, and in the simulator the knee peaks at sudden stick moves rise quickly above it
    float maxSwingSpeed = 48.0f;        // cm/s a lifted foot may move forward, so the servos can keep up
    float minSwingSpeed = 25.0f;        // cm/s a lifted foot moves at least. Swinging in step with a slow walk
                                        // would leave the legs hanging in the air for seconds
    float maxAirTime = 1.5f;            // s after which a lifted group lands where it is. Safety net: whatever the
                                        // sticks do, no leg stays in the air
    float swingAcceleration = 900.0f;   // cm/s^2 when a lifted foot starts and stops moving forward
    float bodyAcceleration = 200.0f;    // cm/s^2 when the body speeds up, slows down or stops
    float turnAcceleration = 200.0f;    // deg/s^2 when the body starts or stops turning

    // Jerk: how fast an acceleration may build up. A sudden push shakes the legs and knocks the knee gears
    float bodyJerk = 2000.0f;           // cm/s^3 for the body, so its push builds up over 0.1 s
    float turnJerk = 2000.0f;           // deg/s^3 for turning
    float footJerk = 36000.0f;          // cm/s^3 for a swinging foot: 900 cm/s^2 builds up in 25 ms, about
                                        // the time a servo needs to follow
    // The walk follows the sticks smoothly, and slows down in time to stop exactly on them
    float stickSpeedUpTime = 0.1f;      // s for a full stick move when speeding up
    float stickSlowDownTime = 0.2f;     // s when slowing down or changing direction
    float landingTime = 0.10f;          // s a foot needs to come down, kept free when timing a step
    float descentTime = 0.075f;         // s the body moves on while a foot that has arrived comes down
    float arrivalDistance = 0.5f;       // cm from its landing point at which a lifted foot is put down
    float liftOffTime = 0.01f;          // s the body moves on before a foot has let go of the ground
    float stepOverheadTime = 0.13f;     // s a step takes besides the swing: lifting off and landing
    float groundDriftTime = 0.15f;      // s of that in which the body moves on, which the swing must make up for
    float queueShare = 0.8f;            // part of the time for the steps before it that a waiting group
                                        // must still have room for. Lower lifts later: longer steps
    float rhythmTolerance = 1.0f;       // cm a group may be off its even spacing before the next steps come sooner
    float loadTransferTime = 0.016f;     // s with all feet down before the next group may lift

    float minStepRadius = 4.0f;         // cm, steps are never made shorter than this for lack of reach
    float maxStepOutward = 10.0f;       // cm a foot may land further out than its stance: the vertical hip
                                        // has to lift the body over that distance
    float stepRadiusRate = 20.0f;       // cm/s the step radius may change
    // Servo degrees past the end of travel that still count as reached. A servo that stops early sends
    // the foot somewhere else than planned.
    float reachToleranceDeg = 2.0f;

    // Sprint: 3 legs at a time on a fixed beat, with speed to spare for the servos. See updateSprint()
    bool sprintRequested = false;       // no button sets this now, so the robot only walks
    float sprintSpeed = 44.0f;          // cm/s asked at full stick, ahead or back. Some is lost at every change of
                                        // legs: the simulated robot reaches 40, or 36 if its servos turn 30% slower
    float sprintSideSpeed = 40.0f;      // cm/s asked to the side, where the feet have less room. Diagonals in between
    // Gentler than in a walk: at this speed the feet slip when the body speeds up or turns round quickly
    float sprintAcceleration = 120.0f;     // cm/s^2
    float sprintTurnAcceleration = 120.0f; // deg/s^2
    float sprintStepTime = 0.32f;       // s from one lift of a foot to its next
    float sprintGroundShare = 0.51f;    // part of that time a foot is on the ground. Above one half, so that
                                        // three feet always stand
    float sprintStepHeight = 3.0f;      // cm. Lower than in a walk, which saves time. Below 3 the
                                        // feet catch on bumps of 1 cm
    float sprintLiftTime = 0.025f;      // s to lift a foot
    float sprintLowerTime = 0.025f;     // s to put it down again
    float sprintClearTime = 0.0f;       // s after lifting in which the foot still moves along with the ground
    float sprintSettleTime = 0.045f;    // s before landing in which it already does so. The servos follow a little
                                        // late: a foot that lands while it still swings ahead brakes the body
    float sprintTurnaroundTime = 0.004f; // s in which a lifted foot changes between moving back and swinging ahead
    // Where the feet stand at full sprint. The horizontal hip is the slowest joint, so the middle feet stand
    // further out and the corner feet more to the side: the same turn of the hip then moves them further.
    // Even further out would be faster. The middle feet then carry less, but on a longer lever, so the
    // vertical hips have to work harder
    float sprintMiddleDistance = 33.5f; // cm to the side, middle feet
    float sprintCornerSide = 17.5f;     // cm to the side, corner feet
    float sprintCornerAhead = 26.0f;    // cm ahead or behind, corner feet
    float sprintHeight = 18.2f;         // cm body height during a sprint, unless it already stands
                                        // taller. Taller, the hips turn less for the same step
    float sprintMinHeight = 15.0f;      // cm body height. In the crouch the belly drags over the floor

    bool clampFootTargets = true;  // Toggle clamping on/off

    // True while the body moves faster than the normal walk can, whatever moves the feet
    bool isFasterThanWalk() const { return fasterThanWalk_; }

    // All feet are down in their places and the sticks are idle
    bool isStanding() const;

    // Update planner state with joystick input and elapsed time (seconds)
    void update(const Vec2& stickDirection, float stickTurning, float deltaTimeSeconds);
    void requestWalkCycleSwitch(WalkCycle* newCycle) {
        nextWalkCycle_ = newCycle;
    }
    void requestReturnToZero(bool enabled);

    WalkCycle* currentWalkCycle_ = nullptr;  // Pointer to active walk cycle pattern
    WalkCycle* nextWalkCycle_ = nullptr;  // Pointer to active walk cycle pattern


    
    // Getter for foot status by leg index
    const FootStatusInternal& getFootStatus(size_t legIndex) const {
        return footStatuses_[legIndex];
    }

    void printDebugStatus() const;

private:
    RobotController& robot_; // Robot controller must have 6 legs

    // Configurable parameters (can expose setters if needed)
    float stepAreaRadius_ = 10.f;   // cm max foot move radius from step center
    float stepRadius_ = 10.f;       // cm radius in use now: shorter where a leg cannot reach that far
    float stepSpeed_ = 5.f;      // cm/s speed foot moves on ground plane
    float stepDuration_ = 0.5f;  // seconds for full step cycle (lift + lower)

    std::array<FootStatusInternal, kNumLegs> footStatuses_;
    Vec2 followedDirection_;       // walking stick as the walk follows it, -1 to 1
    float followedTurning_ = 0.f;  // turning input as the walk follows it, -1 to 1
    Vec2 directionRate_;           // per s at which followedDirection_ moves now
    float turningRate_ = 0.f;      // per s at which followedTurning_ moves now
    Vec2 commandedVelocity_;       // cm/s the sticks ask the body to move
    float commandedTurn_ = 0.f;    // deg/s the sticks ask the body to turn, + is to the left
    float commandedFootSpeed_ = 0.f; // cm/s the fastest foot moves over its step area at that motion
    float landingLead_ = 0.f;      // cm ahead of its center the fastest foot of the lifted group will land
    Vec2 bodyVelocity_;            // cm/s the grounded feet carry the body along now
    float turnRate_ = 0.f;         // deg/s the grounded feet turn the body now
    bool fasterThanWalk_ = false;  // see isFasterThanWalk()
    Vec2 bodyAccelerationNow_;     // cm/s^2 at which bodyVelocity_ changes now
    float turnAccelerationNow_ = 0.f; // deg/s^2 at which turnRate_ changes now
    float distanceSinceLift_ = 1e6f;  // cm the fastest foot moved over the ground since a group lifted
    bool quickSteps_ = false;      // the groups are not evenly spread yet, so the swinging one must hurry

    // The last foot positions, to send their average to the robot. See smoothFootPosition()
    static constexpr size_t kMaxSmoothing = 8;
    std::array<std::array<Vec3, kMaxSmoothing>, kNumLegs> recentPositions_{};
    size_t recentIndex_ = 0;
    bool recentFilled_ = false;
    float legSpeedFactor_ = 1.f;   // below 1 when the body must wait for the lifted legs
    float allFeetDownTime_ = 0.f;  // s since the last foot reached the ground
    float stepAreaCentersDistance_ = -1.f; // cm stance for which the step area centers were worked out
    size_t reachCheck_ = 0;        // place that was checked last by updateStepRadius
    size_t reachChecksPassed_ = 0; // places in a row with room for a longer step
    bool sprinting_ = false;       // the sprint moves the feet now, not the walk cycle
    float sprintPhase_ = 0.f;      // place in the beat of the sprint, 0 to 1


    // Setter to change walk cycle at runtime
    void setCurrentWalkCycle(WalkCycle* walkCycle) {
        currentWalkCycle_ = walkCycle;
    }

    // Getter for convenience
    WalkCycle* getCurrentWalkCycle() const {
        return currentWalkCycle_;
    }


    // Follow the sticks with a limited rate and a limited change of that rate
    void followSticks(const Vec2& directionInput, float turningInput, float dt);

    // Calculate step area centers for each leg based on leg angle and robot heading
    void updateStepAreaCenter(size_t legIndex, float headingRad);

    // Update desired foot targets constrained within step area, driven by joystick input
    void updateStepAreaTargets();

    // Turn the sticks into a walking speed and turn rate that no foot has to outrun
    void updateCommandedMotion(const Vec2& directionInput, float turningInput);

    // Time (s) this group needs for its step at the highest swing speed, from lifting off to standing again
    float groupStepTime(const std::vector<size_t>& group) const;

    // Highest speed (cm/s) at which the walk cycle can put every group down in time. Walking at this
    // steady speed is smoother than going faster and waiting for the legs at every step.
    float sustainableFootSpeed() const;

    // Speed (cm/s) of the body over the ground at the middle of a foot's step area
    Vec2 velocityAtFoot(size_t legIndex, const Vec2& velocity, float turnDegPerSec) const;

    // How a step area center moves ahead along the curve. A foot must land there, so that the walk and the
    // turn carry it back over its center. leadCm is for the fastest foot; the others land less far ahead.
    PlaneMotion motionAhead(float leadCm) const;

    // Can this leg reach the place that far ahead of its center (behind it if negative), as the body stands now?
    // It must also be able to lift the foot off the ground there.
    bool canReachAhead(size_t legIndex, float leadCm) const;

    // How high (cm, up to wantedHeight) this leg can lift its foot where the foot is now
    float reachableLift(size_t legIndex, float wantedHeight) const;

    // Shorten the steps when the height, stance or tilt of the body leaves a leg too little reach
    void updateStepRadius(float dt);

    // Largest distance (cm) a lifted foot still has to go to its landing target
    float liftedDistanceToGo() const;

    // Speed (cm/s) at which the body moves over its fastest foot now
    float bodyFootSpeed() const;

    // How much further ahead (cm) to aim, because the body moves on while the foot comes down
    float descentLead() const;

    // Distance (cm) the body may still move before the lifted group has to start coming down
    float swingRoom() const;
    void updateFootTargets(const Vec2& joystickInput, float dt);

    // Update foot states and compute stepProgress and foot height smoothly:
    void updateFootStateTransitionsByGroup();
    void stepPathLogic(float dt);


    // 1 when every grounded foot has room to move on, falling to 0.1 as one nears the edge of its
    // step area. Slowing the body and the turn by this avoids dragging feet over the ground.
    float groundedReachFactor(const Vec2& moveIncrement, float turnDeg) const;

    // Distance (cm) until the first foot that carries the robot reaches the back of its step area
    float groundedDistanceToBackEdge(const WalkCycle& walkCycle) const;

    // Bring the body speed and turn rate towards what the sticks ask for, without sudden changes
    void updateBodyMotion(float dt);
    void approachBodyMotion(const Vec2& wantedVelocity, float wantedTurn, float maxAcceleration, float maxTurnAcceleration, float dt);

    // Run the sprint while its button is held. Returns false when the walk cycle should move the feet
    bool updateSprint(const Vec2& directionInput, float turningInput, float dt);

    // Center of a foot's step while sprinting: the normal one at walking speed, wider the faster it goes
    Vec2 sprintCenter(size_t legIndex) const;

    // Carry all feet that touch the ground along with the body motion, within their step areas
    void moveGroundedFeet(float dt);

    // Has this group been in the air for longer than any normal step takes?
    bool isOverdue(const std::vector<size_t>& group) const;

    // Keep the horizontal move of lifted feet within maxSwingSpeed and swingAcceleration
    void limitSwing(float dt);

    // Helper to compute vertical offset (height) based on stepProgress
    void computeFootHeights(float deltaTimeSeconds);

    // These functions operate on a WalkCycle instance
    void computeTimeToEdgePerGroup(WalkCycle& walkCycle, const Vec2& moveDir);
    void computeDistanceToBackEdgePerGroup(WalkCycle& walkCycle);

    void selectNextGroupToLift();
    float liftSpacing() const;  // cm the fastest foot moves over the ground between two lifts, for an even rhythm
    bool isTimeToLift();        // must the next group lift now, for every group to keep enough room?
    int pickNextResetGroup() const;
    bool needsReset(size_t legIndex) const;

    float computeMaxDistanceToTargetInGroup(size_t groupIndex) const;
    float computeMaxDistanceAlongStep() const;
    float getSynchronizedLead(const WalkCycle& walkCycle) const;
    void selectNextGroupToLift(WalkCycle& walkCycle);
    void adjustSpeedToLegCapabilities(WalkCycle& walkCycle, const Vec2& moveDir);

    
    // Average of the last few planned positions. An acceleration that starts at once then builds up
    // evenly over that time, which limits the jerk of the swing, the lift and the landing.
    Vec3 smoothFootPosition(size_t legIndex, size_t count) const;

    // Convert 3D foot target into robot controller foot targets (Vec3)
    void pushTargetsToRobot(float dt);
    
};


class WalkCycle {
public:
    WalkCycle(std::vector<std::vector<size_t>> groups, float liftedSpeedMultiplier,  float fractionAhead = 0.5f, float positionThreshold = 1.0f,
              float speedFraction = 1.0f)
        : legGroups_(std::move(groups)),
          liftedSpeedMultiplier_(liftedSpeedMultiplier),
          positionThreshold_(positionThreshold),
          fractionAhead_(fractionAhead),
          speedFraction_(speedFraction)
    {
        distToEdgePerGroup.resize(legGroups_.size(), 0.f);
    }

    // Array of leg groups, each group contains indices of legs
    std::vector<std::vector<size_t>> legGroups_;
    float liftedSpeedMultiplier_;  // how much faster a lifted foot moves than the feet on the ground
    float maxRobotSpeedCmPerSec = 5.f;  // max desired speed of grounded legs
    float fractionAhead_;  // fraction of step area radius for spacing
    float speedFraction_;  // top speed of this walk cycle, as a fraction of the robot's top speed
    float earlyLiftFraction_ = 0.3f; // fraction of step duration to lift early
    float positionThreshold_ = 1.0f;  // threshold distance to switch foot states (cm)

    int walkDirection_ = 1;  // +1 or -1 to cycle through legGroups_
    size_t minDistToBackGroupIndex_ = 0;  // index of group with minimum distance to edge

    // Getters
    const std::vector<std::vector<size_t>>& getLegGroups() const { return legGroups_; }
    float maxLiftedLegSpeedCmPerSec() const { return maxRobotSpeedCmPerSec * liftedSpeedMultiplier_; }

    // Get legs in current group
    const std::vector<size_t>& getCurrentGroupLegs() const {
        return legGroups_[lastLiftedGroupIndex_];
    }

    const float getMinDistToBackEdge() const {
        return distToEdgePerGroup[minDistToBackGroupIndex_];
    }

    // Get time to edge for current group
    size_t lastLiftedGroupIndex_ = 0; // index of last lifted group
    size_t optimalLiftedGroupIndex_ = 0; // index of group to lift next
    std::vector<float> timeToEdgePerGroup;
    std::vector<float> distToEdgePerGroup;
};
