#pragma once

#include <array>
#include <string>
#include <cstdint>
#include "RobotBody.hpp"
#include "ThreePointLeg.hpp"
#include "ServoController.hpp"

struct ServoMapping {
    uint8_t controllerIndex;
    uint8_t channelIndex;
};

struct FaceServoMapping {
    int controllerIndex;
    int channelIndex;
};

struct FaceOutputMappings {
    FaceServoMapping pan;
    FaceServoMapping tilt;
    FaceServoMapping lightRight;
    FaceServoMapping lightLeft;
};

class RobotController {
public:


    // Robot body and face configuration
    RobotBody Body;  // Added robot body instance
    FaceState Face;
    FaceOutputMappings faceMappings_;

    void bindFaceToChannels(int panCh, int tiltCh, int lightCh1, int lightCh2);

    // Legs configuration
    static constexpr size_t kNumLegs = 6;
    size_t legCount_ = 6; // Number of legs, default to 6
    RobotController(int legCount);
    
    // Store current desired foot positions in world coordinates
    std::array<Vec3, kNumLegs> footTargetsWorld_;

    int initialize();
    void updateAllIK();
    void updateServoAnglesFromIK();
    void updateServoAnglesFromBodyState();
    int applyAll();
    void updateKinematicsAndApply();

    // Undo the part of the last pose change that takes a foot out of reach of its leg
    void keepPoseWithinReach(const RobotBody& before);
    float worstDegreesPastTravel() const;  // over all legs, for the pose the body has now

    // Extra body and foot moves of a dance, on top of the pose the body and the walk ask for
    DancePose dancePose;
    bool dancing = false;        // dancePose is only used while this is on
    bool dancingOnSpot = false;  // the feet have to keep their stance meanwhile
    bool canReachDance(const DancePose& dance, bool lookFinished);  // can every leg reach this pose as the robot stands now?

    void setFootTarget(size_t legIndex, const Vec3& target);
    const ServoMapping& getServoMapping(size_t legIndex, size_t jointIndex);

    std::array<ThreePointLeg, kNumLegs> legs; // Array of legs, each leg is a ThreePointLeg instance

    ThreePointLeg& getLeg(size_t legIndex);
    const ServoMapping& getServoMapping(size_t legIndex, size_t jointIndex) const;




private:
    void addDancePose(const DancePose& dance);

    static constexpr size_t kJointsPerLeg = 3;
    static constexpr size_t kNumControllers = 3;
    static constexpr size_t kChannelsPerController = 16;

    std::array<ServoController, kNumControllers> servoControllers_; // Array of servo controllers
    std::array<std::array<ServoMapping, kJointsPerLeg>, kNumLegs> servoMappings_; // Mappings from legs to servo controllers and channels


    // New: store last pushed foot positions (for direction/speed calculation)
    std::array<Vec3, kNumLegs> footTargetsLastPushedWorld_;

    // Servo degrees past the end of travel that a turn or tilt of the body may ask for
    static constexpr float kPoseToleranceDeg = 2.0f;
    static constexpr float kStraightenDeg = 0.5f;  // per update, about 60 degrees per second

    static constexpr int kRetryBoardEveryUpdates = 125;  // 1 s
    std::array<int, kNumControllers> updatesWithoutBoard_{};

    void initServoMappingsAndConfigs(int LegsCount);
};
