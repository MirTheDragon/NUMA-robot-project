#pragma once
#include <array>
#include <atomic>
#include "RobotController.hpp"
#include "face_renderer.hpp"

// Wiggles and dances with the whole body, on the spot or along with a walk. A new one needs a name here, a line in getDancePlan()
// and its moves in getDancePose().
enum class Dance { None, Bop, TippyTaps, Corkscrew, Wave, CrabRave, Headbang, Headbob };

struct DancePlan {
    float seconds;   // length, without getting in and out of it
    Emote face;      // eyes meanwhile
    float easeOut = 0.5f;      // s to get out of the moves, longer when high legs have to come down
    float bodyLook = 1.f;      // share of a look the body joins in with, 0 = only the head looks around
    bool frontFeetUp = false;  // both front feet are in the air, so the robot has to sit back
    bool whileWalking = false; // goes on in a walk. The others need the robot to stand still
};

DancePlan getDancePlan(Dance dance);

// The pose t seconds into a dance, on top of how the robot stands
DancePose getDancePose(Dance dance, float t);

// Plays one dance at a time. It eases in from standing and back to the same pose at the end.
class Dancer {
public:
    float minHeight = 18.2f, maxHeight = 27.0f; // cm the body stands at least and at most while dancing
    float easeTime = 0.5f;                      // s to get into the moves
    float heightSpeed = 8.0f;                   // cm/s to get to that height and back

    // These may be called from any thread
    // play() starts once the robot stands still, and not before `wait` seconds have passed
    void play(Dance dance, float wait = 0.f);
    void stop() { requested_ = Dance::None; stopping_ = true; }
    void toggleHeadbob();
    void stopHeadbob() { if (isHeadbobbing()) stop(); }

    // Ends a dance that needs the robot to stand still
    void makeWayForWalk();

    bool isHeadbobbing() const { return playing_ == Dance::Headbob || requested_ == Dance::Headbob; }
    bool isStandingStill() const { return playing_ != Dance::None && !getDancePlan(playing_).whileWalking; }

    // Set the robot's dance pose for this tick. standing: all feet are down in their places
    void update(RobotController& robot, bool standing, float dt);

private:
    std::atomic<Dance> requested_{Dance::None};
    std::atomic<float> wait_{0.f};  // s until the requested dance may start
    std::atomic<bool> stopping_{false};
    std::atomic<Dance> playing_{Dance::None};
    float time_ = 0.f;      // s into the moves
    float amount_ = 0.f;    // 0 = standing, 1 = in the moves
    float walking_ = 0.f;   // 0 = the robot stands, 1 = it walks
    float rise_ = 0.f;      // 0 = at the robot's own height, 1 = at the height for dancing

    // The moves get smaller where the legs cannot reach, for example during a far look or in the crouch
    static constexpr int kMoments = 12;             // coming moments that are checked
    static constexpr float kMomentTime = 0.1f;      // s between them
    static constexpr float kSizeStep = 0.05f;
    static constexpr float kWalkBlendTime = 0.4f;   // s to the smaller moves of a walk
    static constexpr float kTallHeight = 33.f;      // cm, from here up only the head bobs in a walk
    float size_ = 1.f;         // size of the moves now, 1 = in full. Follows the next one gradually
    float fittingSize_ = 1.f;  // size that every leg can reach
    int moment_ = 0;
    int momentsPassed_ = 0;    // checks in a row with room for larger moves

    // The dance pose t seconds into the moves, with these and the change of height each partly done.
    // lookFinished: for when the body has caught up with the look stick, not for now
    DancePose poseAt(const RobotController& robot, float t, float amount, float rise, float size, bool lookFinished) const;

    // Can every leg reach the pose this many seconds from now?
    bool fits(RobotController& robot, float ahead, float size, float amount = 1.f) const;

    void updateSize(RobotController& robot, float dt);
};
