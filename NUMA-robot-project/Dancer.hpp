#pragma once
#include <array>
#include <atomic>
#include "RobotController.hpp"
#include "face_renderer.hpp"

// Wiggles and dances with the whole body, on the spot. A new one needs a name here, a line in getDancePlan()
// and its moves in getDancePose().
enum class Dance { None, Bop, TippyTaps, Corkscrew, Wave };

struct DancePlan {
    float seconds;   // length, without getting in and out of it
    Emote face;      // eyes meanwhile
};

DancePlan getDancePlan(Dance dance);

// The pose t seconds into a dance, on top of how the robot stands
DancePose getDancePose(Dance dance, float t);

// Plays one dance at a time. It eases in from standing and back to the same pose at the end.
class Dancer {
public:
    float minHeight = 18.2f, maxHeight = 27.0f; // cm the body stands at least and at most while dancing
    float easeTime = 0.5f;                      // s to get in or out of the moves
    float heightSpeed = 8.0f;                   // cm/s to get to that height and back

    // These two may be called from any thread
    void play(Dance dance) { requested_ = dance; }  // starts once the robot stands still
    void stop() { requested_ = Dance::None; stopping_ = true; }

    bool isPlaying() const { return playing_ != Dance::None; }

    // Set the robot's dance pose for this tick. standing: all feet are down in their places
    void update(RobotController& robot, bool standing, float dt);

private:
    std::atomic<Dance> requested_{Dance::None};
    std::atomic<bool> stopping_{false};
    std::atomic<Dance> playing_{Dance::None};
    float time_ = 0.f;      // s into the moves
    float amount_ = 0.f;    // 0 = standing, 1 = in the moves
    float rise_ = 0.f;      // 0 = at the robot's own height, 1 = at the height for dancing
    float size_ = 1.f;      // below 1 when the legs cannot reach the full moves from this stance

    // The dance pose with the moves and the change of height each partly done
    DancePose poseAt(const RobotController& robot, float t, float amount, float rise) const;

    // Largest size at which no leg has to reach too far at any moment of the dance, 0 if there is none
    float findSize(RobotController& robot);
};
