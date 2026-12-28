#include "Dancer.hpp"
#include <algorithm>
#include <cmath>

namespace {

// One full swing from -1 to 1 and back per turn
float swing(float turns) { return std::sin(turns * 2.f * PI); }

// 0 to 1 with a soft start and end
float ease(float x) { x = std::clamp(x, 0.f, 1.f); return x * x * (3.f - 2.f * x); }

// 1 between two moments, with a soft change of `ramp` seconds inside them, 0 elsewhere
float during(float t, float from, float to, float ramp) { return ease((t - from) / ramp) * ease((to - t) / ramp); }

// One soft up and down of `length` seconds, 0 elsewhere
float hop(float t, float start, float length) {
    const float x = (t - start) / length;
    return x <= 0.f || x >= 1.f ? 0.f : 0.5f - 0.5f * std::cos(x * 2.f * PI);
}

// Direction a leg points in, seen from the body
Vec3 outward(size_t leg) { const float a = leg * PI / 3.f; return {std::cos(a), std::sin(a), 0.f}; }

// Move a foot outward, sideways (+ is counterclockwise) and up, in cm
Vec3 footMove(size_t leg, float out, float side, float up) {
    const Vec3 d = outward(leg);
    return {d.x * out - d.y * side, d.y * out + d.x * side, up};
}

// Share of the way out for a leg that is lifted high: it starts once the foot is off the floor
float raisedOut(float up) { return std::max(0.f, (up - 0.07f) / 0.93f); }

constexpr size_t kFrontRight = 1, kFrontLeft = 2;

}

DancePlan getDancePlan(Dance dance) {
    switch (dance) {
        case Dance::Bop:       return {5.0f, Emote::Cool};
        case Dance::TippyTaps: return {4.4f, Emote::Happy};
        case Dance::Wave:      return {5.0f, Emote::Happy};
        case Dance::Corkscrew: return {5.7f, Emote::Happy};
        default:               return {0.f, Emote::None};
    }
}

DancePose getDancePose(Dance dance, float t) {
    DancePose pose;
    switch (dance) {
        case Dance::Bop:  // down on every beat, head nodding along, half a turn of the shoulders per beat
            pose.shift.z = -2.2f * (0.5f - 0.5f * swing(1.8f * t + 0.25f));
            pose.headTiltDeg = -9.f * (0.5f - 0.5f * swing(1.8f * t + 0.25f));
            pose.headingDeg = 5.f * swing(0.45f * t);
            pose.dipDeg.x = 4.f * swing(0.9f * t);
            break;

        case Dance::TippyTaps:  // front feet tap one after the other, too excited to stand still
            for (int i = 0; i < 12; ++i) {
                const float up = hop(t, 0.2f + 0.34f * i, 0.34f);
                const size_t leg = i % 2 ? kFrontLeft : kFrontRight;
                pose.feet[leg].z += 4.f * up;
                pose.dipDeg.x += (i % 2 ? 2.5f : -2.5f) * up;  // lean on the other foot
            }
            pose.shift.y = -1.5f;
            pose.headTiltDeg = 8.f;
            break;

        case Dance::Wave: {  // hello with the front right leg
            const float up = during(t, 0.f, 5.0f, 1.2f), wave = during(t, 1.0f, 4.0f, 0.5f);
            pose.feet[kFrontRight] = footMove(kFrontRight, 9.f * raisedOut(up), 6.f * wave * swing(0.8f * (t - 1.0f)), 24.f * up);
            pose.shift.x = -2.5f * up;
            pose.shift.y = -2.5f * up;
            pose.dipDeg.x = -5.f * up;
            pose.dipDeg.y = -4.f * up;
            pose.headPanDeg = -24.f * up;
            break;
        }

        case Dance::Corkscrew:  // roll and twist together, a quarter turn apart
            pose.dipDeg.x = 11.f * swing(0.7f * t);
            pose.headingDeg = 8.f * swing(0.7f * t + 0.25f);
            pose.headPanDeg = -24.f * swing(0.7f * t + 0.25f);
            pose.shift.z = -1.2f * (1.f + swing(1.4f * t));
            break;

        default: break;
    }
    return pose;
}

DancePose Dancer::poseAt(const RobotController& robot, float t, float amount, float rise) const {
    DancePose pose = getDancePose(playing_, t);
    const float share = amount * size_;
    pose.shift = {pose.shift.x * share, pose.shift.y * share, pose.shift.z * share};
    pose.headingDeg *= share;
    pose.dipDeg.x *= share;
    pose.dipDeg.y *= share;
    pose.headPanDeg *= amount;
    pose.headTiltDeg *= amount;
    for (Vec3& foot : pose.feet) foot = {foot.x * share, foot.y * share, foot.z * share};
    const float height = robot.Body.position.z;
    pose.shift.z += (std::clamp(height, minHeight, maxHeight) - height) * rise;
    return pose;
}

float Dancer::findSize(RobotController& robot) {
    constexpr float kSampleTime = 0.08f;
    const float seconds = getDancePlan(playing_).seconds;
    for (size_ = 1.f; size_ > 0.35f; size_ -= 0.1f) {
        bool fits = true;
        for (float t = 0.f; fits && t <= seconds; t += kSampleTime) fits = robot.canReachDance(poseAt(robot, t, 1.f, 1.f));
        if (fits) return size_;
    }
    return 0.f;
}

void Dancer::update(RobotController& robot, bool standing, float dt) {
    if (playing_ == Dance::None) {
        stopping_ = false;
        robot.dancing = false;
        if (requested_ == Dance::None || !standing) return;
        playing_ = requested_.exchange(Dance::None);
        time_ = amount_ = rise_ = 0.f;
        size_ = findSize(robot);
        if (size_ <= 0.f) { playing_ = Dance::None; return; }
        holdEmote(getDancePlan(playing_).face);
    }

    // Another dance waits until this one has eased out
    if (requested_ != Dance::None) stopping_ = true;
    const bool ending = stopping_ || time_ >= getDancePlan(playing_).seconds;
    if (ending) holdEmote(Emote::None);

    // First to the right height, then into the moves. Out of both together
    const float height = robot.Body.position.z;
    const float toGo = std::abs(std::clamp(height, minHeight, maxHeight) - height);
    const float riseStep = dt / std::max(easeTime, toGo * 1.5f / heightSpeed);  // easing makes it 1.5 times as fast halfway
    rise_ = std::clamp(rise_ + (ending ? -riseStep : riseStep), 0.f, 1.f);
    if (toGo < 0.05f && !ending) rise_ = 1.f;
    const float amountStep = dt / easeTime;
    amount_ = std::clamp(amount_ + (ending ? -amountStep : rise_ >= 1.f ? amountStep : 0.f), 0.f, 1.f);
    if (amount_ > 0.f) time_ += dt;

    robot.dancing = true;
    robot.dancePose = poseAt(robot, time_, ease(amount_), ease(rise_));
    if (ending && amount_ <= 0.f && (rise_ <= 0.f || toGo < 0.05f)) {
        playing_ = Dance::None;
        robot.dancing = false;
    }
}
