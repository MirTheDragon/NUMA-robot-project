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

constexpr size_t kFrontRight = 1, kFrontLeft = 2, kMiddleRight = 0, kMiddleLeft = 3;

}

DancePlan getDancePlan(Dance dance) {
    switch (dance) {
        case Dance::Bop:       return {5.0f, Emote::Cool};
        case Dance::TippyTaps: return {7.0f, Emote::Happy, 0.8f, 0.f, true};
        case Dance::Headbang:  return {6.15f, Emote::Cool, 0.5f, 0.25f};
        case Dance::CrabRave:  return {8.0f, Emote::Happy, 0.8f};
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

        case Dance::TippyTaps: {  // sit back on four legs, front feet tapping the air one after the other
            const float back = during(t, 0.f, 7.0f, 1.0f), up = during(t, 0.8f, 6.2f, 0.6f);
            for (const size_t leg : {kFrontRight, kFrontLeft}) {
                const float tap = 0.5f - 0.5f * swing(1.7f * (t - 0.8f) + (leg == kFrontRight ? 0.25f : 0.75f));
                pose.feet[leg] = footMove(leg, 3.f * up, 0.f, (5.f + 4.f * tap) * up);
            }
            pose.shift.y = -8.f * back;  // the weight has to stay behind the middle feet
            pose.dipDeg.x = 5.f * up * swing(1.7f * (t - 0.8f) + 0.25f);  // lean away from the higher foot
            pose.headTiltDeg = 8.f * up;
            break;
        }

        case Dance::Headbang: {  // head and front of the body slam down and back up, 1.3 times a second
            const float beat = -swing(1.3f * t + 0.25f);  // -1 = up, 1 = down
            const float bang = beat * (1.3f - 0.3f * beat * beat);  // faster halfway, a short stop at both ends
            pose.headTiltDeg = -24.f * bang;
            pose.dipDeg.y = 12.f * bang;
            pose.shift.y = 3.f * bang;
            pose.shift.z = -0.5f * (1.f + bang);
            break;
        }

        case Dance::CrabRave: {  // side to side on the front and back legs, middle legs flailing in the air
            const float up = during(t, 0.f, 8.0f, 1.6f), rave = during(t, 1.0f, 7.0f, 0.6f);
            const float sway = rave * swing(1.17f * (t - 1.0f));
            pose.shift.x = 4.f * sway;
            pose.shift.z = -0.8f * rave * (1.f + swing(2.34f * (t - 1.0f) + 0.25f));  // a bounce to each side
            pose.dipDeg.x = 5.f * sway;
            pose.headPanDeg = 14.f * sway;
            for (const size_t leg : {kMiddleRight, kMiddleLeft}) {
                const float flail = leg == kMiddleRight ? sway : -sway;  // one up while the other goes down
                pose.feet[leg] = footMove(leg, 12.f * raisedOut(up), 3.5f * sway, 18.f * up + 4.5f * flail);
                pose.feet[leg].x += pose.shift.x;  // along with the body
            }
            break;
        }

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

DancePose Dancer::poseAt(const RobotController& robot, float t, float amount, float rise, float size, bool lookFinished) const {
    DancePose pose = getDancePose(playing_, t);
    const DancePlan plan = getDancePlan(playing_);
    // With the front feet up these come down first and the weight moves forward after that
    const float feetShare = ease(plan.frontFeetUp ? amount * 1.7f - 0.7f : amount) * size;
    amount = ease(amount);
    rise = ease(rise);
    const float share = amount * size;
    pose.shift = {pose.shift.x * share, pose.shift.y * share, pose.shift.z * share};
    pose.headingDeg *= share;
    pose.dipDeg.x *= share;
    pose.dipDeg.y *= share;
    pose.headPanDeg *= amount;
    pose.headTiltDeg *= amount;
    for (Vec3& foot : pose.feet) foot = {foot.x * feetShare, foot.y * feetShare, foot.z * feetShare};

    const RobotBody& body = robot.Body;
    pose.shift.z += (std::clamp(body.position.z, minHeight, maxHeight) - body.position.z) * rise;
    // Take back the part of the look that the body should not join in with
    const float back = (1.f - plan.bodyLook) * amount;
    const float polar = lookFinished ? body.targetTiltPolarDeg : body.tiltPolarDeg;
    const float azimuth = (lookFinished ? body.targetTiltAzimuthDeg : body.tiltAzimuthDeg) * PI / 180.f;
    pose.headingDeg -= (lookFinished ? body.targetHeadingDeg : body.headingDeg) * back;
    pose.dipDeg.x -= polar * std::cos(azimuth) * back;
    pose.dipDeg.y -= polar * std::sin(azimuth) * back;
    return pose;
}

bool Dancer::fits(RobotController& robot, float ahead, float size, float amount) const {
    const bool lookFinished = ahead > 0.f;  // later on the body has caught up with the look stick
    return robot.canReachDance(poseAt(robot, time_ + ahead, amount, rise_, size, lookFinished), lookFinished);
}

void Dancer::updateSize(RobotController& robot, float dt) {
    // To save time each update checks one of the coming moments, so each is checked 10 times a second
    moment_ = (moment_ + 1) % kMoments;
    const float ahead = moment_ * kMomentTime;
    if (!fits(robot, ahead, fittingSize_)) {
        fittingSize_ = std::max(0.f, fittingSize_ - kSizeStep);
        momentsPassed_ = 0;
    } else if (fittingSize_ < 1.f) {
        // Larger again once all moments in a row have room for it
        const float larger = std::min(1.f, fittingSize_ + kSizeStep);
        momentsPassed_ = fits(robot, ahead, larger) ? momentsPassed_ + 1 : 0;
        if (momentsPassed_ >= kMoments) {
            fittingSize_ = larger;
            momentsPassed_ = 0;
        }
    }
    size_ += std::clamp(fittingSize_ - size_, -dt, dt);
    // When the look moved on faster than that, the pose right now still has to fit
    while (size_ > 0.f && !fits(robot, 0.f, size_, amount_)) size_ = std::max(0.f, size_ - kSizeStep / 2.f);
}

void Dancer::update(RobotController& robot, bool standing, float dt) {
    if (playing_ == Dance::None) {
        stopping_ = false;
        robot.dancing = false;
        if (requested_ == Dance::None || !standing) return;
        if (wait_ > 0.f) { wait_ = wait_ - dt; return; }
        playing_ = requested_.exchange(Dance::None);
        if (playing_ == Dance::None) return;
        time_ = amount_ = rise_ = 0.f;
        fittingSize_ = 1.f;
        for (int i = 0; i < kMoments; ++i) {
            while (fittingSize_ > 0.f && !fits(robot, i * kMomentTime, fittingSize_)) fittingSize_ = std::max(0.f, fittingSize_ - kSizeStep);
        }
        size_ = fittingSize_;
        holdEmote(getDancePlan(playing_).face);
    }

    // Another dance waits until this one has eased out
    if (requested_ != Dance::None) stopping_ = true;
    const bool ending = stopping_ || time_ >= getDancePlan(playing_).seconds;
    if (ending) holdEmote(Emote::None);

    // Into the moves while the body goes to a height that fits them. Out of both together
    const float height = robot.Body.position.z;
    const float toGo = std::abs(std::clamp(height, minHeight, maxHeight) - height);
    const float riseStep = dt / std::max(ending ? getDancePlan(playing_).easeOut : easeTime, toGo * 1.5f / heightSpeed);  // easing makes it 1.5 times as fast halfway
    rise_ = std::clamp(rise_ + (ending ? -riseStep : riseStep), 0.f, 1.f);
    const float amountStep = dt / (ending ? getDancePlan(playing_).easeOut : easeTime);
    amount_ = std::clamp(amount_ + (ending ? -amountStep : amountStep), 0.f, 1.f);
    time_ += dt;
    updateSize(robot, dt);

    robot.dancing = true;
    robot.dancePose = poseAt(robot, time_, amount_, rise_, size_, false);
    if (ending && amount_ <= 0.f && (rise_ <= 0.f || toGo < 0.05f)) {
        playing_ = Dance::None;
        robot.dancing = false;
    }
}
