#include "PathPlanner.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <iostream>


PathPlanner::PathPlanner(RobotController& robot)
    : robot_(robot)
{
    if (robot_.legCount_ != kNumLegs) {
        throw std::runtime_error("RobotController must have exactly 6 legs for PathPlanner");
    }

    // Only a fallback: main sets the walk cycles that are really used
    static WalkCycle walkCycle3Set({ {0, 2, 4}, {1, 3, 5} }, 1.f, 2.0f, 1.0f);
    static WalkCycle walkCycle2Set({ {0, 3}, {1, 4}, {2, 5} }, 3.f, 2.0f, 0.5f);
    static WalkCycle walkCycle1Set({ {0}, {1}, {2}, {3}, {4}, {5} }, 6.f, 3.0f, 0.2f);

    // Set a default walk cycle
    currentWalkCycle_ = &walkCycle3Set;


    // Start in the stance of the boot height, so the feet do not have to step outward right after booting
    stepAreaPlacementDistance = stanceForHeight(robot_.Body.position.z);

    // Initialize foot statuses with current foot positions (Vec3)
    for (size_t i = 0; i < kNumLegs; ++i) {
        
        updateStepAreaCenter(i, 0);  // Initialize step area centers
        footStatuses_[i].currentPosition.x = footStatuses_[i].stepAreaCenter.x;  // Vec3 now
        footStatuses_[i].currentPosition.y = footStatuses_[i].stepAreaCenter.y;  // Vec3 now
        footStatuses_[i].currentPosition.z = 0.f;  // Flat on ground
        footStatuses_[i].desiredTarget.x = footStatuses_[i].stepAreaCenter.x;  // Vec3 now
        footStatuses_[i].desiredTarget.y = footStatuses_[i].stepAreaCenter.y;  // Vec3 now
        footStatuses_[i].desiredTarget.z = 0.f;  // Flat on ground
        footStatuses_[i].state = FootState::Grounded;
        footStatuses_[i].stepProgress = 0.f;
    }
}


void PathPlanner::followSticks(const Vec2& directionInput, float turningInput, float dt) {
    if (dt <= 0.f) return;
    const Vec2 gap = directionInput - followedDirection_;
    const float turnGap = turningInput - followedTurning_;

    // Slowing down also covers a change of direction, until the walk has let go of the old one
    const bool slowing = gap.x * followedDirection_.x + gap.y * followedDirection_.y + turnGap * followedTurning_ < 0.f;
    const float time = std::max(slowing ? stickSlowDownTime : stickSpeedUpTime, dt);
    // A full stick move speeds up for a third of the time, moves on evenly and slows down for the last third
    const float maxRate = 1.5f / time;
    const float maxChange = maxRate / (time / 3.f) * dt;  // of the rate, in this tick

    // The fastest rate from which it can still stop exactly on the stick
    const auto rateFor = [&](float distance) {
        const float braking = std::sqrt(maxChange * maxChange / 4.f + 2.f * maxChange / dt * distance) - maxChange / 2.f;
        return std::min({maxRate, braking, distance / dt});
    };
    Vec2 change = gap.normalized() * rateFor(gap.length()) - directionRate_;
    if (change.length() > maxChange) change = change.normalized() * maxChange;
    directionRate_ += change;
    followedDirection_ += directionRate_ * dt;

    turningRate_ += std::clamp(std::copysign(rateFor(std::abs(turnGap)), turnGap) - turningRate_, -maxChange, maxChange);
    followedTurning_ += turningRate_ * dt;

    // Quick stick moves can carry the follower past full stick, which would ask for more than top speed
    if (followedDirection_.length() > 1.f) followedDirection_ = followedDirection_.normalized();
    followedTurning_ = std::clamp(followedTurning_, -1.f, 1.f);

    // Arrive exactly, so that a released stick really stops the walk
    if ((directionInput - followedDirection_).length() < 0.005f && directionRate_.length() <= maxChange) {
        followedDirection_ = directionInput;
        directionRate_ = {0.f, 0.f};
    }
    if (std::abs(turningInput - followedTurning_) < 0.005f && std::abs(turningRate_) <= maxChange) {
        followedTurning_ = turningInput;
        turningRate_ = 0.f;
    }
}

void PathPlanner::update(const Vec2& stickDirection, float stickTurning, float deltaTimeSeconds) {
    // Standing up high the legs are almost stretched: come down first, then walk
    const bool sticksUsed = stickDirection.length() > 0.01f || std::abs(stickTurning) > 0.01f;
    comingDown_ = sticksUsed && robot_.Body.position.z > robot_.Body.maxWalkingHeight + 0.5f;
    followSticks(comingDown_ ? Vec2{0.f, 0.f} : stickDirection, comingDown_ ? 0.f : stickTurning, deltaTimeSeconds);
    const Vec2 directionInput = followedDirection_;
    const float turningInput = followedTurning_;

    // Turning on the spot is walking too: only center the feet when both sticks are idle
    const bool idle = directionInput.length() <= 0.01f && std::abs(turningInput) <= 0.01f;
    if (idle) {
        if (!returnToZeroRequested_) {
            //std::cout << "[ReturnToZero] Activating return-to-zero mode (joystick idle)" << std::endl;
        }
        requestReturnToZero(true);
    }

    if (!idle) {
        if (returnToZeroRequested_) {
            //std::cout << "[ReturnToZero] Cancelling return-to-zero mode (joystick active)" << std::endl;
        }
        requestReturnToZero(false);
    }


    // Update step centers based on leg angle and robot heading (XY only)
    // float headingRad = robot_.Body.headingDeg * M_PI / 180.f;
    float headingRad = 0; // Added for stabilized heading, condition for updating heading
    // Not during a dance on the spot: a step to a new stance would take a foot off the floor that the dance stands on
    if (!robot_.dancingOnSpot) stepAreaPlacementDistance = std::clamp(stanceForHeight(robot_.Body.position.z) + stanceAdjustment, minStance, maxStance);
    if (stepAreaPlacementDistance != stepAreaCentersDistance_) {  // only when the stance changed
        for (size_t i = 0; i < robot_.legCount_; ++i) {
            updateStepAreaCenter(i, headingRad);
        }
        stepAreaCentersDistance_ = stepAreaPlacementDistance;
    }

    // Update desired foot XY targets based on joystick and turning input
    updateCommandedMotion(directionInput, turningInput);
    updateStepRadius(deltaTimeSeconds);
    updateStepAreaTargets();

    // Update foot states and progress
    if (!updateSprint(directionInput, turningInput, deltaTimeSeconds)) stepPathLogic(deltaTimeSeconds);

    // On a little above the top speed of the walk and off closer to it, so that a full walk never flickers
    fasterThanWalk_ = bodyVelocity_.length() > maxRobotSpeedCmPerSec + (fasterThanWalk_ ? 1.f : 3.f);

    // Push 3D foot targets (including height) to robot controller
    pushTargetsToRobot(deltaTimeSeconds);

    /*
    std::cout << "[PathPlanner] Leg Status Summary:\n";
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        const auto& foot = footStatuses_[i];
        std::cout << "  Leg " << i
                << " Position: (" << foot.currentPosition.x << ", "
                                    << foot.currentPosition.y << ", "
                                    << foot.currentPosition.z << ")"
                << "  StepAreaCenter: (" << foot.stepAreaCenter.x << ", "
                                        << foot.stepAreaCenter.y << ")\n";
    }
    */
    
}

void PathPlanner::updateStepAreaCenter(size_t legIndex, float headingRad) {
    // Base vector along X-axis at stepAreaPlacementDistance
    Vec2 baseVec{ stepAreaPlacementDistance, 0.f };

    float legAngleDeg = robot_.legs[legIndex].legAngleRad_ * (180.f / M_PI);
    float headingDeg = headingRad * (180.f / M_PI);
    float totalAngleDeg = legAngleDeg + headingDeg;

    // Rotate baseVec by totalAngleDeg
    Vec2 rotatedVec = rotateZ(baseVec, totalAngleDeg);

    footStatuses_[legIndex].stepAreaCenter = rotatedVec;
}

Vec2 PathPlanner::velocityAtFoot(size_t legIndex, const Vec2& velocity, float turnDegPerSec) const {
    // Turning moves each foot sideways around the body: the further out, the faster
    const Vec2& center = footStatuses_[legIndex].stepAreaCenter;
    float turnRad = turnDegPerSec * M_PI / 180.f;
    return velocity + Vec2{-center.y * turnRad, center.x * turnRad};
}

float PathPlanner::groupStepTime(const std::vector<size_t>& group) const {
    // In a turn the groups on the inside make shorter steps, so they are done sooner
    float longest = 0.f;
    for (size_t legIndex : group) longest = std::max(longest, footStatuses_[legIndex].stepAreaVector.length());
    const float distance = std::min(longest, stepRadius_) * 2.f + commandedFootSpeed_ * groundDriftTime;
    return distance / maxSwingSpeed + maxSwingSpeed / swingAcceleration + stepOverheadTime;
}

float PathPlanner::sustainableFootSpeed() const {
    // While a foot crosses its step area on the ground, all other groups make their step one by one
    float total = 0.f, shortest = 1e6f;
    for (const auto& group : currentWalkCycle_->getLegGroups()) {
        const float time = groupStepTime(group);
        total += time;
        shortest = std::min(shortest, time);
    }
    return stepRadius_ * 2.f / std::max(0.01f, total - shortest);
}

void PathPlanner::updateCommandedMotion(const Vec2& directionInput, float turningInput) {
    commandedVelocity_ = directionInput * maxRobotSpeedCmPerSec;
    commandedTurn_ = turningInput * maxRobotSteeringDeltaDegperSec;

    float wantedFootSpeed = 0.f, turningFootSpeed = 0.f;
    for (size_t i = 0; i < kNumLegs; ++i) {
        wantedFootSpeed = std::max(wantedFootSpeed, velocityAtFoot(i, commandedVelocity_, commandedTurn_).length());
        turningFootSpeed = std::max(turningFootSpeed, velocityAtFoot(i, Vec2{}, commandedTurn_).length());
    }

    // At full stick the fastest foot goes at the top speed of the walk cycle, at half stick at half of it.
    // Walking and turning add up on the outside of the curve. Slow both down equally, so the robot keeps to
    // the same curve in every walk cycle, and no foot has to move faster than the walk cycle can keep up with.
    // The top speed of the walk cycle is for walking. Turning is as fast in every walk cycle, if the feet can keep up.
    const float walkingFootSpeed = commandedVelocity_.length();
    const float walkFraction = currentWalkCycle_ ? currentWalkCycle_->speedFraction_ : 1.f;
    const float turnShare = turningFootSpeed / std::max(0.001f, walkingFootSpeed + turningFootSpeed);
    const float topSpeed = maxRobotSpeedCmPerSec * (walkFraction + (1.f - walkFraction) * turnShare);
    const float stick = std::min(1.f, std::max(directionInput.length(), std::abs(turningInput)));
    commandedFootSpeed_ = std::min(wantedFootSpeed, topSpeed * stick);
    commandedFootSpeed_ = std::min(commandedFootSpeed_, sustainableFootSpeed());
    if (commandedFootSpeed_ < wantedFootSpeed) {
        const float scale = commandedFootSpeed_ / wantedFootSpeed;
        commandedVelocity_ = commandedVelocity_ * scale;
        commandedTurn_ *= scale;
    }
}

PlaneMotion PathPlanner::motionAhead(float leadCm) const {
    // The body needs this long to pass over the lead
    float seconds = commandedFootSpeed_ < 0.001f ? 0.f : leadCm / commandedFootSpeed_;
    return PlaneMotion(commandedTurn_ * seconds, commandedVelocity_ * seconds);
}

void PathPlanner::updateStepAreaTargets() {
    const PlaneMotion ahead = motionAhead(stepRadius_);
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        foot.stepAreaTarget = ahead.apply(foot.stepAreaCenter);  // the center when idle
        if (commandedFootSpeed_ < 0.001f) continue;
        foot.stepAreaVector = foot.stepAreaTarget - foot.stepAreaCenter;
    }
}

bool PathPlanner::canReachAhead(size_t legIndex, float leadCm) const {
    const Vec2& center = footStatuses_[legIndex].stepAreaCenter;
    Vec2 foot = motionAhead(leadCm).apply(center);
    if (foot.length() > center.length() + maxStepOutward) return false;
    for (float height : {0.f, clearHeight}) {
        Vec3 inBody = robot_.Body.worldToLegPlaneCoords({foot.x, foot.y, height});
        if (robot_.legs[legIndex].degreesPastTravel(inBody) > reachToleranceDeg) return false;
    }
    return true;
}

float PathPlanner::reachableLift(size_t legIndex, float wantedHeight) const {
    // Low to the ground, a foot close to the body cannot come up all the way: the hip and knee fold no further
    const Vec3& foot = footStatuses_[legIndex].currentPosition;
    for (float height = wantedHeight; height > clearHeight; height -= 0.5f) {
        Vec3 inBody = robot_.Body.worldToLegPlaneCoords({foot.x, foot.y, height});
        if (robot_.legs[legIndex].degreesPastTravel(inBody) <= reachToleranceDeg) return height;
    }
    return std::min(wantedHeight, clearHeight);  // always ask for this much, or the foot drags along the ground
}

void PathPlanner::updateStepRadius(float dt) {
    // Shorten the steps until every leg can reach the front and the back of its step.
    // To save time each update checks one of those 12 places, so each is checked 10 times a second.
    constexpr size_t kPlaces = kNumLegs * 2;
    reachCheck_ = (reachCheck_ + 1) % kPlaces;
    const size_t legIndex = reachCheck_ / 2;
    const float side = reachCheck_ % 2 ? 1.f : -1.f;  // front or back
    const float change = stepRadiusRate * dt;
    if (!canReachAhead(legIndex, side * stepRadius_)) {
        stepRadius_ = std::max(minStepRadius, stepRadius_ - change);
        reachChecksPassed_ = 0;
    } else if (stepRadius_ < stepAreaRadius_) {
        // Longer steps again once all places in a row have room for them
        const float longer = std::min(stepAreaRadius_, stepRadius_ + change);
        reachChecksPassed_ = canReachAhead(legIndex, side * longer) ? reachChecksPassed_ + 1 : 0;
        if (reachChecksPassed_ >= kPlaces) {
            stepRadius_ = longer;
            reachChecksPassed_ = 0;
        }
    }
}

float PathPlanner::groundedReachFactor(const Vec2& moveIncrement, float turnDeg) const {
    const float maxRadius = stepRadius_ * 1.2f;  // grounded feet are held within this
    const float slowZone  = stepRadius_ * 0.2f;
    const PlaneMotion motion(turnDeg, moveIncrement * -1.f);
    float factor = 1.f;
    for (const auto& foot : footStatuses_) {
        if (foot.state != FootState::Grounded) continue;
        Vec2 position{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 offset = position - foot.stepAreaCenter;
        Vec2 step = motion.apply(position) - position;
        if (offset.x * step.x + offset.y * step.y <= 0.f) continue;  // moving back towards its center
        factor = std::min(factor, std::clamp((maxRadius - offset.length()) / slowZone, 0.1f, 1.f));
    }
    return factor;
}

float PathPlanner::groundedDistanceToBackEdge(const WalkCycle& walkCycle) const {
    float distance = stepRadius_ * 2.f;
    for (size_t group = 0; group < walkCycle.legGroups_.size(); ++group) {
        // Lifted feet do not count: they start at the back edge, so they would always say "no room".
        if (footStatuses_[walkCycle.legGroups_[group][0]].state == FootState::Lifted) continue;
        distance = std::min(distance, walkCycle.distToEdgePerGroup[group]);
    }
    return distance;
}

void PathPlanner::updateBodyMotion(float dt) {
    Vec2 wantedVelocity = commandedVelocity_ * legSpeedFactor_;
    float wantedTurn = commandedTurn_ * legSpeedFactor_;

    // Slow down when a grounded foot is running out of room
    float reach = groundedReachFactor(wantedVelocity * dt, -wantedTurn * dt);
    wantedVelocity = wantedVelocity * reach;
    wantedTurn *= reach;
    approachBodyMotion(wantedVelocity, wantedTurn, bodyAcceleration, turnAcceleration, dt);
}

void PathPlanner::approachBodyMotion(const Vec2& wantedVelocity, float wantedTurn, float maxAcceleration, float maxTurnAcceleration, float dt) {
    // Every sudden change of body speed is a jolt through the knees that carry it. The acceleration builds
    // up with bodyJerk, and fades out again in time to end exactly at the wanted speed.
    if (dt <= 0.f) return;
    const auto fadingAcceleration = [dt](float gap, float maxAcceleration, float maxJerk) {
        return std::min({maxAcceleration, std::sqrt(2.f * maxJerk * gap), gap / dt});
    };
    Vec2 gap = wantedVelocity - bodyVelocity_;
    Vec2 change = gap.normalized() * fadingAcceleration(gap.length(), maxAcceleration, bodyJerk) - bodyAccelerationNow_;
    if (change.length() > bodyJerk * dt) change = change.normalized() * (bodyJerk * dt);
    bodyAccelerationNow_ += change;
    bodyVelocity_ += bodyAccelerationNow_ * dt;

    float turnGap = wantedTurn - turnRate_;
    float turnChange = std::copysign(fadingAcceleration(std::abs(turnGap), maxTurnAcceleration, turnJerk), turnGap) - turnAccelerationNow_;
    turnAccelerationNow_ += std::clamp(turnChange, -turnJerk * dt, turnJerk * dt);
    turnRate_ += turnAccelerationNow_ * dt;
}

Vec2 PathPlanner::sprintCenter(size_t legIndex) const {
    const Vec2& normal = footStatuses_[legIndex].stepAreaCenter;
    const bool middle = std::abs(normal.y) < 1.f;
    const Vec2 wide{std::copysign(middle ? sprintMiddleDistance : sprintCornerSide, normal.x),
                    middle ? 0.f : std::copysign(sprintCornerAhead, normal.y)};
    const float share = std::clamp((bodyVelocity_.length() - maxRobotSpeedCmPerSec) / (sprintSpeed - maxRobotSpeedCmPerSec), 0.f, 1.f);
    return normal + (wide - normal) * share;
}

bool PathPlanner::updateSprint(const Vec2& directionInput, float turningInput, float dt) {
    const bool wanted = sprintRequested && !returnToZeroRequested_ && robot_.Body.position.z >= sprintMinHeight
                        && directionInput.length() > 0.01f;
    // Stand taller for as long as the button is held. While the feet step, the body is never too low to lift
    // them and never so high that the legs are stretched
    const bool stepping = comingDown_ || !returnToZeroRequested_ || pickNextResetGroup() != -1
                          || std::any_of(footStatuses_.begin(), footStatuses_.end(), [](const FootStatusInternal& foot) {
                                 return foot.state == FootState::Lifted;
                             });
    robot_.Body.raisedHeight = sprintRequested ? sprintHeight : stepping ? robot_.Body.walkingHeight : 0.f;
    robot_.Body.loweredHeight = stepping ? robot_.Body.maxWalkingHeight : robot_.Body.maxHeight;
    if (!sprinting_) {
        // Take over from the walk cycle when all feet stand and the body is straight again after a look
        const bool straight = std::abs(robot_.Body.headingDeg) < 3.f && std::abs(robot_.Body.tiltPolarDeg) < 3.f;
        const bool allStand = std::all_of(footStatuses_.begin(), footStatuses_.end(), [](const FootStatusInternal& foot) {
            return foot.state == FootState::Grounded && foot.currentPosition.z <= 0.01f;
        });
        if (!wanted || !allStand || !straight || dt <= 0.f) return false;
        sprinting_ = true;
        // The three feet that stand further back lift first
        float lead = 0.f;  // how far legs 0, 2, 4 stand ahead of legs 1, 3, 5
        for (size_t i = 0; i < kNumLegs; ++i) {
            const FootStatusInternal& foot = footStatuses_[i];
            const Vec2 ahead{foot.currentPosition.x - foot.stepAreaCenter.x, foot.currentPosition.y - foot.stepAreaCenter.y};
            lead += (i % 2 ? -1.f : 1.f) * (ahead.x * directionInput.x + ahead.y * directionInput.y);
        }
        sprintPhase_ = lead >= 0.f ? 0.f : 0.5f;
    }

    // --- 1) Body speed: the sprint speed, or down to the walk before handing back ---
    Vec2 velocity = commandedVelocity_;
    float turn = commandedTurn_;
    if (wanted) {
        // Slower the further the stick points to the side
        const Vec2 effort{directionInput.x / sprintSideSpeed, directionInput.y / sprintSpeed};
        const float topSpeed = directionInput.length() / effort.length();
        velocity = directionInput * topSpeed;
        turn = turningInput * maxRobotSteeringDeltaDegperSec;
        float fastest = 0.f;  // in a curve the outer feet move faster, so slow down to spare them
        for (size_t i = 0; i < kNumLegs; ++i) fastest = std::max(fastest, velocityAtFoot(i, velocity, turn).length());
        const float scale = std::min(1.f, topSpeed / std::max(fastest, 0.001f));
        velocity = velocity * scale;
        turn *= scale;
    }
    approachBodyMotion(velocity, turn, sprintAcceleration, sprintTurnAcceleration, dt);

    // --- 2) Move the feet on a fixed beat: legs 0, 2, 4 and legs 1, 3, 5 take turns ---
    sprintPhase_ = std::fmod(sprintPhase_ + dt / sprintStepTime, 1.f);
    const float swingTime = (1.f - sprintGroundShare) * sprintStepTime;
    const PlaneMotion ground(-turnRate_ * dt, bodyVelocity_ * -dt);
    const float halfStep = sprintGroundShare * sprintStepTime / 2.f;  // s the body needs to pass over half a step
    const PlaneMotion ahead(turnRate_ * halfStep, bodyVelocity_ * halfStep);
    // Back at walking speed after a sprint, no foot lifts any more, so that the walk can take over
    const bool ending = !wanted && bodyVelocity_.length() <= std::max(maxRobotSpeedCmPerSec, commandedVelocity_.length()) + 1.f;
    bool allStand = true;
    for (size_t i = 0; i < kNumLegs; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        const Vec2 position{foot.currentPosition.x, foot.currentPosition.y};
        const float phase = std::fmod(sprintPhase_ + (i % 2 ? 0.5f : 0.f), 1.f);
        const float time = (phase - sprintGroundShare) * sprintStepTime;  // s since the foot lifted
        Vec2 target = ground.apply(position);
        float height = 0.f;
        if (time >= 0.f && (foot.state == FootState::Lifted || (time < dt && !ending))) {
            if (foot.state == FootState::Grounded) foot.liftOffPosition = position;
            foot.state = FootState::Lifted;
            foot.landingTarget = ahead.apply(sprintCenter(i));
            // Leaves and meets the ground at the speed of the ground, and swings evenly in between
            const Vec2 back = velocityAtFoot(i, bodyVelocity_, turnRate_) * -1.f;
            const float ramp = sprintTurnaroundTime, clear = sprintClearTime, settle = sprintSettleTime;
            const float left = swingTime - time, total = swingTime - clear - settle - ramp;
            const Vec2 swing = (foot.landingTarget - foot.liftOffPosition - back * (clear + settle + ramp)) * (1.f / total);
            const auto rampedTime = [&](float t, float wait) {  // s of swinging in the first t s, when it waits first
                const float t1 = std::clamp(t - wait, 0.f, ramp), t2 = std::max(0.f, t - wait - ramp);
                return t1 * t1 / (2.f * ramp) + t2;
            };
            const float done = time < left ? rampedTime(time, clear) : total - rampedTime(left, settle);
            target = foot.liftOffPosition + swing * done + back * (time - done);
            // Up and down with an even start and end
            const float rise = std::clamp(std::min(time / sprintLiftTime, left / sprintLowerTime), 0.f, 1.f);
            height = sprintStepHeight * rise * rise * (3.f - 2.f * rise);
        } else {
            foot.state = FootState::Grounded;
        }
        allStand = allStand && foot.state == FootState::Grounded;
        foot.planarVelocity = (target - position) * (1.f / dt);
        foot.desiredTarget = Vec3{target.x, target.y, height};
    }

    // --- 3) Hand back to the walk cycle, once all feet stand ---
    if (ending && allStand) {
        sprinting_ = false;
        distanceSinceLift_ = 1e6f;  // the walk starts with a step at once
        for (auto& foot : footStatuses_) foot.verticalSpeed = 0.f;
    }
    return true;
}

void PathPlanner::moveGroundedFeet(float dt) {
    // The feet move opposite to the body: turned around its origin, then shifted
    const PlaneMotion motion(-turnRate_ * dt, bodyVelocity_ * -dt);
    for (auto& foot : footStatuses_) {
        if (foot.state == FootState::Lifted && foot.clearOfGround) continue;
        if (foot.state == FootState::Grounded) foot.stepProgress = 0.f;

        Vec2 position{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 target = motion.apply(position);

        // Hold the foot within 120% of the step area radius
        Vec2 offset = target - foot.stepAreaCenter;
        float maxRadius = std::max(stepRadius_ * 1.2f, (position - foot.stepAreaCenter).length());
        if (offset.length() > maxRadius) target = foot.stepAreaCenter + offset.normalized() * maxRadius;

        foot.desiredTarget.x = target.x;
        foot.desiredTarget.y = target.y;
    }
}

void PathPlanner::limitSwing(float dt) {
    if (dt <= 0.f) return;
    for (auto& foot : footStatuses_) {
        Vec2 current{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 velocity = (Vec2{foot.desiredTarget.x, foot.desiredTarget.y} - current) * (1.f / dt);

        if (foot.state == FootState::Lifted && foot.clearOfGround) {
            // Slow down in time to stop at the target
            float speedLimit = std::min(maxSwingSpeed, 5.f + std::sqrt(2.f * swingAcceleration * (foot.landingTarget - current).length()));
            if (velocity.length() > speedLimit) velocity = velocity.normalized() * speedLimit;

            Vec2 change = velocity - foot.planarVelocity;
            float maxChange = swingAcceleration * dt;
            if (change.length() > maxChange) velocity = foot.planarVelocity + change.normalized() * maxChange;

            foot.desiredTarget.x = current.x + velocity.x * dt;
            foot.desiredTarget.y = current.y + velocity.y * dt;
        }
        foot.planarVelocity = velocity;  // grounded feet too, so a lifted foot starts from their speed
    }
}

float PathPlanner::liftedDistanceToGo() const {
    float distance = 0.f;
    for (const auto& foot : footStatuses_) {
        if (foot.state != FootState::Lifted) continue;
        distance = std::max(distance, (foot.landingTarget - Vec2{foot.currentPosition.x, foot.currentPosition.y}).length());
    }
    return distance;
}

void PathPlanner::computeFootHeights(float deltaTimeSeconds) {
    // In a turn the feet of a group make steps of different length. They all lift and land by the
    // longest one, so a foot with a short step does not come down early and drag over the ground.
    const float distToTarget = liftedDistanceToGo();

    for (size_t i = 0; i < robot_.legCount_; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        float currentHeight = foot.currentPosition.z;

        // Decide desired target height based on distance
        float desiredHeight = 0.f;

        if (foot.state == FootState::Lifted) {
            // If foot is lifted, desired height grows with distance but maxes at stepHeight
            // The farther from target, the higher the foot should lift (up to stepHeight)
            desiredHeight = reachableLift(i, std::min(distToTarget, stepHeight));
            if (currentHeight >= std::min(clearHeight, desiredHeight) - 0.01f) foot.clearOfGround = true;
        } else {
            // Foot on ground → desired height is zero
            desiredHeight = 0.f;
        }

        // Move towards desiredHeight, never faster than the foot can still brake from. Close to the
        // ground it keeps to touchdownSpeed, so its load changes gradually.
        float heightDiff = desiredHeight - currentHeight;
        bool landing = desiredHeight < softZone;
        float brakeDistance = landing ? std::max(0.f, currentHeight - softZone) : std::abs(heightDiff);
        float arrivalSpeed = landing ? touchdownSpeed : 0.f;
        float speedLimit = std::sqrt(arrivalSpeed * arrivalSpeed + 2.f * verticalAcceleration * brakeDistance);
        if (heightDiff > 0.f && currentHeight < softZone) speedLimit = touchdownSpeed;  // lifting off
        float wantedSpeed = std::copysign(std::min(speedLimit, maxVerticalSpeed), heightDiff);
        float maxSpeedChange = verticalAcceleration * deltaTimeSeconds;
        foot.verticalSpeed += std::clamp(wantedSpeed - foot.verticalSpeed, -maxSpeedChange, maxSpeedChange);

        float change = foot.verticalSpeed * deltaTimeSeconds;
        if (std::abs(change) >= std::abs(heightDiff) && change * heightDiff >= 0.f) {
            foot.desiredTarget.z = desiredHeight;  // arrived
            if (desiredHeight <= 0.f) foot.verticalSpeed = 0.f;
        } else {
            foot.desiredTarget.z = std::max(0.f, currentHeight + change);
        }
    }
}



Vec3 PathPlanner::smoothFootPosition(size_t legIndex, size_t count) const {
    Vec3 sum = {0.f, 0.f, 0.f};
    for (size_t i = 0; i < count; ++i) {
        const Vec3& position = recentPositions_[legIndex][(recentIndex_ + kMaxSmoothing - i) % kMaxSmoothing];
        sum.x += position.x;
        sum.y += position.y;
        sum.z += position.z;
    }
    return {sum.x / count, sum.y / count, sum.z / count};
}

void PathPlanner::pushTargetsToRobot(float dt) {
    // Average over the time the swing acceleration needs to build up with footJerk
    const float ticks = dt > 0.f ? swingAcceleration / footJerk / dt : 1.f;
    const size_t count = static_cast<size_t>(std::clamp(std::round(ticks), 1.f, float(kMaxSmoothing)));
    recentIndex_ = (recentIndex_ + 1) % kMaxSmoothing;
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        FootStatusInternal& foot = footStatuses_[i];


        Vec3 footTarget3d = {
            foot.desiredTarget.x,
            foot.desiredTarget.y,
            foot.desiredTarget.z
        };

        recentPositions_[i][recentIndex_] = footTarget3d;
        if (!recentFilled_) recentPositions_[i].fill(footTarget3d);  // the first time there is no past yet
        robot_.setFootTarget(i, smoothFootPosition(i, count));
        foot.currentPosition = foot.desiredTarget;
    }
    recentFilled_ = true;
}

float PathPlanner::bodyFootSpeed() const {
    float speed = 0.f;
    for (size_t i = 0; i < kNumLegs; ++i) speed = std::max(speed, velocityAtFoot(i, bodyVelocity_, turnRate_).length());
    return speed;
}

float PathPlanner::descentLead() const {
    return bodyFootSpeed() * descentTime;
}

float PathPlanner::swingRoom() const {
    return std::max(0.5f, groundedDistanceToBackEdge(*currentWalkCycle_) - bodyFootSpeed() * landingTime);
}

void PathPlanner::stepPathLogic(float dt) {
    if (!currentWalkCycle_) return;  // Safety check

    // How far the fastest foot moves over the ground in this tick, and how far a lifted foot may move
    const float footIncrement = commandedFootSpeed_ * dt;
    const float maxLiftedLegIncrement = maxRobotSpeedCmPerSec * dt * currentWalkCycle_->liftedSpeedMultiplier_;

    // Compute distance to back edge for each group using currentWalkCycle_
    computeDistanceToBackEdgePerGroup(*currentWalkCycle_);
    returnToZeroSpacingDistance = currentWalkCycle_->positionThreshold_;

    // Time since the last foot came down
    bool allFeetDown = std::all_of(footStatuses_.begin(), footStatuses_.end(), [](const FootStatusInternal& foot) {
        return foot.state == FootState::Grounded && foot.currentPosition.z <= 0.01f;
    });
    allFeetDownTime_ = allFeetDown ? allFeetDownTime_ + dt : 0.f;

    for (auto& foot : footStatuses_) foot.airTime = foot.state == FootState::Lifted ? foot.airTime + dt : 0.f;
    updateFootStateTransitionsByGroup();

    // --- 0) The body moves over the grounded feet, also while it is still braking after a stop ---
    updateBodyMotion(dt);
    moveGroundedFeet(dt);
    distanceSinceLift_ += bodyFootSpeed() * dt;

    // --- 1) Where the lifted feet are going: the center when idle, otherwise ahead along the curve ---
    const PlaneMotion ahead = motionAhead(landingLead_ + descentLead());
    for (size_t i = 0; i < kNumLegs; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        if (foot.state != FootState::Lifted) continue;
        foot.landingTarget = returnToZeroRequested_ ? foot.stepAreaCenter : ahead.apply(foot.stepAreaCenter);
    }
    const float distanceToGo = liftedDistanceToGo();

    // --- 2) Move the lifted feet ---
    // Time the swing so that the group lands at the front as the feet on the ground reach the back
    float maxStep = footIncrement * currentWalkCycle_->liftedSpeedMultiplier_;
    legSpeedFactor_ = 1.f;
    if (returnToZeroRequested_) {
        maxStep = maxLiftedLegIncrement / 3;
    } else if (distanceToGo > 0.f) {
        float neededStep = distanceToGo * footIncrement / swingRoom();
        maxStep = std::max({maxStep, neededStep, minSwingSpeed * dt});
        // The servos cannot swing a leg any faster: from the next tick on the body waits for it
        float fastestStep = maxSwingSpeed * dt;
        if (quickSteps_) maxStep = std::max(maxStep, fastestStep);
        if (neededStep > fastestStep) legSpeedFactor_ = fastestStep / neededStep;
    }

    // Every foot covers the same share of its step, so that the group arrives together
    const float share = distanceToGo > maxStep ? maxStep / distanceToGo : 1.f;
    for (auto& foot : footStatuses_) {
        // A foot that still carries weight moves with the ground, or it would drag the body back
        if (foot.state != FootState::Lifted || !foot.clearOfGround) continue;

        Vec2 toTarget = foot.landingTarget - Vec2{foot.currentPosition.x, foot.currentPosition.y};
        foot.desiredTarget.x += toTarget.x * share;
        foot.desiredTarget.y += toTarget.y * share;
        foot.stepProgress = distanceToGo < currentWalkCycle_->positionThreshold_ ? 1.f : std::max(foot.stepProgress, share);
    }

    limitSwing(dt);
    computeFootHeights(dt);  // Update foot heights based on the distance to go
}

bool PathPlanner::isOverdue(const std::vector<size_t>& group) const {
    return std::any_of(group.begin(), group.end(), [this](size_t legIndex) { return footStatuses_[legIndex].airTime > maxAirTime; });
}

void PathPlanner::updateFootStateTransitionsByGroup() {
    if (!currentWalkCycle_) return;  // Safety check

    const auto& legGroups = currentWalkCycle_->getLegGroups();

    bool anyGroupLifted = false;

    // Step 0.8: Ground groups returning to zero
    // Check if legs returning to center are ready to ground
    if (returnToZeroRequested_) {
        for (size_t groupIndex = 0; groupIndex < legGroups.size(); ++groupIndex) {
            const auto& group = legGroups[groupIndex];
            bool groupIsLifted = false;
            bool allWithinCenterThreshold = true;

            for (size_t legIndex : group) {
                const FootStatusInternal& foot = footStatuses_[legIndex];
                if (foot.state == FootState::Lifted) {
                    
                    anyGroupLifted = true;

                    groupIsLifted = true;
                    Vec2 pos{foot.currentPosition.x, foot.currentPosition.y};
                    Vec2 center = foot.stepAreaCenter;
                    float dist = (pos - center).length();
                    // Closer than the distance that makes a foot step back, or it would keep stepping
                    if (dist > std::min(stepRadius_ * 0.1f, currentWalkCycle_->positionThreshold_ * 0.5f)) {
                        allWithinCenterThreshold = false;
                        break;
                    }
                }
            }

            if (groupIsLifted && (allWithinCenterThreshold || isOverdue(group))) {
                //std::cout << "[Grounding - ReturnToZero] Grounding group " << groupIndex << " (all feet near center)\n";
                for (size_t legIndex : group) {
                    footStatuses_[legIndex].state = FootState::Grounded;
                    footStatuses_[legIndex].stepProgress = 0.f;
                }
            }
        }
    }


    // Step 1: Process groups with lifted legs for grounding
    if (!returnToZeroRequested_){
    for (const auto& group : legGroups) {
        bool hasLiftedLeg = false;
        for (size_t legIndex : group) {
            if (footStatuses_[legIndex].state == FootState::Lifted) {
                hasLiftedLeg = true;
                break;
            }
        }
        if (!hasLiftedLeg) continue;

        anyGroupLifted = true;

        // The group lands together, once its last foot has arrived. Shorter steps must arrive more exactly.
        bool allLiftedLegsArrived = true;
        for (size_t legIndex : group) {
            const FootStatusInternal& foot = footStatuses_[legIndex];
            if (foot.state != FootState::Lifted) continue;
            Vec2 toTarget = foot.landingTarget - Vec2{foot.currentPosition.x, foot.currentPosition.y};
            float stepShare = std::max(0.2f, foot.stepAreaVector.length() / stepRadius_);
            if (toTarget.length() >= arrivalDistance * stepShare) allLiftedLegsArrived = false;
        }

        if (allLiftedLegsArrived || isOverdue(group)) {
            // Ground all lifted legs in the group by resetting their currentPosition to zero
            for (size_t legIndex : group) {
                FootStatusInternal& foot = footStatuses_[legIndex];
                if (foot.state == FootState::Lifted || foot.state == FootState::Grounded) {
                    foot.state = FootState::Grounded;
                    foot.stepProgress = 0.f;
                }
            }
        }
    }
    }

    // Step 2: Only run if no group currently has lifted legs
    if (anyGroupLifted) {
        return; // Wait for all lifted legs to ground before lifting new group
    }

    // "Grounded" feet may still be on their way down. Let them land and take over the weight
    // before the feet carrying the robot are lifted.
    if (allFeetDownTime_ < loadTransferTime) {
        return;
    }

    // Step 3: if no groups are lifted, change to the next requested walk cycle
    if (nextWalkCycle_) {
        currentWalkCycle_ = nextWalkCycle_;
    }

    bool liftNextGroup = false;

    if (returnToZeroRequested_) {
        int resetGroup = pickNextResetGroup();
        if (resetGroup == -1) {
            //std::cout << "[ReturnToZero] Completed return-to-zero, resuming normal walk\n";
            requestReturnToZero(false);
            return;
        }
        liftNextGroup = true;
        currentWalkCycle_->optimalLiftedGroupIndex_ = resetGroup;
    } else {
        // Step 4: Select the next group to lift based on distance to back edge
        selectNextGroupToLift();
        liftNextGroup = isTimeToLift();
    }

    if (liftNextGroup) {
        size_t liftGroupIndex = currentWalkCycle_->optimalLiftedGroupIndex_;  // or minDistToBackGroupIndex_

        currentWalkCycle_->lastLiftedGroupIndex_ = liftGroupIndex;
        distanceSinceLift_ = returnToZeroRequested_ ? 1e6f : 0.f;  // a new walk starts with a step at once
        // Land as far ahead as the spacing between the groups asks for, at most at the edge
        landingLead_ = std::min(getSynchronizedLead(*currentWalkCycle_), stepRadius_);
        const PlaneMotion ahead = motionAhead(landingLead_ + descentLead());
        const auto& group = currentWalkCycle_->getLegGroups()[liftGroupIndex];
        //std::cout << "[Lift] Lifting group " << liftGroupIndex << " legs: ";
        
        for (size_t legIndex : group) {
            // std::cout << legIndex << " ";
            FootStatusInternal& foot = footStatuses_[legIndex];
            foot.state = FootState::Lifted;
            foot.stepProgress = 0.f;
            foot.clearOfGround = false;
            foot.landingTarget = returnToZeroRequested_ ? foot.stepAreaCenter : ahead.apply(foot.stepAreaCenter);
        }
        // std::cout << std::endl;
    } else {
        // If no group is ready to lift, just return
        return;
    }
}


float PathPlanner::liftSpacing() const {
    // Until a group lifts again, the body moves over the whole step area and on during the group's own step
    float longest = 0.f;
    for (const auto& group : currentWalkCycle_->getLegGroups()) longest = std::max(longest, groupStepTime(group));
    return (stepRadius_ * 2.f + commandedFootSpeed_ * longest) / currentWalkCycle_->getLegGroups().size();
}

bool PathPlanner::isTimeToLift() {
    // Lift the groups at even distances. Then the feet that carry the robot stand around the middle of their
    // step areas while the others swing, and share the weight evenly.
    const float spacing = liftSpacing();
    quickSteps_ = false;
    if (distanceSinceLift_ >= spacing) return true;

    // Lift earlier when a group reaches the back edge, or when a group further back in the queue would
    // not have room left when its turn comes.
    const auto& distances = currentWalkCycle_->distToEdgePerGroup;
    std::array<std::pair<float, size_t>, kNumLegs> queue{};  // on the stack, so no memory is allocated
    for (size_t i = 0; i < distances.size(); ++i) queue[i] = {distances[i], i};
    std::sort(queue.begin(), queue.begin() + distances.size());

    float roomNeeded = commandedFootSpeed_ * liftOffTime;
    for (size_t i = 0; i < distances.size(); ++i) {
        const auto& [distance, group] = queue[i];
        if (distance < roomNeeded) return true;
        // Not spread out yet, as at the start of a walk when all feet are at their center: step quickly and
        // without pause, or the last groups run out of room and the body has to wait for them. With only two
        // groups this does not happen
        if (distances.size() > 2 && distance < i * spacing - rhythmTolerance) {
            quickSteps_ = true;
            return true;
        }
        roomNeeded += queueShare * commandedFootSpeed_ * groupStepTime(currentWalkCycle_->getLegGroups()[group]);
    }
    return false;
}

void PathPlanner::selectNextGroupToLift() {
    if (!currentWalkCycle_) return;

    const auto& legGroups = currentWalkCycle_->getLegGroups();
    const auto& distances = currentWalkCycle_->distToEdgePerGroup;

    if (distances.empty() || legGroups.empty()) return;

    size_t numGroups = legGroups.size();

    // Use prime candidate computed by computeDistanceToBackEdgePerGroup
    size_t primeCandidate = currentWalkCycle_->minDistToBackGroupIndex_;

    // Find prime canndidate within 1 or -1 of last lifted group index
    size_t lastLiftedGroup = currentWalkCycle_->lastLiftedGroupIndex_;
    
    float adjacentMinDist = distances[lastLiftedGroup];
    size_t adjacentPrimeCandidate = lastLiftedGroup;

    // Check adjacent groups
    size_t nextGroup = (lastLiftedGroup + 1) % numGroups;
    size_t prevGroup = (lastLiftedGroup + numGroups - 1) % numGroups;


    if (distances[nextGroup] < adjacentMinDist) {
        adjacentMinDist = distances[nextGroup];
        adjacentPrimeCandidate = nextGroup;
    }

    if (distances[prevGroup] < adjacentMinDist) {
        adjacentMinDist = distances[prevGroup];
        adjacentPrimeCandidate = prevGroup;
    }

    // Update the optimal lifted group index to adjacent candidate
    // currentWalkCycle_->optimalLiftedGroupIndex_ = adjacentPrimeCandidate; // Test without cyclical behavior for now and check repports
    // The groups take turns in the order of the walk cycle, which keeps the rhythm even. Only when the group
    // with the least room could not wait for that step, it goes first, for example after a change of direction.
    const float stepDistance = commandedFootSpeed_ * (liftOffTime + groupStepTime(legGroups[nextGroup]));
    currentWalkCycle_->optimalLiftedGroupIndex_ = distances[primeCandidate] > stepDistance ? nextGroup : primeCandidate;


    currentWalkCycle_->minDistToBackGroupIndex_ = primeCandidate;
    if (primeCandidate != adjacentPrimeCandidate) {
        // Repport non cyclical group change
        //std::cout << "PathPlanner: Non cyclical switching to group " << primeCandidate
        //          << " with min distance " << distances[primeCandidate]
        //          << " (adjacent candidate was " << adjacentPrimeCandidate
        //          << " with distance " << distances[adjacentPrimeCandidate] << ")" << std::endl;
    }
}




// How far ahead of its center (cm) the most forward grounded group stands, along its own path.
// Feet that move slower in a turn make shorter steps, so this is given for the fastest foot.
float PathPlanner::computeMaxDistanceAlongStep() const {
    float maxDistance = -stepRadius_;
    for (const auto& group : currentWalkCycle_->getLegGroups()) {
        float along = 0.f, weight = 0.f;
        for (size_t legIndex : group) {
            const auto& foot = footStatuses_[legIndex];
            if (foot.state != FootState::Grounded) continue;  // Skip lifted feet

            Vec2 offset = Vec2{foot.currentPosition.x, foot.currentPosition.y} - foot.stepAreaCenter;
            along  += offset.x * foot.stepAreaVector.x + offset.y * foot.stepAreaVector.y;
            weight += foot.stepAreaVector.x * foot.stepAreaVector.x + foot.stepAreaVector.y * foot.stepAreaVector.y;
        }
        // Average share of a full step the group is ahead. Feet that hardly move hardly count.
        if (weight > 0.001f) maxDistance = std::max(maxDistance, along / std::max(weight, 0.01f * stepRadius_ * stepRadius_) * stepRadius_);
    }
    return maxDistance;
}

// How far ahead of its center (cm) the next group must land to keep the spacing of the walk cycle
float PathPlanner::getSynchronizedLead(const WalkCycle& walkCycle) const {
    // Advance the position by a fraction (fractionAhead) of the step diameter (2 * radius)
    return std::max(0.f, computeMaxDistanceAlongStep() + stepRadius_ * 2 * walkCycle.fractionAhead_);
}


void PathPlanner::computeDistanceToBackEdgePerGroup(WalkCycle& walkCycle) {
    const auto& legGroups = walkCycle.getLegGroups();
    walkCycle.distToEdgePerGroup.clear();
    walkCycle.distToEdgePerGroup.resize(legGroups.size());

    float globalMinDistance = std::numeric_limits<float>::max();
    size_t minDistToBackGroupIndex = 0;

    for (size_t groupIndex = 0; groupIndex < legGroups.size(); ++groupIndex) {
        float minDistanceToBackEdge = std::numeric_limits<float>::max();

        for (size_t legIndex : legGroups[groupIndex]) {
            const auto& foot = footStatuses_[legIndex];

            // Vector from step center to foot position
            Vec2 offsetFromCenter = Vec2{foot.currentPosition.x, foot.currentPosition.y} - foot.stepAreaCenter;

            // Split it along and across the foot's own stepAreaVector (direction vector)
            Vec2 stepDir = foot.stepAreaVector.normalized();
            float along = offsetFromCenter.x * stepDir.x + offsetFromCenter.y * stepDir.y;
            float x = offsetFromCenter.x * stepDir.y - offsetFromCenter.y * stepDir.x;

            float distanceToBackEdge;
            if (std::abs(x) > stepRadius_) {
                // Outside lateral radius, treat as negative distance
                distanceToBackEdge = -(std::abs(x) - stepRadius_);
            } else {
                // Half circle edge at this X
                float edge = std::sqrt(stepRadius_ * stepRadius_ - x * x);

                // In a turn the feet make steps of different length. Measure each foot against its own
                // step, so that all groups take turns in the same order as when walking straight.
                float stepShare = std::clamp(foot.stepAreaVector.length() / stepRadius_, 0.1f, 1.f);
                distanceToBackEdge = edge + along / stepShare;
            }

            if (distanceToBackEdge < minDistanceToBackEdge) {
                minDistanceToBackEdge = distanceToBackEdge;
            }
        }

        walkCycle.distToEdgePerGroup[groupIndex] = minDistanceToBackEdge;

        if (minDistanceToBackEdge < globalMinDistance) {
            globalMinDistance = minDistanceToBackEdge;
            minDistToBackGroupIndex = groupIndex;
        }
    }

    // Store the index in WalkCycle (make sure you have this member)
    walkCycle.minDistToBackGroupIndex_ = minDistToBackGroupIndex;
}


float PathPlanner::computeMaxDistanceToTargetInGroup(size_t groupIndex) const {
    if (!currentWalkCycle_) return 0.f;  // Safety check

    const auto& legGroups = currentWalkCycle_->getLegGroups();

    if (groupIndex >= legGroups.size()) return 0.f;  // Out of bounds safety

    const auto& group = legGroups[groupIndex];

    float maxDistance = 0.f;

    for (size_t legIndex : group) {
        const auto& foot = footStatuses_[legIndex];

        Vec2 currentPos{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 targetPos{foot.stepAreaTarget.x, foot.stepAreaTarget.y};

        float dist = (targetPos - currentPos).length();

        if (dist > maxDistance) {
            maxDistance = dist;
        }
    }

    return maxDistance;
}


void PathPlanner::printDebugStatus() const {
    std::cout << "PathPlanner Debug Status:" << std::endl;
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        const auto& foot = footStatuses_[i];

        // Distance to target (currentPosition to stepAreaTarget)
        Vec2 currentPos{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 targetPos = foot.stepAreaTarget;
        float distToTarget = (targetPos - currentPos).length();

        // Optionally compute distanceToBackEdge per leg (simplified)
        // For now just print the group min distance from WalkCycle
        float distToBackEdge = 0.f;
        if (currentWalkCycle_) {
            const auto& legGroups = currentWalkCycle_->getLegGroups();
            for (size_t groupIndex = 0; groupIndex < legGroups.size(); ++groupIndex) {
                if (std::find(legGroups[groupIndex].begin(), legGroups[groupIndex].end(), i) != legGroups[groupIndex].end()) {
                    distToBackEdge = currentWalkCycle_->distToEdgePerGroup[groupIndex];
                    break;
                }
            }
        }

        std::cout << " Leg " << i
                  << ": stepAreaCenter=(" << foot.stepAreaCenter.x << "," << foot.stepAreaCenter.y << ")"
                  << " stepAreaTarget=(" << foot.stepAreaTarget.x << "," << foot.stepAreaTarget.y << ")"
                  << " landingTarget=(" << foot.landingTarget.x << "," << foot.landingTarget.y << ")"
                  << " distToBackEdge=" << distToBackEdge
                  << " distToTarget=" << distToTarget
                  << std::endl;
    }
}

void PathPlanner::requestReturnToZero(bool enabled) {
    if (returnToZeroRequested_ == enabled) return;  // No change
    returnToZeroRequested_ = enabled;
}

bool PathPlanner::needsReset(size_t legIndex) const {
    const auto& foot = footStatuses_[legIndex];
    if (foot.state == FootState::Lifted) return false;  // we're already moving this one

    Vec2 footPos{foot.currentPosition.x, foot.currentPosition.y};
    Vec2 center = foot.stepAreaCenter;
    float dist = (footPos - center).length();
    /*
    std::cout << "[ResetCheck] Leg " << legIndex
          << " | State: " << (int)footStatuses_[legIndex].state
          << " | Position: (" << foot.currentPosition.x << ", " << foot.currentPosition.y << ")"
          << " | Center: (" << center.x << ", " << center.y << ")"
          << " | DistToCenter: " << dist << std::endl;
    */

    return dist > (stepRadius_ * 0.05f);
}


bool PathPlanner::isStanding() const {
    if (sprinting_ || followedDirection_.length() > 0.01f || std::abs(followedTurning_) > 0.01f) return false;
    if (bodyVelocity_.length() > 0.1f || std::abs(turnRate_) > 0.1f) return false;
    return allFeetDownTime_ > 0.1f && pickNextResetGroup() == -1;
}


int PathPlanner::pickNextResetGroup() const {
    if (!currentWalkCycle_) return -1;

    const auto& groups = currentWalkCycle_->getLegGroups();
    int bestGroup = -1;
    // Lift the group that is furthest out first: far under the body its knees carry the most
    float bestMinDist = 0.f;

    //std::cout << "[PickResetGroup] Checking groups...\n";

    for (size_t i = 0; i < groups.size(); ++i) {
        float groupMinDist = std::numeric_limits<float>::max();
        bool groupNeedsReset = false;

        //std::cout << "  Group " << i << ":\n";

        for (size_t legIndex : groups[i]) {
            const auto& foot = footStatuses_[legIndex];

            if (foot.state == FootState::Lifted) {
                //std::cout << "    Leg " << legIndex << " is lifted, skipping\n";
                continue;
            }

            Vec2 footPos{foot.desiredTarget.x, foot.desiredTarget.y};
            Vec2 center = foot.stepAreaCenter;
            float dist = (footPos - center).length();
            bool needs = dist > returnToZeroSpacingDistance;

            //std::cout << "    Leg " << legIndex
                      //<< " | Pos=(" << footPos.x << "," << footPos.y << ")"
                      //<< " | Center=(" << center.x << "," << center.y << ")"
                      //<< " | Dist=" << dist
                      //<< " | NeedsReset=" << (needs ? "YES" : "no") << "\n";

            if (needs) {
                groupNeedsReset = true;
                groupMinDist = std::min(groupMinDist, dist);
            }
        }

        if (groupNeedsReset) {
            //std::cout << "    → Group " << i << " needs reset (minDist=" << groupMinDist << ")\n";
            if (groupMinDist > bestMinDist) {
                bestMinDist = groupMinDist;
                bestGroup = static_cast<int>(i);
            }
        } else {
            //std::cout << "    → Group " << i << " does NOT need reset\n";
        }
    }

    if (bestGroup == -1) {
        //std::cout << "[PickResetGroup] No group needs reset.\n";
    } else {
        //std::cout << "[PickResetGroup] Selected group " << bestGroup << " (minDist=" << bestMinDist << ")\n";
    }

    return bestGroup;
}



