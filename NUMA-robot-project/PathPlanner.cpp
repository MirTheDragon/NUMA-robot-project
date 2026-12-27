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

    // Initialize your walk cycles somewhere (or inject them)
    static WalkCycle walkCycle3Set({ {0, 2, 4}, {1, 3, 5} }, 1.f, 2.0f, 1.0f);
    static WalkCycle walkCycle2Set({ {0, 3}, {1, 4}, {2, 5} }, 3.f, 2.0f, 0.5f);
    static WalkCycle walkCycle1Set({ {0}, {1}, {2}, {3}, {4}, {5} }, 6.f, 3.0f, 0.2f);

    // Set a default walk cycle
    currentWalkCycle_ = &walkCycle3Set;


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


void PathPlanner::update(const Vec2& directionInput, float turningInput, float deltaTimeSeconds) {
    // Turning on the spot is walking too: only center the feet when both sticks are idle
    const bool idle = directionInput.length() <= 0.01f && std::abs(turningInput) <= 0.01f;
    if (idle) {
        if (!returnToZeroRequested_) {
            std::cout << "[ReturnToZero] Activating return-to-zero mode (joystick idle)" << std::endl;
        }
        requestReturnToZero(true);
    }

    if (!idle) {
        if (returnToZeroRequested_) {
            std::cout << "[ReturnToZero] Cancelling return-to-zero mode (joystick active)" << std::endl;
        }
        requestReturnToZero(false);
    }


    // Update step centers based on leg angle and robot heading (XY only)
    // float headingRad = robot_.Body.headingDeg * M_PI / 180.f;
    float headingRad = 0; // Added for stabilized heading, condition for updating heading
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        updateStepAreaCenter(i, headingRad);
    }

    // Update desired foot XY targets based on joystick and turning input
    updateCommandedMotion(directionInput, turningInput);
    updateStepRadius(deltaTimeSeconds);
    updateStepAreaTargets();

    // Update foot states and progress
    stepPathLogic(deltaTimeSeconds);

    // Push 3D foot targets (including height) to robot controller
    pushTargetsToRobot();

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

void PathPlanner::updateCommandedMotion(const Vec2& directionInput, float turningInput) {
    commandedVelocity_ = directionInput * maxRobotSpeedCmPerSec;
    commandedTurn_ = turningInput * maxRobotSteeringDeltaDegperSec;

    commandedFootSpeed_ = 0.f;
    for (size_t i = 0; i < kNumLegs; ++i) {
        commandedFootSpeed_ = std::max(commandedFootSpeed_, velocityAtFoot(i, commandedVelocity_, commandedTurn_).length());
    }

    // Walking and turning add up on the outside of the curve. Slow both down equally, so the robot
    // keeps to the same curve and no foot has to move faster than in a straight walk.
    if (commandedFootSpeed_ > maxRobotSpeedCmPerSec) {
        float scale = maxRobotSpeedCmPerSec / commandedFootSpeed_;
        commandedVelocity_ = commandedVelocity_ * scale;
        commandedTurn_ *= scale;
        commandedFootSpeed_ = maxRobotSpeedCmPerSec;
    }
}

Vec2 PathPlanner::predictFootPlacement(size_t legIndex, float leadCm) const {
    const Vec2& center = footStatuses_[legIndex].stepAreaCenter;
    if (commandedFootSpeed_ < 0.001f) return center;

    // The body needs this long to pass over the lead. Move the center that far ahead along the curve.
    float seconds = leadCm / commandedFootSpeed_;
    return rotateZ(center, commandedTurn_ * seconds) + commandedVelocity_ * seconds;
}

void PathPlanner::updateStepAreaTargets() {
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        foot.stepAreaTarget = predictFootPlacement(i, stepRadius_);  // the center when idle
        if (commandedFootSpeed_ < 0.001f) continue;
        foot.stepAreaVector = foot.stepAreaTarget - foot.stepAreaCenter;
    }
}

bool PathPlanner::stepFitsReach(float radius) const {
    for (size_t i = 0; i < kNumLegs; ++i) {
        // A step runs from the front of the step area to the back, and is widest for the leg there
        for (float lead : {radius, -radius}) {
            Vec2 foot = predictFootPlacement(i, lead);
            Vec3 inBody = robot_.Body.worldToLegPlaneCoords({foot.x, foot.y, 0.f});
            if (!robot_.legs[i].canReach(inBody, hipReachToleranceDeg, kneeReachToleranceDeg)) return false;
        }
    }
    return true;
}

void PathPlanner::updateStepRadius(float dt) {
    // Asking a joint for more than its travel leaves the foot somewhere else than planned, and the
    // other legs then push against it. Shorten the steps until every leg can make them.
    float usable = stepAreaRadius_;
    while (usable > minStepRadius && !stepFitsReach(usable)) usable -= 0.5f;
    usable = std::clamp(usable, minStepRadius, stepAreaRadius_);

    // Change gradually, or feet that are halfway a step would suddenly be outside their area
    stepRadius_ += std::clamp(usable - stepRadius_, -stepRadiusRate * dt, stepRadiusRate * dt);
}

float PathPlanner::groundedReachFactor(const Vec2& moveIncrement, float turnDeg) const {
    const float maxRadius = stepRadius_ * 1.2f;  // grounded feet are held within this
    const float slowZone  = stepRadius_ * 0.2f;
    float factor = 1.f;
    for (const auto& foot : footStatuses_) {
        if (foot.state != FootState::Grounded) continue;
        Vec2 position{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 offset = position - foot.stepAreaCenter;
        Vec2 step = rotateZ(position, turnDeg) - position - moveIncrement;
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

    // Every sudden change of body speed is a jolt through the knees that carry it
    Vec2 change = wantedVelocity - bodyVelocity_;
    float maxChange = bodyAcceleration * dt;
    if (change.length() > maxChange) change = change.normalized() * maxChange;
    bodyVelocity_ += change;
    turnRate_ += std::clamp(wantedTurn - turnRate_, -turnAcceleration * dt, turnAcceleration * dt);
}

void PathPlanner::moveGroundedFeet(float dt) {
    for (auto& foot : footStatuses_) {
        if (foot.state == FootState::Lifted && foot.clearOfGround) continue;
        if (foot.state == FootState::Grounded) foot.stepProgress = 0.f;

        // The feet move opposite to the body: turned around its origin, then shifted
        Vec2 position{foot.currentPosition.x, foot.currentPosition.y};
        Vec2 target = rotateZ(position, -turnRate_ * dt) - bodyVelocity_ * dt;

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
            desiredHeight = std::min(distToTarget, stepHeight);
            if (currentHeight >= std::min(softZone, desiredHeight) - 0.01f) foot.clearOfGround = true;
        } else {
            // Foot on ground → desired height is zero
            desiredHeight = 0.f;
        }

        // Move towards desiredHeight with limited acceleration. The speed allowed at any moment is
        // the one the foot can still brake from before it arrives. Close to the ground, both on
        // the way up and down, the foot keeps to touchdownSpeed so its load changes gradually.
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



void PathPlanner::pushTargetsToRobot() {
    for (size_t i = 0; i < robot_.legCount_; ++i) {
        FootStatusInternal& foot = footStatuses_[i];


        Vec3 footTarget3d = {
            foot.desiredTarget.x,
            foot.desiredTarget.y,
            foot.desiredTarget.z
        };

        robot_.setFootTarget(i, footTarget3d);
        foot.currentPosition = foot.desiredTarget;
    }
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

    updateFootStateTransitionsByGroup();

    // --- 0) The body moves over the grounded feet, also while it is still braking after a stop ---
    updateBodyMotion(dt);
    moveGroundedFeet(dt);

    // --- 1) Where the lifted feet are going: the center when idle, otherwise ahead along the curve ---
    for (size_t i = 0; i < kNumLegs; ++i) {
        FootStatusInternal& foot = footStatuses_[i];
        if (foot.state != FootState::Lifted) continue;
        foot.landingTarget = returnToZeroRequested_ ? foot.stepAreaCenter : predictFootPlacement(i, landingLead_);
    }
    const float distanceToGo = liftedDistanceToGo();

    // --- 2) Move the lifted feet ---
    float maxStep = footIncrement * currentWalkCycle_->liftedSpeedMultiplier_;
    if (returnToZeroRequested_) maxStep = maxLiftedLegIncrement / 3;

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

    // --- 3) The body waits for the lifted legs from the next tick on ---
    // The lifted feet must be down again before the feet carrying the robot run out of room
    legSpeedFactor_ = 1.f;
    if (!returnToZeroRequested_ && distanceToGo > 0.f) {
        float bodyFootSpeed = 0.f;
        for (size_t i = 0; i < kNumLegs; ++i) {
            bodyFootSpeed = std::max(bodyFootSpeed, velocityAtFoot(i, bodyVelocity_, turnRate_).length());
        }
        float room = std::max(0.5f, groundedDistanceToBackEdge(*currentWalkCycle_) - bodyFootSpeed * landingTime);
        float neededIncrement = distanceToGo * footIncrement / room;
        if (neededIncrement > maxLiftedLegIncrement) legSpeedFactor_ = maxLiftedLegIncrement / neededIncrement;
    }

    limitSwing(dt);
    computeFootHeights(dt);  // Update foot heights based on the distance to go
}

void PathPlanner::updateFootStateTransitionsByGroup() {
    if (!currentWalkCycle_) return;  // Safety check

    float threshold = currentWalkCycle_->positionThreshold_;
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

            if (groupIsLifted && allWithinCenterThreshold) {
                std::cout << "[Grounding - ReturnToZero] Grounding group " << groupIndex << " (all feet near center)\n";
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

        // The group lands together, once its last foot has arrived. (Landing on the first foot that
        // arrived cut the steps of the others short, and made them ever shorter in a turn.)
        bool allLiftedLegsArrived = true;
        for (size_t legIndex : group) {
            const FootStatusInternal& foot = footStatuses_[legIndex];
            Vec2 toTarget = foot.landingTarget - Vec2{foot.currentPosition.x, foot.currentPosition.y};
            if (foot.state == FootState::Lifted && toTarget.length() >= threshold) allLiftedLegsArrived = false;
        }

        if (allLiftedLegsArrived) {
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
    bool liftDueToEdge = false;
    bool liftDueToSyncedStep = false;

    
    if (returnToZeroRequested_) {
        int resetGroup = pickNextResetGroup();
        if (resetGroup == -1) {
            std::cout << "[ReturnToZero] Completed return-to-zero, resuming normal walk\n";
            requestReturnToZero(false);
            return;
        } else {
            liftNextGroup = true;
            currentWalkCycle_->optimalLiftedGroupIndex_ = resetGroup;
        }
    } else {

    
    // Step 4: Select the next group to lift based on distance to back edge
    selectNextGroupToLift();

    // Spatial-based early lift: check if group is close enough to back edge, this is the standard lift condition when legs are spaced as intended
    float distToEdge = currentWalkCycle_->distToEdgePerGroup[currentWalkCycle_->optimalLiftedGroupIndex_];
    if (distToEdge < threshold) {
        liftDueToEdge = true;
        liftNextGroup = true;
        //std::cout << "[Lift] Due to edge proximity. Distance to edge: " << distToEdge 
        //          << " (threshold: " << threshold << ")\n";
    }

    // Condition based on synchronized step area vector length
    if (!liftNextGroup) {
        float syncLead = getSynchronizedLead(*currentWalkCycle_);

        if (syncLead < stepRadius_) {
            liftDueToSyncedStep = true;
            liftNextGroup = true;
            //std::cout << "[Lift] Due to synchronized step vector length being small. Length: " << syncLead << "\n";
        } else {
            float liftedSpeedMultiplier = currentWalkCycle_->liftedSpeedMultiplier_;
            if (liftedSpeedMultiplier < 0.001f) liftedSpeedMultiplier = 0.001f;
            float maxDistToTarget = computeMaxDistanceToTargetInGroup(currentWalkCycle_->optimalLiftedGroupIndex_);
            float syncStepDistanceAhead = syncLead - stepRadius_;
            float legCatchupTime = maxDistToTarget / liftedSpeedMultiplier;

            if (legCatchupTime > syncStepDistanceAhead) {
                liftDueToSyncedStep = true;
                liftNextGroup = true;
                //std::cout << "[Lift] Due to timing-based early lift. legCatchupTime: " << legCatchupTime
                //          << " syncStepDistanceAhead: " << syncStepDistanceAhead << "\n";
            }
        }
    }

    // Premptive lift if next group spacing is too small
    bool liftDueToSpacing = false;

    const size_t groupsToCheck = (currentWalkCycle_->distToEdgePerGroup.size() + 1) / 2;  // half

    if (groupsToCheck > 1 && !liftNextGroup) {
        std::vector<std::pair<size_t, float>> groupDistances;
        for (size_t i = 0; i < currentWalkCycle_->distToEdgePerGroup.size(); ++i) {
            groupDistances.emplace_back(i, currentWalkCycle_->distToEdgePerGroup[i]);
        }
        std::sort(groupDistances.begin(), groupDistances.end(), 
            [](const auto& a, const auto& b) { return a.second < b.second; });

        float targetSpacing = stepRadius_ * 2 * currentWalkCycle_->fractionAhead_;
        float minAllowedSpacing = targetSpacing * (1 - currentWalkCycle_->earlyLiftFraction_);

        for (size_t i = 1; i < groupsToCheck; ++i) {
            float expectedMinSpacing = minAllowedSpacing * (i);
            if (groupDistances[i].second < expectedMinSpacing) {
                liftDueToSpacing = true;
                liftNextGroup = true;
                //std::cout << "[Lift] Due to group spacing too small. Group " << groupDistances[i].first
                //          << " distance: " << groupDistances[i].second
                //          << " expected min spacing: " << expectedMinSpacing << "\n";
                break;
            }
        }
    }

    }

    if (liftNextGroup) {
        size_t liftGroupIndex = currentWalkCycle_->optimalLiftedGroupIndex_;  // or minDistToBackGroupIndex_

        currentWalkCycle_->lastLiftedGroupIndex_ = liftGroupIndex;
        // Land as far ahead as the spacing between the groups asks for, at most at the edge
        landingLead_ = std::min(getSynchronizedLead(*currentWalkCycle_), stepRadius_);
        const auto& group = currentWalkCycle_->getLegGroups()[liftGroupIndex];
        //std::cout << "[Lift] Lifting group " << liftGroupIndex << " legs: ";
        
        for (size_t legIndex : group) {
            // std::cout << legIndex << " ";
            FootStatusInternal& foot = footStatuses_[legIndex];
            foot.state = FootState::Lifted;
            foot.stepProgress = 0.f;
            foot.clearOfGround = false;
            foot.landingTarget = returnToZeroRequested_ ? foot.stepAreaCenter : predictFootPlacement(legIndex, landingLead_);
        }
        // std::cout << std::endl;
    } else {
        // If no group is ready to lift, just return
        return;
    }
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
    currentWalkCycle_->optimalLiftedGroupIndex_ = primeCandidate;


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
        if (weight > 0.001f) maxDistance = std::max(maxDistance, along / weight * stepRadius_);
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

            Vec2 footPos{foot.currentPosition.x, foot.currentPosition.y};
            Vec2 stepCenter = foot.stepAreaCenter;

            // Vector from step center to foot position
            Vec2 offsetFromCenter = footPos - stepCenter;

            // Use the foot's own stepAreaVector (direction vector)
            Vec2 stepDir = foot.stepAreaVector.normalized();

            // Compute backward direction vector (opposite to stepDir)
            Vec2 backwardDir = stepDir * -1.f;

            // Compute angle (degrees) to rotate backwardDir onto +Y axis
            float backwardAngleRad = std::atan2(backwardDir.y, backwardDir.x);
            float rotationDegrees = 90.f - (backwardAngleRad * 180.f / M_PI);

            // Rotate offset so backwardDir aligns with +Y axis
            Vec2 rotatedOffset = rotateZ(offsetFromCenter, rotationDegrees);

            float x = rotatedOffset.x;
            float distanceToBackEdge = stepRadius_ * 2;

            if (std::abs(x) > stepRadius_) {
                // Outside lateral radius, treat as negative distance
                distanceToBackEdge = -(std::abs(x) - stepRadius_);
            } else {

                // Compute half circle edge Y at this X
                float y_edge = std::sqrt(stepRadius_ * stepRadius_ - x * x);

                // Distance along Y from foot to back edge
                distanceToBackEdge = y_edge - rotatedOffset.y;

                // A foot that moves slower than the fastest one takes longer to use up its room
                distanceToBackEdge /= std::clamp(foot.stepAreaVector.length() / stepRadius_, 0.2f, 1.f);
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


int PathPlanner::pickNextResetGroup() const {
    if (!currentWalkCycle_) return -1;

    const auto& groups = currentWalkCycle_->getLegGroups();
    int bestGroup = -1;
    float bestMinDist = std::numeric_limits<float>::max();

    std::cout << "[PickResetGroup] Checking groups...\n";

    for (size_t i = 0; i < groups.size(); ++i) {
        float groupMinDist = std::numeric_limits<float>::max();
        bool groupNeedsReset = false;

        std::cout << "  Group " << i << ":\n";

        for (size_t legIndex : groups[i]) {
            const auto& foot = footStatuses_[legIndex];

            if (foot.state == FootState::Lifted) {
                std::cout << "    Leg " << legIndex << " is lifted, skipping\n";
                continue;
            }

            Vec2 footPos{foot.desiredTarget.x, foot.desiredTarget.y};
            Vec2 center = foot.stepAreaCenter;
            float dist = (footPos - center).length();
            bool needs = dist > returnToZeroSpacingDistance;

            std::cout << "    Leg " << legIndex
                      << " | Pos=(" << footPos.x << "," << footPos.y << ")"
                      << " | Center=(" << center.x << "," << center.y << ")"
                      << " | Dist=" << dist
                      << " | NeedsReset=" << (needs ? "YES" : "no") << "\n";

            if (needs) {
                groupNeedsReset = true;
                groupMinDist = std::min(groupMinDist, dist);
            }
        }

        if (groupNeedsReset) {
            std::cout << "    → Group " << i << " needs reset (minDist=" << groupMinDist << ")\n";
            if (groupMinDist < bestMinDist) {
                bestMinDist = groupMinDist;
                bestGroup = static_cast<int>(i);
            }
        } else {
            std::cout << "    → Group " << i << " does NOT need reset\n";
        }
    }

    if (bestGroup == -1) {
        std::cout << "[PickResetGroup] No group needs reset.\n";
    } else {
        std::cout << "[PickResetGroup] Selected group " << bestGroup << " (minDist=" << bestMinDist << ")\n";
    }

    return bestGroup;
}



