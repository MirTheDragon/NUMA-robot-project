#include "RobotBody.hpp"
#include <algorithm>
#include <cmath>

// Rotation helper functions updated for Vec3 with x,y,z members

constexpr float deg2rad(float deg) {
    return deg * 3.14159265358979323846f / 180.f;
}

inline void rotateX(float angleDeg, Vec3& v) {
    float rad = deg2rad(angleDeg);
    float c = std::cos(rad);
    float s = std::sin(rad);
    float y = v.y;
    float z = v.z;
    v.y = c * y - s * z;
    v.z = s * y + c * z;
}

inline void rotateY(float angleDeg, Vec3& v) {
    float rad = deg2rad(angleDeg);
    float c = std::cos(rad);
    float s = std::sin(rad);
    float x = v.x;
    float z = v.z;
    v.x = c * x + s * z;
    v.z = -s * x + c * z;
}

inline void rotateZ(float angleDeg, Vec3& v) {
    float rad = deg2rad(angleDeg);
    float c = std::cos(rad);
    float s = std::sin(rad);
    float x = v.x;
    float y = v.y;
    v.x = c * x - s * y;
    v.y = s * x + c * y;
}

// Convert world coordinates to body coordinates (using BodyPose)
Vec3 RobotBody::worldToBodyCoords(const Vec3& footWorld) const
{
    Vec3 p = {
        footWorld.x - position.x,
        footWorld.y - position.y,
        footWorld.z - position.z
    };

    // Undo heading (rotate -heading around Z)
    rotateZ(-headingDeg, p);

    // Tilt around the pivot, so the body shifts along with the tilt
    p.z -= tiltPivotHeight;

    // Undo tilt azimuth (rotate -tiltAzimuth around Z)
    rotateZ(-tiltAzimuthDeg, p);

    // Undo tilt polar (rotate -tiltPolar around Y)
    rotateY(-tiltPolarDeg, p);

    // Reapply tilt azimuth (rotate +tiltAzimuth around Z)
    rotateZ(tiltAzimuthDeg, p);

    p.z += tiltPivotHeight;

    return p;
}


Vec3 RobotBody::worldToLegPlaneCoords(const Vec3& footWorld) const {
    // Convert world position to body coordinates first
    Vec3 bodyCoords = worldToBodyCoords(footWorld);

    // Subtract the leg hip plane offset on the z axis (vertical)
    bodyCoords.z -= legPlaneFromOrigin;  // legHipPlaneFromOrigin is in cm

    return bodyCoords;
}

void RobotBody::updateSmoothedPose() {
    auto now = std::chrono::steady_clock::now();
    // After a hiccup, such as a slow servo bus, carry on from here instead of jumping to catch up
    float dt = std::min(std::chrono::duration<float>(now - lastUpdate).count(), maxUpdateTime);
    lastUpdate = now;

    auto smooth = [](float current, float target, float maxRate, float dt) -> float {
        float delta = target - current;

        // Wrap angles cleanly
        while (delta > 180.f) delta -= 360.f;
        while (delta < -180.f) delta += 360.f;

        float maxStep = maxRate * dt;
        if (delta > maxStep) delta = maxStep;
        else if (delta < -maxStep) delta = -maxStep;

        float result = current + delta;
        if (result > 180.f) result -= 360.f;
        if (result < -180.f) result += 360.f;
        return result;
    };

    headingDeg = smooth(headingDeg, targetHeadingDeg, maxHeadingVelocityDegPerSec, dt);
    tiltAzimuthDeg = smooth(tiltAzimuthDeg, targetTiltAzimuthDeg, maxTiltVelocityDegPerSec, dt);
    tiltPolarDeg   = smooth(tiltPolarDeg, targetTiltPolarDeg, maxTiltVelocityDegPerSec, dt);

    // — smooth Z position —
    float heightDelta    = std::clamp(targetPosition.z, raisedHeight, std::max(raisedHeight, loweredHeight)) - position.z;
    heightLimited = targetPosition.z > loweredHeight;
    float maxHeightStep  = maxPositionVelocityCmPerSec * dt;
    if (heightDelta >  maxHeightStep)      heightDelta =  maxHeightStep;
    else if (heightDelta < -maxHeightStep) heightDelta = -maxHeightStep;
    position.z += heightDelta;
}

void RobotBody::addDancePose(const DancePose& dance) {
    position = {position.x + dance.shift.x, position.y + dance.shift.y, position.z + dance.shift.z};
    headingDeg += dance.headingDeg;
    // Add both tilts as arrows on the floor that point to the side that goes down
    const float x = tiltPolarDeg * std::cos(deg2rad(tiltAzimuthDeg)) + dance.dipDeg.x;
    const float y = tiltPolarDeg * std::sin(deg2rad(tiltAzimuthDeg)) + dance.dipDeg.y;
    tiltPolarDeg = std::hypot(x, y);
    if (tiltPolarDeg > 0.001f) tiltAzimuthDeg = std::atan2(y, x) * 180.f / PI;
}
