// Reads the robot program's own objects after each servo update and reports them to the page.
// Runs on the IK thread, so what it sees is one consistent control tick.
#include "shim/prelude.h"
#include "platform.h"
#include <algorithm>
#include <memory>
#include <sstream>
#include <tuple>
#include <utility>
#include <vector>
#define private public  // read-only peek at planner, leg and servo internals
#include "PathPlanner.hpp"
#include "gamepad.hpp"
#undef private

extern PathPlanner* pathPlanner;
extern GamepadState sharedState;

namespace {
struct J {  // tiny JSON writer
    std::ostringstream o; bool first = true;
    J() { o.precision(6); }
    J& sep() { if (!first) o << ','; first = false; return *this; }
    J& key(const char* k) { sep(); o << '"' << k << "\":"; first = true; return *this; }
    J& open(char c) { sep(); o << c; first = true; return *this; }
    J& close(char c) { o << c; first = false; return *this; }
    J& v(double x) { sep(); o << (std::isfinite(x) ? x : 0.0); return *this; }
    J& s(const std::string& x) { sep(); o << '"' << x << '"'; return *this; }
    J& p(const Vec3& a) { open('['); v(a.x); v(a.y); v(a.z); return close(']'); }
    J& p(const Vec2& a) { open('['); v(a.x); v(a.y); return close(']'); }
};

// Sent once per run: every dimension, limit and channel the page needs to rebuild the skeleton.
void sendModel(RobotController& r, const std::map<int, ServoBoard>& boards) {
    J j; j.open('{');
    j.key("t").s("model");
    j.key("legs").open('[');
    for (size_t i = 0; i < r.legCount_; ++i) {
        ThreePointLeg leg = r.legs[i];
        auto at = [&](float x, float y, float z) { leg.footTarget = {x, y, z}; return leg.bodyToLegCoords(); };
        j.open('{');
        // Where the hip sits and how it is tilted, measured by probing the IK's own transform.
        j.key("frame").open('['); j.p(at(0, 0, 0)).p(at(1, 0, 0)).p(at(0, 1, 0)).p(at(0, 0, 1)); j.close(']');
        j.key("coxa").v(leg.hipOffsetX_); j.key("femur").v(leg.femurLength_); j.key("tibia").v(leg.tibiaLength_);
        j.key("offset").open('['); j.v(leg.hipHorizontalServoOffsetRad_).v(leg.hipVerticalServoOffsetRad_).v(leg.kneeServoOffsetRad_); j.close(']');
        j.key("ratio").open('['); j.v(leg.hipHorizontalGearRatio).v(-leg.hipVerticalGearRatio).v(leg.kneeGearRatio); j.close(']');
        j.key("servo").open('[');
        for (int k = 0; k < 3; ++k) { auto& m = r.servoMappings_[i][k]; j.open('['); j.v(m.controllerIndex).v(m.channelIndex); j.close(']'); }
        j.close(']').close('}');
    }
    j.close(']');
    j.key("servos").open('[');
    for (auto& c : r.servoControllers_) {
        j.open('[');
        for (auto& s : c.servoConfigs_) {
            j.open('{'); j.key("name").s(s.name); j.key("us").open('['); j.v(s.pulseMinUs).v(s.pulseMaxUs); j.close(']');
            j.key("span").v(s.angleSpanDeg); j.key("min").v(s.angleMinDeg); j.key("max").v(s.angleMaxDeg);
            j.key("raw").v(s.rawPwmMode); j.close('}');
        }
        j.close(']');
    }
    j.close(']');
    j.key("freq").open('['); for (auto& b : boards) j.v(b.second.freq); j.close(']');
    j.key("body").open('{');
    j.key("bottom").v(r.Body.bodyBottomFromOrigin); j.key("radius").v(r.Body.bottomPlateRadius); j.key("hipPlane").v(r.Body.legPlaneFromOrigin); j.close('}');
    auto& f = r.faceMappings_;
    j.key("face").open('['); for (auto& m : {f.pan, f.tilt, f.lightLeft, f.lightRight}) { j.open('['); j.v(m.controllerIndex).v(m.channelIndex); j.close(']'); } j.close(']');
    j.key("stepRadius").v(pathPlanner->stepAreaRadius_);
    j.close('}');
    simSend(j.o.str());
}
}

// Sent after every servo update (every 8 ms of robot time).
void simControlTick(const std::map<int, ServoBoard>& boards) {
    if (!pathPlanner) return;
    PathPlanner& p = *pathPlanner;
    RobotController& r = p.robot_;
    static long n = 0;
    if (n++ == 0) sendModel(r, boards);

    // Tell the test route when anything moves, so it can wait for the robot to stand still
    static std::vector<float> before;
    std::vector<float> at{r.Body.position.z, r.Body.headingDeg, r.Body.tiltPolarDeg};
    for (auto& f : r.footTargetsWorld_) at.insert(at.end(), {f.x, f.y, f.z});
    before.resize(at.size());
    if (!std::equal(at.begin(), at.end(), before.begin(), [](float a, float b) { return std::abs(a - b) < 0.005f; })) { before = at; simRobotMoved(); }

    J j; j.open('{');
    j.key("t").s("tick"); j.key("n").v(n);
    j.key("ms").o << simNowNs() / 1'000'000; j.first = false;
    // The counts written to each servo board, 16 channels per board.
    j.key("pwm").open('[');
    for (auto& b : boards) { j.open('['); for (unsigned c : b.second.counts) j.v(c); j.close(']'); }
    j.close(']');
    auto& b = r.Body;
    // Where the body's origin is: tilting around another point moves it away from `position`.
    const Vec3 c = b.worldToBodyCoords(b.position);
    auto moved = [&](float x, float y, float z) {
        const Vec3 p = b.worldToBodyCoords({b.position.x + x, b.position.y + y, b.position.z + z});
        return (p.x - c.x) * c.x + (p.y - c.y) * c.y + (p.z - c.z) * c.z;
    };
    j.key("body").open('['); j.v(b.position.x - moved(1, 0, 0)).v(b.position.y - moved(0, 1, 0)).v(b.position.z - moved(0, 0, 1)).v(b.headingDeg).v(b.tiltAzimuthDeg).v(b.tiltPolarDeg); j.close(']');
    j.key("goalZ").v(b.targetPosition.z);
    // Per foot: p = target sent to the IK, up = planner says lifted, c = step area centre, goal = step goal.
    j.key("feet").open('[');
    for (size_t i = 0; i < r.legCount_; ++i) {
        auto& f = p.footStatuses_[i];
        j.open('{');
        j.key("p").p(r.footTargetsWorld_[i]);
        j.key("up").v(f.state == FootState::Lifted);
        j.key("c").p(f.stepAreaCenter); j.key("goal").p(f.stepAreaTarget);
        j.close('}');
    }
    j.close(']');
    j.key("groups").open('[');
    if (p.currentWalkCycle_) for (auto& g : p.currentWalkCycle_->legGroups_) { j.open('['); for (size_t l : g) j.v((double)l); j.close(']'); }
    j.close(']');
    j.key("zero").v(p.returnToZeroRequested_);
    j.key("stance").v(p.stepAreaPlacementDistance);
    j.key("light").open('['); j.v((int)r.Face.lightMode).v(r.Face.lightBrightness); j.close(']');
    j.key("face").open('['); j.v(r.Face.pan.getClampedPosition()).v(r.Face.tilt.getClampedPosition()); j.close(']');
    auto& s = sharedState;
    j.key("lock").open('['); j.v(s.movementLocked).v(s.lookLocked); j.close(']');
    j.close('}');
    simSend(j.o.str());
}
