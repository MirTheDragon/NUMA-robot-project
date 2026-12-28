// PCA9685Module.cpp
#include "ServoController.hpp"
#include "PCA9685.h"
#include <cstdio>
#include <algorithm>
#include <unistd.h> // close()
#include <ctime>

ServoController::ServoController(uint8_t i2cBus, uint8_t deviceAddress, uint16_t pwmFrequencyHz)
    : i2cBus_(i2cBus),
      deviceAddress_(deviceAddress),
      pwmFrequency_(pwmFrequencyHz),
      fd_(-1)
{
    servoAngles_.fill(0.0f);
    pwmOffCounts_.fill(0);
    rawPwmValues_.fill(0.0f);
    // Initialize servo configs to defaults
    for (auto& cfg : servoConfigs_) {
        cfg = ServoConfig{};
    }
}

int ServoController::initialize() {
    if (fd_ >= 0) close(fd_);  // tried before
    fd_ = PCA9685_openI2C(i2cBus_, deviceAddress_);
    if (fd_ < 0) {
        fprintf(stderr, "Failed to open I2C bus %d at addr 0x%02X\n", i2cBus_, deviceAddress_);
        isInitialized_ = false;
        return -1;
    }
    int ret = PCA9685_initPWM(fd_, deviceAddress_, pwmFrequency_);
    if (ret != 0) {
        fprintf(stderr, "Failed to initialize PWM on fd %d addr 0x%02X\n", fd_, deviceAddress_);
        isInitialized_ = false;
        return ret;
    }

    isInitialized_ = true;
    return 0;
}

void ServoController::setServoConfig(size_t channel, const ServoConfig& config) {
    if (channel < 16) {
        servoConfigs_[channel] = config;
        useChannel(channel);
    }
}

// In ServoController.cpp
const ServoConfig& ServoController::getServoConfig(size_t channel) const {
    return servoConfigs_[channel];
}

// Returns the channel index of the servo with given name, or -1 if not found
int ServoController::findServoByName(const std::string& name) const {
    for (size_t i = 0; i < servoConfigs_.size(); ++i) {
        if (servoConfigs_[i].name == name)
            return static_cast<int>(i);
    }
    return -1;
}


float ServoController::clampAngle(float angle, const ServoConfig& cfg) const {
    return std::max(cfg.angleMinDeg, std::min(angle, cfg.angleMaxDeg));
}

uint16_t ServoController::pulseWidthToCounts(uint16_t pulseWidthUs) const {
    float periodUs = 1'000'000.0f / pwmFrequency_;
    float counts = (pulseWidthUs / periodUs) * 4096.0f;
    if (counts > 4095.0f) counts = 4095.0f;
    else if (counts < 0.0f) counts = 0.0f;
    return static_cast<uint16_t>(counts);
}

// setServoAngle: just clamp and store angle
int ServoController::setServoAngle(size_t channel, float angleDegrees) {
    if (channel >= 16) return -1;
    const ServoConfig& cfg = servoConfigs_[channel];
    servoAngles_[channel] = clampAngle(angleDegrees, cfg);
    useChannel(channel);
    return 0;
}

// setPwmPercent: set raw PWM duty cycle (0.0 to 1.0)
int ServoController::setPwmPercent(size_t channel, float percent) {
    if (channel >= 16) return -1;
    if (percent < 0.0f) percent = 0.0f;
    if (percent > 1.0f) percent = 1.0f;

    rawPwmValues_[channel] = percent;
    useChannel(channel);
    return 0;
}


void ServoController::log(const char* message) const {
    char clock[16] = "";
    const std::time_t now = std::time(nullptr);
    std::strftime(clock, sizeof clock, "%H:%M:%S", std::localtime(&now));
    fprintf(stderr, "[Servo] %s board 0x%02X: %s\n", clock, deviceAddress_, message);
}

// Noise on the wires can change a board's settings. It then accepts every write but moves nothing: the
// servos hold their last angle, or are off. From here that looks like nothing is wrong, so ask the board.
void ServoController::recoverIfStuck() {
    if (failedUpdates_ > 0) return;                              // no answer, wait for it first
    if (PCA9685_isRunning(fd_, deviceAddress_) != 0) return;
    if (PCA9685_isRunning(fd_, deviceAddress_) != 0) return;     // only the answer was disturbed
    log("lost its settings, setting it up again");
    PCA9685_recover(fd_, deviceAddress_, pwmFrequency_);
}


void ServoController::useChannel(size_t channel) {
    firstChannel_ = std::min(firstChannel_, channel);
    endChannel_ = std::max(endChannel_, channel + 1);
}


// apply: compute all pulse widths and send batch
int ServoController::apply() {
    if (fd_ < 0) {
        fprintf(stderr, "Device not initialized\n");
        return -1;
    }

    if (firstChannel_ >= endChannel_) return 0;  // nothing connected

    recoverIfStuck();

    unsigned int on[16] = {0};
    unsigned int off[16];

    for (size_t i = 0; i < 16; ++i) {
        const ServoConfig& cfg = servoConfigs_[i];


        if (cfg.rawPwmMode) {
            float dutyCycle = rawPwmValues_[i];
            if (dutyCycle < 0.0f) dutyCycle = 0.0f;
            if (dutyCycle > 1.0f) dutyCycle = 1.0f;
            off[i] = static_cast<uint16_t>(dutyCycle * 4095);
        } else {
            float clampedAngle = servoAngles_[i];

            float span = cfg.angleMaxDeg - cfg.angleMinDeg;
            float ratio = (span > 0.0f)
                ? (clampedAngle - cfg.angleMinDeg) / span
                : 0.5f;  // default to center if zero span

            // Clamp ratio to 0..1
            if (ratio < 0.0f) ratio = 0.0f;
            else if (ratio > 1.0f) ratio = 1.0f;

            uint16_t pulseWidthUs = static_cast<uint16_t>(
                cfg.pulseMinUs + ratio * (cfg.pulseMaxUs - cfg.pulseMinUs)
            );

            off[i] = pulseWidthToCounts(pulseWidthUs);
        }
    }

    // Only the channels in use: less traffic on the bus, so less for noise to hit
    const int first = firstChannel_, count = endChannel_ - firstChannel_;
    int ret = PCA9685_setPWMRange(fd_, deviceAddress_, first, count, on, off);
    // A write that broke off can leave a servo with half a value, so send it all again. Only once per
    // update, and not while the board stays silent, or the walk would wait for it
    if (ret != 0 && failedUpdates_ == 0) ret = PCA9685_setPWMRange(fd_, deviceAddress_, first, count, on, off);

    if (ret != 0) {
        if (failedUpdates_++ == 0) log("does not answer");
    } else if (failedUpdates_ > 0) {
        log("answers again");
        failedUpdates_ = 0;
    }
    return ret;
}