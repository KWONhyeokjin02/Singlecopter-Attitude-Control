#pragma once
#include <cmath>

namespace sc {
enum class ArmSwitch { off, on, invalid };

class FlightGate {
public:
    bool update(bool ready, ArmSwitch armSwitch, bool throttleLow, bool sawDisarmFrame = false) {
        const bool interrupted = state == State::armed && armSwitch == ArmSwitch::on && sawDisarmFrame;
        if (!ready || armSwitch == ArmSwitch::invalid || interrupted) {
            state = State::needsOff;
        } else if (armSwitch == ArmSwitch::off) {
            state = throttleLow ? State::canArm : State::needsOff;
        } else if (state == State::canArm) {
            state = throttleLow ? State::armed : State::needsOff;
        }
        return state == State::armed;
    }

private:
    enum class State { needsOff, canArm, armed };
    State state = State::needsOff;
};

inline int throttlePulseUs(bool armed, float throttle, float deadband, int minimumUs, int maximumUs) {
    if (!armed || throttle <= deadband) return minimumUs;
    if (throttle >= 1.0f) return maximumUs;
    const float fraction = (throttle - deadband) / (1.0f - deadband);
    return minimumUs + static_cast<int>(std::lround(fraction * (maximumUs - minimumUs)));
}
}
