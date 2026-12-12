#pragma once
#include <cmath>

namespace sc {
struct LevelAngles {
    float roll;
    float pitch;
};

class LevelTrimCapture {
public:
    void reset() {
        count = 0;
        next = 0;
        sum = {};
    }

    void observe(LevelAngles angle) {
        if (count != 0 && !samePose(angle, anchor)) reset();
        if (count == 0) anchor = angle;

        if (count == sampleCount) {
            sum.roll -= samples[next].roll;
            sum.pitch -= samples[next].pitch;
        } else {
            ++count;
        }

        samples[next] = angle;
        sum.roll += angle.roll;
        sum.pitch += angle.pitch;
        next = (next + 1) % sampleCount;
    }

    bool readyFor(LevelAngles angle) const {
        return count == sampleCount && samePose(angle, anchor);
    }

    LevelAngles mean() const {
        return {sum.roll / sampleCount, sum.pitch / sampleCount};
    }

private:
    static constexpr unsigned sampleCount = 100;

    static bool samePose(LevelAngles a, LevelAngles b) {
        constexpr float allowedChangeDeg = 0.35f;
        return std::fabs(a.roll - b.roll) <= allowedChangeDeg &&
               std::fabs(a.pitch - b.pitch) <= allowedChangeDeg;
    }

    LevelAngles samples[sampleCount]{};
    LevelAngles anchor{};
    LevelAngles sum{};
    unsigned count = 0;
    unsigned next = 0;
};
}
