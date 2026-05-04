//
// Created by ColinM on 4/29/2026.
//

#ifndef PLUGIN_EXAMPLE_PID_H
#define PLUGIN_EXAMPLE_PID_H

#include <algorithm>
#include <cmath>

class PID {
public:
    PID() = default;

    explicit PID(const float kP, const float kI, const float kD, const float oMin, const float oMax) : gK_P(kP),
        gK_I(kI), gK_D(kD), gOutputMin(std::min<float>(oMin, oMax)),
        gOutputMax(std::max<float>(oMin, oMax)) {
    }

    float update(const float set_point, const float current, const float dt) {
        if (dt <= 0.0f || !std::isfinite(dt)) {
            return gPreviousOutput;
        }

        const float error = set_point - current;

        const float proportional = gK_P * error;
        const float integral = gIntegral + gK_I * error * dt;
        const float derivative = hasPreviousMeasurement ? -gK_D * (current - gPreviousMeasurement) / dt : 0.0f;

        const float proposedOutput = proportional + integral + derivative;

        const bool saturatedHigh = proposedOutput > gOutputMax;
        const bool saturatedLow = proposedOutput < gOutputMin;

        const float integralChange = integral - gIntegral;
        const bool integralPushesHigher = integralChange > 0.0f;
        const bool integralPushesLower = integralChange < 0.0f;

        if (const auto shouldIntegrate = !(saturatedHigh && integralPushesHigher) && !(
                                             saturatedLow && integralPushesLower); shouldIntegrate) {
            gIntegral = integral;
        }

        const float output = std::clamp(proposedOutput, gOutputMin, gOutputMax);

        hasPreviousMeasurement = true;
        gPreviousMeasurement = current;
        gPreviousOutput = output;

        return output;
    }

    void reset() {
        gIntegral = 0.0f;
        gPreviousMeasurement = 0.0f;
        gPreviousOutput = 0.0f;
        hasPreviousMeasurement = false;
    }

    float getProportional() const { return gK_P; }
    float getIntegral() const { return gK_I; }
    float getDerivative() const { return gK_D; }

    void setProportional(float value) { gK_P = value; }
    void setIntegral(float value) { gK_I = value; }
    void setDerivative(float value) { gK_D = value; }

private:
    // Gain
    float gK_P{0.0f};
    float gK_I{0.0f};
    float gK_D{0.0f};

    // Constraints
    const float gOutputMin{0.0f};
    const float gOutputMax{0.0f};

    // State
    float gIntegral{0.0f};
    float gPreviousMeasurement{0.0f};
    float gPreviousOutput{0.0f};
    bool hasPreviousMeasurement{false};
};
#endif //PLUGIN_EXAMPLE_PID_H
