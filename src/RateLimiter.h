//
// Created by ColinM on 5/4/2026.
//

#ifndef PLUGIN_EXAMPLE_RATELIMITER_H
#define PLUGIN_EXAMPLE_RATELIMITER_H

class RateLimiter {
public:
    explicit RateLimiter(double maxRatePerSecond, double initialValue = 0.0)
        : maxRate(maxRatePerSecond), previous(initialValue) {
    }

    double update(double target, double dt) {
        const double maxDelta = maxRate * dt;
        const double delta = target - previous;

        if (delta > maxDelta) {
            previous += maxDelta;
        } else if (delta < -maxDelta) {
            previous -= maxDelta;
        } else {
            previous = target;
        }

        return previous;
    }

    void reset(double value = 0.0) {
        previous = value;
    }

private:
    double maxRate{0.0};
    double previous{0.0};
};
#endif //PLUGIN_EXAMPLE_RATELIMITER_H
