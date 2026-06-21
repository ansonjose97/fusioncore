#pragma once

#include <cmath>
#include <string>
#include <vector>

namespace fusioncore::sensors {

// A target defines a ground-truth trajectory for simulation
struct TargetTrajectory {
    double start_x, start_y;
    double vel_x, vel_y;

    // Position at time t (seconds from start)
    double x(double t) const { return start_x + vel_x * t; }
    double y(double t) const { return start_y + vel_y * t; }
};

// Scenario definitions for the sensor simulators
struct Scenario {
    std::string name;
    std::vector<TargetTrajectory> targets;
    double duration_s;  // simulation duration

    // Pre-built scenarios
    static Scenario crossing() {
        // Two targets on crossing paths
        return {"crossing",
                {
                    {0.0, 0.0, 10.0, 5.0},    // target 1: moving NE
                    {100.0, 0.0, -8.0, 6.0},   // target 2: moving NW
                },
                15.0};
    }

    static Scenario parallel() {
        // Two targets moving in parallel
        return {"parallel",
                {
                    {0.0, 0.0, 10.0, 0.0},
                    {0.0, 20.0, 10.0, 0.0},
                },
                10.0};
    }

    static Scenario single() {
        // Single target, simple tracking validation
        return {"single",
                {
                    {0.0, 0.0, 5.0, 3.0},
                },
                10.0};
    }

    static Scenario from_name(const std::string& name) {
        if (name == "crossing") return crossing();
        if (name == "parallel") return parallel();
        if (name == "single") return single();
        return crossing();  // default
    }
};

}  // namespace fusioncore::sensors
