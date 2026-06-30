#pragma once

#include <string>
#include <vector>
#include "types.hpp"

namespace gait
{
    class GaitSequence
    {
    public:
        GaitSequence(const std::string &gait_type, double gait_period);

        void update(double time);

        const std::vector<bool> &contact_state() const { return contact_state_; }
        const std::vector<double> &swing_phase() const { return swing_phase_; }

        double swing_period() const { return swing_period_; }

    private:
        void setGaitType(const std::string &gait_type, double gait_period);

        std::string gait_type_;
        double gait_period_;
        double swing_period_;

        // [leg] where leg order is [FL, FR, RL, RR]
        std::vector<bool> contact_state_;
        std::vector<double> swing_phase_;
    };
} // namespace gait
