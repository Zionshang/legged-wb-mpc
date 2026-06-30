#include "gait/gait_sequence.hpp"

#include <cmath>
#include <stdexcept>

namespace gait
{
    namespace
    {
        constexpr int kNumFeet = 4;
        constexpr double kFlyTrotStanceRatio = 0.3; // per half-cycle, leaves a flight phase when < 0.5
    }

    GaitSequence::GaitSequence(const std::string &gait_type, double gait_period)
        : gait_type_(gait_type),
          gait_period_(gait_period),
          swing_period_(gait_period)
    {
        setGaitType(gait_type, gait_period);
        contact_state_.assign(kNumFeet, true);
        swing_phase_.assign(kNumFeet, 0.0);
    }

    void GaitSequence::setGaitType(const std::string &gait_type, double gait_period)
    {
        gait_type_ = gait_type;
        gait_period_ = gait_period;

        if (gait_type_ == "trot")
        {
            swing_period_ = 0.5 * gait_period_;
        }
        else if (gait_type_ == "walk")
        {
            swing_period_ = 0.25 * gait_period_;
        }
        else if (gait_type_ == "fly_trot")
        {
            swing_period_ = (1.0 - kFlyTrotStanceRatio) * gait_period_;
        }
        else if (gait_type_ == "stand")
        {
            swing_period_ = gait_period_;
        }
        else
        {
            throw std::invalid_argument("Gait type not supported: " + gait_type_);
        }
    }

    void GaitSequence::update(double time)
    {
        contact_state_.assign(kNumFeet, true);
        swing_phase_.assign(kNumFeet, 0.0);

        if (gait_type_ == "stand")
        {
            return;
        }

        double t = time;
        double gait_phase = std::fmod(t, gait_period_) / gait_period_;
        double swing_phase = std::fmod(t, swing_period_) / swing_period_;

        if (gait_type_ == "trot")
        {
            if (gait_phase < 0.5)
            {
                // FR, RL in swing
                contact_state_[1] = false;
                contact_state_[2] = false;
                swing_phase_[1] = swing_phase;
                swing_phase_[2] = swing_phase;
            }
            else
            {
                // FL, RR in swing
                contact_state_[0] = false;
                contact_state_[3] = false;
                swing_phase_[0] = swing_phase;
                swing_phase_[3] = swing_phase;
            }
        }
        else if (gait_type_ == "walk")
        {
            if (gait_phase < 0.25)
            {
                // FL in swing
                contact_state_[0] = false;
                swing_phase_[0] = swing_phase;
            }
            else if (gait_phase < 0.5)
            {
                // RR in swing
                contact_state_[3] = false;
                swing_phase_[3] = swing_phase;
            }
            else if (gait_phase < 0.75)
            {
                // FR in swing
                contact_state_[1] = false;
                swing_phase_[1] = swing_phase;
            }
            else
            {
                // RL in swing
                contact_state_[2] = false;
                swing_phase_[2] = swing_phase;
            }
        }
        else if (gait_type_ == "fly_trot")
        {
            // [0.0, beta):      FL+RR stance, FR+RL swing
            // [beta, 0.5):      flight
            // [0.5, 0.5+beta):  FR+RL stance, FL+RR swing
            // [0.5+beta, 1.0):  flight
            constexpr double beta = kFlyTrotStanceRatio;
            if (gait_phase < beta)
            {
                contact_state_[1] = false;
                contact_state_[2] = false;
                swing_phase_[1] = swing_phase;
                swing_phase_[2] = swing_phase;
            }
            else if (gait_phase < 0.5)
            {
                contact_state_.assign(kNumFeet, false);
            }
            else if (gait_phase < 0.5 + beta)
            {
                contact_state_[0] = false;
                contact_state_[3] = false;
                swing_phase_[0] = swing_phase;
                swing_phase_[3] = swing_phase;
            }
            else
            {
                contact_state_.assign(kNumFeet, false);
            }
        }
    }
} // namespace gait
