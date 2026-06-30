#include "interface/user_command.hpp"
#include <cmath>
#include <fcntl.h>

namespace aligator_mpc
{

    namespace
    {
        constexpr double kDeltaV = 0.1;
        constexpr double kDeltaW = 0.1;
        constexpr double kMaxV = 3.0;
        constexpr double kMaxW = 1.5;
        constexpr double kLoopPeriod = 1.0 / 50.0; // 50Hz
    } // namespace

    UserCommand::~UserCommand() { stop(); }

    void UserCommand::start()
    {
        if (running_.load())
            return;
        running_.store(true);
        enableRawMode();
        if (!loop_)
            loop_ = std::make_unique<LoopFunc>("UserCommand", kLoopPeriod, std::bind(&UserCommand::pollOnce, this));
        loop_->start();
    }

    void UserCommand::stop()
    {
        if (!running_.load())
            return;
        running_.store(false);
        if (loop_)
        {
            loop_->shutdown();
        }
        disableRawMode();
    }

    void UserCommand::enableRawMode()
    {
        if (raw_enabled_)
            return;
        tcgetattr(STDIN_FILENO, &orig_termios_);
        termios raw = orig_termios_;
        raw.c_lflag &= ~(ECHO | ICANON);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw);
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
        raw_enabled_ = true;
    }

    void UserCommand::disableRawMode()
    {
        if (!raw_enabled_)
            return;
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &orig_termios_);
        raw_enabled_ = false;
    }

    void UserCommand::pollOnce()
    {
        if (!running_.load(std::memory_order_relaxed))
            return;
        char c;
        bool got_key = false;
        while (read(STDIN_FILENO, &c, 1) == 1)
        {
            got_key = true;
            if (c != last_key_) // 仅在不同于上一按键时触发 (下降沿/新按下)
            {
                processKey(c);
            }
            last_key_ = c; // 更新最近按下
        }
        if (!got_key)
        {
            // 未读取到按键，表示释放，复位 last_key_ 以便下次再按能被识别
            last_key_ = 0;
        }
    }

    void UserCommand::processKey(char c)
    {
        switch (c)
        {
        case 'w':
        case 'W':
            vx_.store(std::min(kMaxV, vx_.load() + kDeltaV));
            break;
        case 'b':
        case 'B':
            vx_.store(std::max(-kMaxV, vx_.load() - kDeltaV));
            break;
        case 'd':
        case 'D':
            vy_.store(std::max(-kMaxV, vy_.load() - kDeltaV));
            break;
        case 'a':
        case 'A':
            vy_.store(std::min(kMaxV, vy_.load() + kDeltaV));
            break;
        case 'q':
        case 'Q':
            wz_.store(std::min(kMaxW, wz_.load() + kDeltaW));
            break;
        case 'e':
        case 'E':
            wz_.store(std::max(-kMaxW, wz_.load() - kDeltaW));
            break;
        case 's':
        case 'S':
            vx_.store(0);
            vy_.store(0);
            wz_.store(0);
            break;
        case '1':
            control_mode_.store(ControlMode::STAND_UP);
            break;
        case '2':
            control_mode_.store(ControlMode::STAND_DOWN);
            break;
        case '3':
            control_mode_.store(ControlMode::MPC_STANCE);
            break;
        case '4':
            control_mode_.store(ControlMode::MPC_TROT);
            break;
        case '0':
            control_mode_.store(ControlMode::PASSIVE);
            break;
        case ' ':
            control_mode_.store(ControlMode::EXIT);
            break;
        case 'x':
        case 'X':
            vx_.store(0);
            vy_.store(0);
            wz_.store(0);
            break;
        default:
            return;
        }
        std::cout << "[UserCommand] vx=" << vx_.load() << " vy=" << vy_.load() << " wz=" << wz_.load()
                  << " mode=" << static_cast<int>(control_mode_.load()) << std::endl;
    }

} // namespace aligator_mpc
