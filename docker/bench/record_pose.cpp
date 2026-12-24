// Records the true base pose that the simulator publishes (rt/sportmodestate).
// Usage: record_pose <seconds> <out.csv>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <thread>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

int main(int argc, char **argv)
{
    if (argc < 3)
        return 2;
    using Msg = unitree_go::msg::dds_::SportModeState_;
    unitree::robot::ChannelFactory::Instance()->Init(1, "lo");
    std::ofstream out(argv[2]);
    out << "t,x,y,z,vx,vy,vz\n";
    std::mutex mtx;
    const auto t0 = std::chrono::steady_clock::now();
    int n = 0;
    unitree::robot::ChannelSubscriber<Msg> sub("rt/sportmodestate");
    sub.InitChannel([&](const void *p) {
        const auto &m = *static_cast<const Msg *>(p);
        std::lock_guard<std::mutex> lk(mtx);
        if (n++ % 10)
            return;
        out << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        for (int i = 0; i < 3; ++i)
            out << ',' << m.position()[i];
        for (int i = 0; i < 3; ++i)
            out << ',' << m.velocity()[i];
        out << '\n';
    }, 1);
    std::this_thread::sleep_for(std::chrono::duration<double>(std::atof(argv[1])));
    std::lock_guard<std::mutex> lk(mtx);
    out.flush();
    std::_Exit(0); // closing the channel can block for ever in unitree_sdk2
}
