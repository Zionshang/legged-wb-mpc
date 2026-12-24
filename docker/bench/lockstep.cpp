// Lockstep benchmark of the four MPC formulations.
//
// The control loop is the one of src/main.cpp (same order, same classes, 1 kHz) and the motor law is the
// one of simulate/src/unitree_sdk2_bridge.h, but simulator, controller and MPC advance on one simulated
// clock instead of three real-time threads. A slow or shared computer therefore cannot make the robot fall.
// The solution of an MPC iteration becomes visible `latency` seconds after its input was read.
//
//   lockstep sim    <parm.yaml> <scene.xml> <cases.csv> <out.csv> <threads> [trajectory.csv]
//   lockstep replay <parm.yaml> <scene.xml> <vx> <out.csv> <threads> <repetitions>
//
// cases.csv: id,variant,vx,vy,wz,T,push_fx,push_fy,push_fz,push_t,push_dur,latency   (times from the start of MPC mode)
#include "estimator/lkf_estimator.hpp"
#include "fsm/passive_controller.hpp"
#include "fsm/safety_check.hpp"
#include "fsm/stand_controller.hpp"
#include "mpc/condensed_inv_wbd_ocp.hpp"
#include "mpc/constrained_fwd_wbd_ocp.hpp"
#include "mpc/fwd_wbd_ocp.hpp"
#include "mpc/inv_wbd_ocp.hpp"
#include "mpc/mpc.hpp"
#include "pd_control/condensed_inv_dyn_pd.hpp"
#include "pd_control/constrained_fwd_dyn_pd.hpp"
#include "pd_control/fwd_dyn_pd.hpp"
#include "pd_control/inv_dyn_pd.hpp"
#include "planner/foot_planner.hpp"
#include "planner/state_planner.hpp"
#include "utils/yaml_loader.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <memory>
#include <mujoco/mujoco.h>
#include <sstream>

#ifndef BENCH_URDF
#define BENCH_URDF "robot/go2/go2.urdf"
#endif

using namespace aligator_mpc;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace
{
const std::vector<std::string> kVariants = {"FWD", "CFWD", "ID", "CID"};
const int kMotor[12] = {3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8}; // motor_mapping of main.cpp
constexpr double kDt = 0.001;

double nowMs(clockid_t id)
{
    timespec ts{};
    clock_gettime(id, &ts);
    return 1e3 * static_cast<double>(ts.tv_sec) + 1e-6 * static_cast<double>(ts.tv_nsec);
}

double median(std::vector<double> v)
{
    if (v.empty())
        return NAN;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

struct Controller
{
    std::shared_ptr<OCPBase> ocp;
    std::unique_ptr<PDControlBase> pd;
    std::unique_ptr<MPC> mpc;
    int first_iters = 0;
    bool first_conv = false;
};

OcpSetting ocpSetting(const YamlLoader &y)
{
    OcpSetting s;
    s.timestep = y.timestep;
    s.w_basepos = y.w_basepos;
    s.w_basevel = y.w_basevel;
    s.w_baseacc = y.w_baseacc;
    s.w_legpos = y.w_legpos;
    s.w_legvel = y.w_legvel;
    s.w_legacc = y.w_legacc;
    s.w_legtau = y.w_legtau;
    s.w_foot = y.w_foot;
    s.w_force = y.w_force;
    s.contact_baumgarte_kp = y.contact_baumgarte_kp;
    s.contact_baumgarte_kd = y.contact_baumgarte_kd;
    s.gravity = Vector3d(0, 0, -9.81);
    s.mu = y.friction;
    s.force_size = 3;
    s.kinematics_limits = y.kinematics_limits;
    s.torque_limits = y.torque_limits;
    s.collision_avoidance = y.collision_avoidance;
    s.collision_min_distance = y.collision_min_distance;
    s.collision_pairs = y.collision_pairs;
    return s;
}

Controller makeController(const std::string &variant, const YamlLoader &y, const RobotModelHandler &h, int threads)
{
    Controller c;
    const OcpSetting s = ocpSetting(y);
    if (variant == "FWD")
    {
        c.ocp = std::make_shared<FwdWbdOCP>(s, h);
        c.pd = std::make_unique<FwdDynamicsPDControl>(h.model(), s.timestep, h.foot_ids());
    }
    else if (variant == "CFWD")
    {
        c.ocp = std::make_shared<ConstrainedFwdWbdOCP>(s, h);
        c.pd = std::make_unique<ConstrainedFwdDynamicsPDControl>(h.model(), s.timestep);
    }
    else if (variant == "ID")
    {
        c.ocp = std::make_shared<InvWbdOCP>(s, h);
        c.pd = std::make_unique<InvDynamicsPDControl>(h.model(), s.timestep, h.foot_ids());
    }
    else if (variant == "CID")
    {
        c.ocp = std::make_shared<CondensedInvWbdOCP>(s, h);
        c.pd = std::make_unique<CondensedInvDynamicsPDControl>(h.model(), s.timestep, h.foot_ids());
    }
    else
    {
        throw std::runtime_error("unknown variant " + variant);
    }
    c.ocp->createProblem(h.default_state(), y.num_steps);
    MPCSetting m;
    m.tol = y.tol;
    m.mu_init = y.mu_init;
    m.max_iters = y.max_iter;
    m.num_threads = threads;
    m.num_steps = y.num_steps;
    m.gait_type = y.gait_type;
    m.gait_period = y.gait_period;
    m.time_verbose = true; // the authors' timers of iterate() and of the horizon shift
    c.mpc = std::make_unique<MPC>(m, c.ocp);
    c.first_iters = static_cast<int>(c.mpc->solver_->results_.num_iters);
    c.first_conv = c.mpc->solver_->results_.conv;
    return c;
}

struct Case
{
    std::string id, variant;
    double vx = 0, vy = 0, wz = 0, T = 8, fx = 0, fy = 0, fz = 0, push_t = 0, push_dur = 0, latency = 0;
};

struct MpcInput
{
    double schedule_time;
    VectorXd x;
    std::vector<VectorXd> x_ref;
    std::vector<std::vector<Vector3d>> feet;
};

struct Result
{
    bool fell = false;
    std::string why = "-";
    double t_end = 0, err_lin = 0, err_vx = 0, err_vy = 0, err_wz = 0, err_z = 0, err_rp = 0, mean_vx = 0, x_end = 0;
    double wall = NAN, cpu = NAN, prim = NAN, dual = NAN, tau_rms = 0, z_min = 9;
    int solves = 0, first_iters = 0;
    bool first_conv = false;
};

double stepTo(double target, double t)
{
    // the keyboard changes a command by 0.1 per key: 0.1 every 0.1 s
    const double v = std::min(std::abs(target), 0.1 * std::floor(t / 0.1 + 1e-9));
    return target < 0 ? -v : v;
}

Result simulate(const Case &c, const YamlLoader &y, const RobotModelHandler &h, mjModel *m, int threads,
                std::ofstream *traj, std::vector<MpcInput> *record)
{
    Result r;
    std::unique_ptr<mjData, void (*)(mjData *)> dp(mj_makeData(m), mj_deleteData);
    mjData *d = dp.get();
    mj_forward(m, d);
    const int quat = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "imu_quat")];
    const int gyro = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "imu_gyro")];
    const int accel = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "imu_acc")];
    const int base = mj_name2id(m, mjOBJ_BODY, "base_link");

    Controller ctl = makeController(c.variant, y, h, threads);
    r.first_iters = ctl.first_iters;
    r.first_conv = ctl.first_conv;
    std::vector<VectorXd> xs, us, xs_new, us_new;
    std::vector<std::vector<bool>> con, con_new;
    std::vector<std::vector<double>> swing, swing_new;
    ctl.mpc->getOutput(xs, us, con, swing);
    double solve_end = 0.0, pending_at = -1.0;

    const int nq = h.model().nq, nv = h.model().nv;
    estimator::KalmanFilterEstimate est(h.model(), h.foot_names(), kDt);
    SafetyCheck safety;
    PassiveController passive(3.0);
    StandController stand;
    StatePlanner state_planner(h.model(), y.num_steps, y.timestep, h.default_state());
    FootPlanner foot_planner(y.num_steps, y.foot_max_swing_height);
    Eigen::Vector4d q_imu;
    Vector3d w_imu, a_imu;
    VectorXd q(12), dq(12), qc = VectorXd::Zero(12), dqc = qc, tc = qc, kp = qc, kd = qc, x(nq + nv);
    const VectorXd mpc_kp = y.joint_kp.replicate(4, 1), mpc_kd = y.joint_kd.replicate(4, 1);

    const double t_stand = 0.5, t_mpc = 5.0; // passive, then key '1' (stand up), then key '4' (trot)
    const double t_window = c.push_dur > 0 ? 0.0 : 3.0;
    double next_fire = t_mpc;
    std::vector<double> wall, cpu, prim, dual;
    double s2 = 0, sx = 0, sy = 0, sw = 0, sz = 0, srp = 0, stau = 0, mvx = 0;
    long n = 0;
    const long steps = std::lround((t_mpc + c.T) / kDt);
    for (long k = 0; k < steps; ++k)
    {
        const double t = static_cast<double>(k) * kDt;
        const double tm = t - t_mpc;
        // ---- simulator (unitree_sdk2_bridge.h: torque law, then one physics step)
        for (int i = 0; i < 12; ++i)
        {
            const int hw = kMotor[i];
            d->ctrl[hw] = tc(i) + kp(i) * (qc(i) - d->sensordata[hw]) + kd(i) * (dqc(i) - d->sensordata[hw + 12]);
        }
        const bool push = c.push_dur > 0 && tm >= c.push_t && tm < c.push_t + c.push_dur;
        d->xfrc_applied[6 * base] = push ? c.fx : 0.0;
        d->xfrc_applied[6 * base + 1] = push ? c.fy : 0.0;
        d->xfrc_applied[6 * base + 2] = push ? c.fz : 0.0;
        mj_step(m, d);
        for (int i = 0; i < 12; ++i)
        {
            q(i) = d->sensordata[kMotor[i]];
            dq(i) = d->sensordata[kMotor[i] + 12];
        }
        const mjtNum *sq = d->sensordata + quat;
        q_imu << sq[1], sq[2], sq[3], sq[0];
        w_imu << d->sensordata[gyro], d->sensordata[gyro + 1], d->sensordata[gyro + 2];
        a_imu << d->sensordata[accel], d->sensordata[accel + 1], d->sensordata[accel + 2];

        // ---- controller (main.cpp)
        if (pending_at >= 0 && t >= pending_at - 1e-9)
        {
            xs = xs_new;
            us = us_new;
            con = con_new;
            swing = swing_new;
            solve_end = pending_at;
            pending_at = -1.0;
        }
        est.update(q_imu, w_imu, a_imu, q, dq, con.front());
        x = est.getMeasuredState();
        const bool safe = safety.checkSafety(q_imu);
        Vector3d v_cmd = Vector3d::Zero(), w_cmd = Vector3d::Zero();
        if (tm >= -1e-9)
        {
            if (!safe || d->qpos[2] < 0.15 || !x.allFinite())
            {
                r.fell = true;
                r.why = safe ? "height" : "tilt>45deg";
                r.t_end = tm;
                break;
            }
            const double tc_ = tm < 0 ? 0 : tm;
            v_cmd.x() = stepTo(c.vx, tc_);
            v_cmd.y() = stepTo(c.vy, tc_);
            w_cmd.z() = stepTo(c.wz, tc_);
            ctl.mpc->setScheduleTime(tc_);
            state_planner.update(x, v_cmd, w_cmd);
            foot_planner.update(con, swing, est.getFootPositions(), ctl.mpc->swingPeriod());
            ctl.mpc->updateInput(x, state_planner.x_ref(), foot_planner.getFootPosInHorizon());
            ctl.pd->update(xs, us, std::max(0.0, t - solve_end), qc, dqc, tc);
            kp = mpc_kp;
            kd = mpc_kd;
            if (t >= next_fire - 1e-9 && pending_at < 0)
            {
                next_fire += y.mpc_loop_period;
                if (record)
                    record->push_back({tc_, x, state_planner.x_ref(), foot_planner.getFootPosInHorizon()});
                const double w0 = nowMs(CLOCK_MONOTONIC), c0 = nowMs(CLOCK_PROCESS_CPUTIME_ID);
                try
                {
                    ctl.mpc->iterate();
                }
                catch (const std::exception &e)
                {
                    r.fell = true;
                    r.why = "solver exception";
                    r.t_end = tm;
                    break;
                }
                wall.push_back(nowMs(CLOCK_MONOTONIC) - w0);
                cpu.push_back(nowMs(CLOCK_PROCESS_CPUTIME_ID) - c0);
                prim.push_back(ctl.mpc->solver_->results_.prim_infeas);
                dual.push_back(ctl.mpc->solver_->results_.dual_infeas);
                ctl.mpc->getOutput(xs_new, us_new, con_new, swing_new);
                pending_at = t + c.latency;
            }
        }
        else if (t >= t_stand)
        {
            stand.updateToStandUp(t, qc, dqc, tc, kp, kd);
        }
        else
        {
            passive.update(q, dq, qc, dqc, tc, kp, kd);
        }

        // ---- true state, for the metrics only
        if (tm >= 0)
        {
            const Eigen::Quaterniond Q(d->qpos[3], d->qpos[4], d->qpos[5], d->qpos[6]);
            const Vector3d vb = Q.conjugate() * Vector3d(d->qvel[0], d->qvel[1], d->qvel[2]);
            const Vector3d e = quatToZyx(Q);
            r.z_min = std::min(r.z_min, static_cast<double>(d->qpos[2]));
            if (tm >= t_window)
            {
                const double ex = vb.x() - v_cmd.x(), ey = vb.y() - v_cmd.y(), ew = d->qvel[5] - w_cmd.z();
                sx += ex * ex;
                sy += ey * ey;
                s2 += ex * ex + ey * ey;
                sw += ew * ew;
                sz += std::pow(d->qpos[2] - h.default_state()(2), 2);
                srp += e(1) * e(1) + e(2) * e(2);
                mvx += vb.x();
                for (int i = 0; i < 12; ++i)
                    stau += d->actuator_force[i] * d->actuator_force[i] / 12.0;
                ++n;
            }
            if (traj && k % 10 == 0)
                *traj << c.id << ',' << c.variant << ',' << tm << ',' << d->qpos[0] << ',' << d->qpos[1] << ','
                      << d->qpos[2] << ',' << vb.x() << ',' << vb.y() << ',' << d->qvel[5] << ',' << e(2) << ','
                      << e(1) << ',' << v_cmd.x() << '\n';
            r.t_end = tm + kDt;
        }
    }
    const double dn = std::max(1L, n);
    r.err_lin = std::sqrt(s2 / dn);
    r.err_vx = std::sqrt(sx / dn);
    r.err_vy = std::sqrt(sy / dn);
    r.err_wz = std::sqrt(sw / dn);
    r.err_z = std::sqrt(sz / dn);
    r.err_rp = std::sqrt(srp / dn);
    r.tau_rms = std::sqrt(stau / dn);
    r.mean_vx = mvx / dn;
    r.x_end = d->qpos[0];
    r.solves = static_cast<int>(wall.size());
    r.wall = median(wall);
    r.cpu = median(cpu);
    r.prim = median(prim);
    r.dual = median(dual);
    return r;
}

std::vector<Case> readCases(const std::string &path)
{
    std::vector<Case> out;
    std::ifstream in(path);
    std::string line;
    std::getline(in, line); // header
    while (std::getline(in, line))
    {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream s(line);
        Case c;
        if (s >> c.id >> c.variant >> c.vx >> c.vy >> c.wz >> c.T >> c.fx >> c.fy >> c.fz >> c.push_t >> c.push_dur >> c.latency)
            out.push_back(c);
    }
    return out;
}
} // namespace

int main(int argc, char **argv)
{
    if (argc < 7)
    {
        std::cerr << "see the header of lockstep.cpp for the arguments\n";
        return 2;
    }
    const std::string mode = argv[1];
    YamlLoader y(argv[2]);
    char err[1000] = "";
    mjModel *m = mj_loadXML(argv[3], nullptr, err, sizeof(err));
    if (!m)
    {
        std::cerr << err << std::endl;
        return 2;
    }
    const RobotModelHandler h(BENCH_URDF, y.default_configuration, y.foot_link_names, y.collision_pairs);
    const int threads = std::atoi(argv[6]);
    std::ofstream out(argv[5]);

    if (mode == "sim")
    {
        std::unique_ptr<std::ofstream> traj;
        if (argc > 7)
        {
            traj = std::make_unique<std::ofstream>(argv[7]);
            *traj << "id,variant,t,x,y,z,vx,vy,wz,roll,pitch,vx_cmd\n";
        }
        out << "id,variant,vx,vy,wz,T,push_fx,push_fy,push_fz,push_t,push_dur,latency,fell,why,t_end,rmse_lin,rmse_vx,rmse_vy,"
               "rmse_wz,rmse_z,rms_rollpitch,mean_vx,x_end,z_min,tau_rms,solves,wall_ms,cpu_ms,prim,dual,"
               "first_iters,first_conv\n";
        for (const Case &c : readCases(argv[4]))
        {
            const Result r = simulate(c, y, h, m, threads, traj.get(), nullptr);
            out << c.id << ',' << c.variant << ',' << c.vx << ',' << c.vy << ',' << c.wz << ',' << c.T << ',' << c.fx
                << ',' << c.fy << ',' << c.fz << ',' << c.push_t << ',' << c.push_dur << ',' << c.latency << ',' << r.fell << ','
                << r.why << ',' << r.t_end << ',' << r.err_lin << ',' << r.err_vx << ',' << r.err_vy << ',' << r.err_wz
                << ',' << r.err_z << ',' << r.err_rp << ',' << r.mean_vx << ',' << r.x_end << ',' << r.z_min << ','
                << r.tau_rms << ',' << r.solves << ',' << r.wall << ',' << r.cpu << ',' << r.prim << ',' << r.dual
                << ',' << r.first_iters << ',' << r.first_conv << std::endl;
        }
    }
    else if (mode == "replay" && argc > 7)
    {
        // Record the MPC inputs of one closed-loop walk per formulation, then let all four formulations solve
        // the same inputs, interleaved solve by solve with a rotating order.
        out << "source,rep,k,variant,wall_ms,shift_ms,cpu_ms,prim,dual\n";
        for (const std::string &src : kVariants)
        {
            Case c;
            c.id = "rec";
            c.variant = src;
            c.vx = std::atof(argv[4]);
            c.T = 5;
            std::vector<MpcInput> in;
            const Result r = simulate(c, y, h, m, threads, nullptr, &in);
            std::cerr << "recorded " << in.size() << " inputs from " << src << ", fell=" << r.fell << std::endl;
            for (int rep = 0; rep < std::atoi(argv[7]); ++rep)
            {
                std::vector<Controller> ctl;
                for (const std::string &v : kVariants)
                    ctl.push_back(makeController(v, y, h, threads));
                for (size_t k = 0; k < in.size(); ++k)
                    for (size_t j = 0; j < ctl.size(); ++j)
                    {
                        const size_t i = (j + k) % ctl.size();
                        MPC &mpc = *ctl[i].mpc;
                        mpc.setScheduleTime(in[k].schedule_time);
                        mpc.updateInput(in[k].x, in[k].x_ref, in[k].feet);
                        const double w0 = nowMs(CLOCK_MONOTONIC), c0 = nowMs(CLOCK_PROCESS_CPUTIME_ID);
                        const auto shift0 = mpc.recede_timer_.total_ns_;
                        mpc.iterate();
                        const double shift = 1e-6 * static_cast<double>(mpc.recede_timer_.total_ns_ - shift0);
                        const double w1 = nowMs(CLOCK_MONOTONIC), c1 = nowMs(CLOCK_PROCESS_CPUTIME_ID);
                        out << src << ',' << rep << ',' << k << ',' << kVariants[i] << ',' << w1 - w0 << ','
                            << shift << ',' << c1 - c0 << ',' << mpc.solver_->results_.prim_infeas << ','
                            << mpc.solver_->results_.dual_infeas << '\n';
                    }
            }
        }
    }
    mj_deleteModel(m);
    return 0;
}
