#pragma once
#include <queue>
#include <fstream>
#include "Eigen/Dense"

#include <vector>
#include <string>

Eigen::VectorXi vectorBoolToEigen(const std::vector<bool> &vec);


class Logger
{
public:
    Logger();
    void loadData(double time,
                  const Eigen::Vector3d &body_pos, const Eigen::Vector3d &body_vel,
                  const Eigen::Vector4d &quat_body, const Eigen::Vector3d &body_angvel,
                  const Eigen::VectorXd &q_est, const Eigen::VectorXd &q_cmd,
                  const Eigen::VectorXd &tau_est, const Eigen::VectorXd &tau_cmd,
                  const Eigen::Vector3d &body_vel_cmd);
    void saveData();

private:
    template <typename Scalar>
    void appendMat(const Eigen::DenseBase<Scalar> &mat);

    template <typename Scalar>
    void appendVar(const Scalar &var);
    void initHeadersIfNeeded(const Eigen::VectorXd &q_est,
                             const Eigen::VectorXd &q_cmd,
                             const Eigen::VectorXd &tau_est,
                             const Eigen::VectorXd &tau_cmd);
    void appendIndexedHeaders(const std::string &prefix, int size);
    std::string getTime();

    static constexpr int MAX_ROW = 60000;      // 最多保存的数据行数。超过后前面的数据会被舍弃掉
    static constexpr int MAX_COL = 300;        // 一行最多能保存的数据个数
    int var_count;                             // 运行一次保存的变量的数量，即csv文件中一行的数据数量
    int run_times;                             // 运行的次数
    std::deque<double> logger_buffer[MAX_COL]; // 队列容器，用来保存运行中的所有需要保存的数据
    std::vector<std::string> headers_;
};
