#include "utils/logger.hpp"
#include <filesystem>
#include <iostream>
#include <stdexcept>

Eigen::VectorXi vectorBoolToEigen(const std::vector<bool> &vec)
{
    Eigen::VectorXi eigen_vec(vec.size());
    for (size_t i = 0; i < vec.size(); ++i)
    {
        eigen_vec(i) = vec[i] ? 1 : 0;
    }
    return eigen_vec;
}

Logger::Logger()
{
    var_count = 0;
    run_times = 0;
}

void Logger::loadData(double time,
                      const Eigen::Vector3d &body_pos, const Eigen::Vector3d &body_vel,
                      const Eigen::Vector4d &quat_body, const Eigen::Vector3d &body_angvel,
                      const Eigen::VectorXd &q_est, const Eigen::VectorXd &q_cmd,
                      const Eigen::VectorXd &tau_est, const Eigen::VectorXd &tau_cmd,
                      const Eigen::Vector3d &body_vel_cmd)
{
    initHeadersIfNeeded(q_est, q_cmd, tau_est, tau_cmd);

    appendVar(time); // 0

    appendMat(body_pos);    // 1,2,3
    appendMat(body_vel);    // 4,5,6
    appendMat(quat_body);   // 7,8,9,10
    appendMat(body_angvel); // 11,12,13

    appendMat(q_est);        // 14~25
    appendMat(q_cmd);        // 26~37
    appendMat(tau_est);      // 38~49
    appendMat(tau_cmd);      // 50~61
    appendMat(body_vel_cmd); // 62,63,64

    var_count = 0;
    run_times++;
}

void Logger::saveData()
{
    const std::filesystem::path log_dir = "../log";
    std::error_code ec;
    std::filesystem::create_directories(log_dir, ec);
    if (ec)
    {
        std::cerr << "[Save log] failed to create log directory: " << log_dir
                  << ", error: " << ec.message() << std::endl;
        return;
    }

    std::string fileName = log_dir.string() + "/";
    std::ofstream fout;
    fileName += getTime();
    fileName += ".csv";
    fout.open(fileName, std::ios::out);
    if (!fout.is_open())
    {
        std::cerr << "[Save log] failed to open file: " << fileName << std::endl;
        return;
    }

    if (run_times > MAX_ROW)
        run_times = MAX_ROW;

    if (!headers_.empty())
    {
        const size_t cols = headers_.size();
        for (size_t j = 0; j < cols; ++j)
        {
            fout << headers_[j];
            if (j + 1 < cols)
                fout << ",";
        }
        fout << std::endl;
    }

    for (int i = 0; i < run_times; i++)
    {
        for (size_t j = 0; j < headers_.size(); j++)
        {
            if (i >= static_cast<int>(logger_buffer[j].size()))
                break;
            fout << logger_buffer[j].at(i);
            if (j + 1 < headers_.size())
                fout << ",";
        }
        fout << std::endl;
    }
    std::cout << "[Save log] file writed" << std::endl;
    fout.close();
    std::cout << "[Save log] " << fileName << std::endl;
}

/**
 * @brief 添加矩阵数据
 * @param mat 添加的矩阵数据
 */
template <typename Scalar>
void Logger::appendMat(const Eigen::DenseBase<Scalar> &mat)
{
    for (int i = 0; i < mat.rows(); i++)
        for (int j = 0; j < mat.cols(); j++)
        {
            logger_buffer[var_count].push_back(mat(i, j));

            if (run_times > MAX_ROW)
                logger_buffer[var_count].pop_front();

            var_count++;
        }
}

/**
 * @brief 添加单个变量
 * @param var 添加的单个变量
 */
template <typename Scalar>
void Logger::appendVar(const Scalar &var)
{
    logger_buffer[var_count].push_back(var);

    if (run_times > MAX_ROW)
        logger_buffer[var_count].pop_front();

    var_count++;
}

/**
 * @brief get current system time, used as file name
 */
std::string Logger::getTime()
{
    time_t timep;
    time(&timep);
    char tmp[64];
    strftime(tmp, sizeof(tmp), "%Y_%m_%d_%H_%M_%S", localtime(&timep));
    return tmp;
}

void Logger::initHeadersIfNeeded(const Eigen::VectorXd &q_est,
                                 const Eigen::VectorXd &q_cmd,
                                 const Eigen::VectorXd &tau_est,
                                 const Eigen::VectorXd &tau_cmd)
{
    if (!headers_.empty())
    {
        return;
    }

    headers_.reserve(1 + 3 + 3 + 4 + 3 + q_est.size() + q_cmd.size() + tau_est.size() + tau_cmd.size() + 3);
    headers_.push_back("time");
    headers_.insert(headers_.end(), {"body_pos_x", "body_pos_y", "body_pos_z"});
    headers_.insert(headers_.end(), {"body_vel_x", "body_vel_y", "body_vel_z"});
    headers_.insert(headers_.end(), {"quat_x", "quat_y", "quat_z", "quat_w"});
    headers_.insert(headers_.end(), {"body_angvel_x", "body_angvel_y", "body_angvel_z"});

    appendIndexedHeaders("q_est", static_cast<int>(q_est.size()));
    appendIndexedHeaders("q_cmd", static_cast<int>(q_cmd.size()));
    appendIndexedHeaders("tau_est", static_cast<int>(tau_est.size()));
    appendIndexedHeaders("tau_cmd", static_cast<int>(tau_cmd.size()));
    headers_.insert(headers_.end(), {"body_vel_cmd_x", "body_vel_cmd_y", "body_vel_cmd_z"});

    if (headers_.size() > MAX_COL)
    {
        throw std::runtime_error("Logger header count exceeds MAX_COL");
    }
}

void Logger::appendIndexedHeaders(const std::string &prefix, int size)
{
    for (int i = 0; i < size; ++i)
    {
        headers_.push_back(prefix + "_" + std::to_string(i));
    }
}
