#pragma once

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include <string>
#include <iostream>
#include <vector>
#include <utility>
#include <stdexcept>

/**
 * 结构体用于存储YAML配置文件中的参数
 */
struct YamlLoader
{
    std::string ocp_variant;

    // OCP setting
    Eigen::VectorXd w_basepos;
    Eigen::VectorXd w_basevel;
    Eigen::VectorXd w_baseacc;
    Eigen::VectorXd w_legpos;
    Eigen::VectorXd w_legvel;
    Eigen::VectorXd w_force;
    Eigen::VectorXd w_foot;
    Eigen::VectorXd w_legacc;
    Eigen::VectorXd w_legtau;
    Eigen::VectorXd joint_kp;
    Eigen::VectorXd joint_kd;
    Eigen::Vector3d contact_baumgarte_kp;
    Eigen::Vector3d contact_baumgarte_kd;

    // MPC setting
    int num_steps;
    double timestep;
    int max_iter;
    int num_threads;
    double mpc_loop_period;
    double tol;
    double mu_init;
    std::string gait_type;
    double gait_period;
    bool time_verbose;
    double foot_max_swing_height;

    // Dynamic setting
    double friction;
    bool kinematics_limits;
    bool torque_limits;
    bool collision_avoidance;
    double collision_min_distance;
    std::vector<std::pair<std::string, std::string>> collision_pairs;

    Eigen::VectorXd default_configuration;
    std::vector<std::string> foot_link_names;

    YamlLoader(const std::string &filepath)
    {
        try
        {
            YAML::Node config = YAML::LoadFile(filepath);

            ocp_variant = config["ocp_variant"] ? config["ocp_variant"].as<std::string>() : "CFWD";

            // 读取OCP setting
            w_basepos = yamlSequenceToEigen(config["w_basepos"]);
            w_basevel = yamlSequenceToEigen(config["w_basevel"]);
            w_baseacc = yamlSequenceToEigen(config["w_baseacc"]);
            w_legpos = yamlSequenceToEigen(config["w_legpos"]);
            w_legvel = yamlSequenceToEigen(config["w_legvel"]);
            w_force = yamlSequenceToEigen(config["w_force"]);
            w_foot = yamlSequenceToEigen(config["w_foot"]);
            w_legacc = yamlSequenceToEigen(config["w_legacc"]);
            w_legtau = yamlSequenceToEigen(config["w_legtau"]);
            joint_kp = yamlSequenceToEigen(config["joint_kp"]);
            joint_kd = yamlSequenceToEigen(config["joint_kd"]);
            contact_baumgarte_kp = yamlSequenceToVec3(config["contact_baumgarte_kp"], Eigen::Vector3d::Zero());
            contact_baumgarte_kd = yamlSequenceToVec3(config["contact_baumgarte_kd"], Eigen::Vector3d::Zero());

            // 读取MPC setting
            num_steps = config["num_steps"].as<int>();
            timestep = config["timestep"].as<double>();
            max_iter = config["max_iter"].as<int>();
            num_threads = config["num_threads"].as<int>();
            mpc_loop_period = config["mpc_loop_period"].as<double>();
            tol = config["tol"].as<double>();
            mu_init = config["mu_init"].as<double>();
            gait_type = config["gait_type"].as<std::string>();
            gait_period = config["gait_period"].as<double>();
            time_verbose = config["time_verbose"] ? config["time_verbose"].as<bool>() : false;
            foot_max_swing_height = config["foot_max_swing_height"] ? config["foot_max_swing_height"].as<double>() : 0.1;

            // 读取Dynamic setting
            friction = config["friction"].as<double>();
            kinematics_limits = config["kinematics_limits"] ? config["kinematics_limits"].as<bool>() : false;
            torque_limits = config["torque_limits"] ? config["torque_limits"].as<bool>() : false;
            collision_avoidance = config["collision_avoidance"] ? config["collision_avoidance"].as<bool>() : false;
            collision_min_distance = config["collision_min_distance"] ? config["collision_min_distance"].as<double>() : 0.02;
            collision_pairs = yamlSequenceToStringPairs(config["collision_pairs"]);

            default_configuration = yamlSequenceToEigen(config["default_configuration"]);
            foot_link_names = yamlSequenceToStringVector(config["foot_link_names"]);
        }
        catch (const std::exception &e)
        {
            std::cerr << "Error loading YAML file: " << e.what() << std::endl;
        }
    }

    /**
     * 将YAML序列转换为Eigen::VectorXd
     */
    Eigen::VectorXd yamlSequenceToEigen(const YAML::Node &node)
    {
        if (!node.IsSequence())
        {
            throw std::runtime_error("YAML node is not a sequence");
        }

        Eigen::VectorXd vec(node.size());
        for (size_t i = 0; i < node.size(); ++i)
        {
            vec(i) = node[i].as<double>();
        }
        return vec;
    }

    Eigen::Vector3d yamlSequenceToVec3(const YAML::Node &node, const Eigen::Vector3d &default_value)
    {
        if (!node || !node.IsSequence() || node.size() != 3)
        {
            return default_value;
        }
        Eigen::Vector3d vec;
        for (size_t i = 0; i < 3; ++i)
        {
            vec(static_cast<Eigen::Index>(i)) = node[i].as<double>();
        }
        return vec;
    }

    /**
     * 从YAML节点读取std::vector<std::string>
     */
    std::vector<std::string> yamlSequenceToStringVector(const YAML::Node &node)
    {
        std::vector<std::string> result;
        if (!node.IsSequence())
            return result;
        for (const auto &item : node)
        {
            result.push_back(item.as<std::string>());
        }
        return result;
    }

    /**
     * 从YAML节点读取std::vector<std::pair<std::string, std::string>>
     * 期望格式: [[front_foot, rear_foot], ...]
     */
    std::vector<std::pair<std::string, std::string>> yamlSequenceToStringPairs(const YAML::Node &node)
    {
        std::vector<std::pair<std::string, std::string>> result;
        if (!node || !node.IsSequence())
            return result;
        for (const auto &item : node)
        {
            if (!item.IsSequence() || item.size() != 2)
                continue;
            result.emplace_back(item[0].as<std::string>(), item[1].as<std::string>());
        }
        return result;
    }

    void printParams() const
    {
        std::cout << "===== Weight Settings =====" << std::endl;
        std::cout << "w_basepos: " << w_basepos.transpose() << std::endl;
        std::cout << "w_basevel: " << w_basevel.transpose() << std::endl;
        std::cout << "w_baseacc: " << w_baseacc.transpose() << std::endl;
        std::cout << "w_legpos: " << w_legpos.transpose() << std::endl;
        std::cout << "w_legvel: " << w_legvel.transpose() << std::endl;
        std::cout << "w_force: " << w_force.transpose() << std::endl;
        std::cout << "w_foot: " << w_foot.transpose() << std::endl;
        std::cout << "w_legacc: " << w_legacc.transpose() << std::endl;
        std::cout << "joint_kp: " << joint_kp.transpose() << std::endl;
        std::cout << "joint_kd: " << joint_kd.transpose() << std::endl;
        std::cout << "contact_baumgarte_kp: " << contact_baumgarte_kp.transpose() << std::endl;
        std::cout << "contact_baumgarte_kd: " << contact_baumgarte_kd.transpose() << std::endl;

        std::cout << "\n===== MPC Settings =====" << std::endl;
        std::cout << "ocp_variant: " << ocp_variant << std::endl;
        std::cout << "num_steps: " << num_steps << std::endl;
        std::cout << "timestep: " << timestep << std::endl;
        std::cout << "max_iter: " << max_iter << std::endl;
        std::cout << "tol: " << tol << std::endl;
        std::cout << "mu_init: " << mu_init << std::endl;
        std::cout << "mpc_loop_period: " << mpc_loop_period << std::endl;
        std::cout << "gait_type: " << gait_type << std::endl;
        std::cout << "gait_period: " << gait_period << std::endl;
        std::cout << "foot_max_swing_height: " << foot_max_swing_height << std::endl;
        std::cout << "time_verbose: " << std::boolalpha << time_verbose << std::noboolalpha << std::endl;

        std::cout << "\n===== Dynamic Settings =====" << std::endl;
        std::cout << "friction: " << friction << std::endl;
        std::cout << "kinematics_limits: " << std::boolalpha << kinematics_limits << std::noboolalpha << std::endl;
        std::cout << "torque_limits: " << std::boolalpha << torque_limits << std::noboolalpha << std::endl;
        std::cout << "collision_avoidance: " << std::boolalpha << collision_avoidance << std::noboolalpha << std::endl;
        std::cout << "collision_min_distance: " << collision_min_distance << std::endl;
        std::cout << "collision_pairs: ";
        for (const auto &pair : collision_pairs)
        {
            std::cout << "[" << pair.first << ", " << pair.second << "] ";
        }
        std::cout << std::endl;

        std::cout << "default_configuration: " << default_configuration.transpose() << std::endl;
    }
};
