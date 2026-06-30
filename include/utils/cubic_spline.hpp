#pragma once
#include <iostream>
#include <vector>

class CubicSpline
{
public:
    struct Node
    {
        double time;
        double position;
        double velocity;
    };

    CubicSpline(Node start, Node end);

    double position(double time) const;

    double velocity(double time) const;

    double acceleration(double time) const;

    double startTimeDerivative(double t) const;

    double finalTimeDerivative(double t) const;

    Node start_;
    Node end_;

private:
    double normalizedTime(double t) const;

    double t0_;
    double t1_;
    double dt_;

    double c0_;
    double c1_;
    double c2_;
    double c3_;

    double dc0_; // derivative w.r.t. dt_
    double dc1_; // derivative w.r.t. dt_
    double dc2_; // derivative w.r.t. dt_
    double dc3_; // derivative w.r.t. dt_
};

class MultiCubicSpline
{
public:
    MultiCubicSpline() = default;
    MultiCubicSpline(std::vector<CubicSpline::Node> nodes);

    double position(double time) const;

    double velocity(double time) const;

    double acceleration(double time) const;

    const std::vector<CubicSpline::Node> &nodes() const
    {
        return nodes_;
    }

    friend std::ostream &operator<<(std::ostream &os, const MultiCubicSpline &spline)
    {
        os << "MultiCubicSpline Nodes:\n";
        os << "Time:      | ";
        for (size_t i = 0; i < spline.nodes_.size(); ++i)
        {
            os << spline.nodes_[i].time << " | ";
        }
        os << "\nPosition:  | ";
        for (size_t i = 0; i < spline.nodes_.size(); ++i)
        {
            os << spline.nodes_[i].position << " | ";
        }
        os << "\nVelocity:  | ";
        for (size_t i = 0; i < spline.nodes_.size(); ++i)
        {
            os << spline.nodes_[i].velocity << " | ";
        }
        return os;
    }

private:
    std::vector<CubicSpline::Node> nodes_;
    std::vector<CubicSpline> cubic_splines_;
};