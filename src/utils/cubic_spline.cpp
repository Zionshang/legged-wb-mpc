#include "utils/cubic_spline.hpp"
#include <assert.h>

CubicSpline::CubicSpline(Node start, Node end)
{
  start_ = start;
  end_ = end;
  assert(start.time < end.time);
  t0_ = start.time;
  t1_ = end.time;
  dt_ = end.time - start.time;

  double dp = end.position - start.position;
  double dv = end.velocity - start.velocity;

  dc0_ = 0.0;
  dc1_ = start.velocity;
  dc2_ = -(3.0 * start.velocity + dv);
  dc3_ = (2.0 * start.velocity + dv);

  c0_ = dc0_ * dt_ + start.position;
  c1_ = dc1_ * dt_;
  c2_ = dc2_ * dt_ + 3.0 * dp;
  c3_ = dc3_ * dt_ - 2.0 * dp;
}

double CubicSpline::position(double time) const
{
  double tn = normalizedTime(time);
  return c3_ * tn * tn * tn + c2_ * tn * tn + c1_ * tn + c0_;
}

double CubicSpline::velocity(double time) const
{
  double tn = normalizedTime(time);
  return (3.0 * c3_ * tn * tn + 2.0 * c2_ * tn + c1_) / dt_;
}

double CubicSpline::acceleration(double time) const
{
  double tn = normalizedTime(time);
  return (6.0 * c3_ * tn + 2.0 * c2_) / (dt_ * dt_);
}

double CubicSpline::startTimeDerivative(double t) const
{
  double tn = normalizedTime(t);
  double dCoff = -(dc3_ * tn * tn * tn + dc2_ * tn * tn + dc1_ * tn + dc0_);
  double dTn = -(t1_ - t) / (dt_ * dt_);
  return velocity(t) * dt_ * dTn + dCoff;
}

double CubicSpline::finalTimeDerivative(double t) const
{
  double tn = normalizedTime(t);
  double dCoff = (dc3_ * tn * tn * tn + dc2_ * tn * tn + dc1_ * tn + dc0_);
  double dTn = -(t - t0_) / (dt_ * dt_);
  return velocity(t) * dt_ * dTn + dCoff;
}

double CubicSpline::normalizedTime(double t) const
{
  return (t - t0_) / dt_;
}

MultiCubicSpline::MultiCubicSpline(std::vector<CubicSpline::Node> nodes) : nodes_(std::move(nodes))
{
  cubic_splines_.reserve(nodes_.size() - 1);
  for (int i = 0; i < nodes_.size() - 1; i++)
  {
    cubic_splines_.emplace_back(nodes_[i], nodes_[i + 1]);
  }
}

double MultiCubicSpline::position(double time) const
{
  for (int i = 0; i < nodes_.size() - 1; i++)
  {
    if (time >= nodes_[i].time && time < nodes_[i + 1].time)
    {
      return cubic_splines_[i].position(time);
    }
  }

  if (time < nodes_.front().time)
    return cubic_splines_.front().position(time);
  if (time > nodes_.back().time)
    return cubic_splines_.back().position(time);
  return 0;
}

double MultiCubicSpline::velocity(double time) const
{
  for (int i = 0; i < nodes_.size() - 1; i++)
  {
    if (time >= nodes_[i].time && time < nodes_[i + 1].time)
    {
      return cubic_splines_[i].velocity(time);
    }
  }

  if (time < nodes_.front().time)
    return cubic_splines_.front().velocity(time);
  if (time > nodes_.back().time)
    return cubic_splines_.back().velocity(time);
  return 0;
}

double MultiCubicSpline::acceleration(double time) const
{
  for (int i = 0; i < nodes_.size() - 1; i++)
  {
    if (time >= nodes_[i].time && time < nodes_[i + 1].time)
    {
      return cubic_splines_[i].acceleration(time);
    }
  }

  if (time < nodes_.front().time)
    return cubic_splines_.front().acceleration(time);
  if (time > nodes_.back().time)
    return cubic_splines_.back().acceleration(time);
  return 0;
}
