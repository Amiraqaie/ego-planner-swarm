#include "bspline_opt/bspline_optimizer.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

using ego_planner::BsplineOptimizer;

namespace
{
double evaluate(const BsplineOptimizer &optimizer, const Eigen::MatrixXd &points)
{
  double cost;
  Eigen::MatrixXd gradient = Eigen::MatrixXd::Zero(3, points.cols());
  optimizer.calcGlobalTrackingCost(points, cost, gradient);
  return cost;
}

void require(bool condition, const char *message)
{
  if (!condition)
    throw std::runtime_error(message);
}
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    BsplineOptimizer optimizer;
    const auto tracking_options = rclcpp::NodeOptions().append_parameter_override("optimization/global_tracking_enabled", true);
    optimizer.setParam(rclcpp::Node::make_shared("global_tracking_cost_test", tracking_options));
    const std::vector<Eigen::Vector3d> reference{{0, 0, 0}, {0, 0, 0}, {10, 0, 0}};
    optimizer.setGlobalTrackingReference(reference);

    Eigen::MatrixXd q(3, 6);
    q.row(0) << 2, 3, 4, 5, 6, 7;
    q.row(1).setConstant(0.2);
    q.row(2).setZero();
    Eigen::MatrixXd gradient = Eigen::MatrixXd::Zero(3, q.cols());
    double cost;
    optimizer.calcGlobalTrackingCost(q, cost, gradient);
    require(cost == 0.0 && gradient.isZero(0.0), "Inside the corridor, cost and gradient must be zero");

    q.row(1).setConstant(0.9);
    optimizer.calcGlobalTrackingCost(q, cost, gradient);
    require(std::abs(cost - 0.25) < 1e-12, "Expected mean squared excess distance to the reference segment");
    constexpr double step = 1e-6;
    for (Eigen::Index i = 0; i < q.size(); ++i)
    {
      q(i) += step;
      const double plus = evaluate(optimizer, q);
      q(i) -= 2 * step;
      const double minus = evaluate(optimizer, q);
      q(i) += step;
      require(std::abs((plus - minus) / (2 * step) - gradient(i)) < 1e-7,
              "Analytic gradient differs from finite differences");
    }

    optimizer.setGlobalTrackingReference({});
    gradient.setOnes();
    optimizer.calcGlobalTrackingCost(q, cost, gradient);
    require(cost == 0.0 && (gradient.array() == 1.0).all(), "Clearing the reference must leave the base gradient intact");

    BsplineOptimizer disabled;
    const auto options = rclcpp::NodeOptions().append_parameter_override("optimization/global_tracking_enabled", false);
    disabled.setParam(rclcpp::Node::make_shared("global_tracking_disabled_test", options));
    disabled.setGlobalTrackingReference(reference);
    disabled.calcGlobalTrackingCost(q, cost, gradient);
    require(cost == 0.0 && (gradient.array() == 1.0).all(), "Disabled tracking must leave the base gradient intact");
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
