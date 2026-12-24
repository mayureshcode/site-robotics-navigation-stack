// Host-only numerical test driver. No DDS, timers, navigation or motor I/O.
#include <chrono>
#include <iomanip>
#include <iostream>
#include "robot_localization/ekf.hpp"

int main() {
  robot_localization::Ekf filter;
  Eigen::MatrixXd q = Eigen::MatrixXd::Zero(15, 15);
  for (int i = 0; i < 15; ++i) {
    if (!(std::cin >> q(i,i))) return 2;
  }
  filter.setProcessNoiseCovariance(q);
  int64_t stamp;
  int count;
  std::cout << std::setprecision(15);
  while (std::cin >> stamp >> count) {
    robot_localization::Measurement m;
    m.time_ = rclcpp::Time(stamp);
    m.measurement_ = Eigen::VectorXd::Zero(15);
    m.covariance_ = Eigen::MatrixXd::Zero(15, 15);
    m.update_vector_.assign(15, false);
    // Mirror robot_localization's forceTwoD constraint.
    for (int i : {2, 3, 4, 8, 9, 10, 14}) {
      m.update_vector_[i] = true;
      m.covariance_(i,i) = 1e-6;
    }
    for (int n = 0; n < count; ++n) {
      int i;
      double v, var;
      if (!(std::cin >> i >> v >> var) || i < 0 || i >= 15 || var <= 0) return 3;
      m.update_vector_[i] = true;
      m.measurement_[i] = v;
      m.covariance_(i,i) = var;
    }
    const auto start = std::chrono::steady_clock::now();
    filter.processMeasurement(m);
    auto dt = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now()-start);
    const auto &x = filter.getState();
    std::cout << x[0] << ' ' << x[1] << ' ' << x[5] << ' ' << dt.count() << '\n';
  }
  return std::cin.eof() ? 0 : 1;
}
