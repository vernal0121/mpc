#pragma once
#include <Eigen/Dense>

namespace pi12 {

inline void addWeightedTask(Eigen::MatrixXd& hessian, Eigen::VectorXd& gradient,
                            const Eigen::MatrixXd& task, const Eigen::VectorXd& target,
                            double weight) {
  hessian.noalias() += weight * task.transpose() * task;
  gradient.noalias() += weight * task.transpose() * target;
}

}  // namespace pi12

