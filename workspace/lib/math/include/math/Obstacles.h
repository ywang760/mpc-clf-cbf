#pragma once

#include <Eigen/Core>

namespace math {

template <typename T, unsigned int DIM>
struct SphereObstacle {
    Eigen::Matrix<T, DIM, 1> center = Eigen::Matrix<T, DIM, 1>::Zero();
    T radius = T(0);
};

} // namespace math
