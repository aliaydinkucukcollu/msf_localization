#include "filters/filter_creator.hpp"
#include "filters/ekf.hpp"
#include "filters/eskf.hpp"
#include "filters/lkf.hpp"
#include "filters/ukf.hpp"
#include <memory>
#include <stdexcept>

namespace msf_localization_core {

std::unique_ptr<Filter>
FilterCreator::create_filter(const std::string &filter_type, 
                            const Filter::StateVector &x0,
                            const Filter::StateCovarianceMatrix &P0) {
  if (filter_type == "LKF") {
    return std::make_unique<LinearKalmanFilter>(x0, P0);
  }

  if (filter_type == "EKF") {
    return std::make_unique<ExtendedKalmanFilter>(x0, P0);
  }

  if (filter_type == "UKF") {
    return std::make_unique<UnscentedKalmanFilter>(x0, P0);
  }

  if (filter_type == "ESKF") {
    return std::make_unique<ErrorStateKalmanFilter>(x0, P0);
  }

  throw std::invalid_argument("Unknown Filter Type: " + filter_type +
                              "\n Supported Filter Types: LKF, EKF, UKF, ESKF\n");
}

} // namespace msf_localization_core