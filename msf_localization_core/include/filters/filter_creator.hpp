#pragma once

#include "filters/ekf.hpp"
#include "filters/eskf.hpp"
#include "filters/filter.hpp"
#include "filters/lkf.hpp"
#include "filters/ukf.hpp"

#include <memory>
#include <string>

namespace msf_localization_core {

/**
* @brief Kalman Filter Creator.
*/
class FilterCreator {
public:
  static std::unique_ptr<Filter>
  create_filter(const std::string &filter_type,
              const Filter::StateVector &x0,
              const Filter::StateCovarianceMatrix &P0);
};

} // namespace msf_localization_core