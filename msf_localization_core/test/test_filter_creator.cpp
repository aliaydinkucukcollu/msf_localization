#include <stdexcept>

#include <gtest/gtest.h>

#include "filters/filter_creator.hpp"
#include "test_helpers.hpp"

using namespace msf_localization_core;
using namespace msf_test;

TEST(FilterCreator, CreatesLinearKalmanFilter) {
  const auto filter = FilterCreator::create_filter("LKF", sample_state(), default_P0());

  ASSERT_NE(filter, nullptr);
  EXPECT_NE(dynamic_cast<LinearKalmanFilter *>(filter.get()), nullptr);
  EXPECT_TRUE(matrices_near(filter->get_state(), sample_state(), 0.0));
}

TEST(FilterCreator, CreatesExtendedKalmanFilter) {
  const auto filter = FilterCreator::create_filter("EKF", sample_state(), default_P0());

  ASSERT_NE(filter, nullptr);
  EXPECT_NE(dynamic_cast<ExtendedKalmanFilter *>(filter.get()), nullptr);
  EXPECT_TRUE(matrices_near(filter->get_covariance(), default_P0(), 0.0));
}

TEST(FilterCreator, CreatesUnscentedKalmanFilter) {
  const auto filter = FilterCreator::create_filter("UKF", sample_state(), default_P0());

  ASSERT_NE(filter, nullptr);
  EXPECT_NE(dynamic_cast<UnscentedKalmanFilter *>(filter.get()), nullptr);
}

TEST(FilterCreator, CreatesErrorStateKalmanFilter) {
  const auto filter = FilterCreator::create_filter("ESKF", sample_state(), default_P0());

  ASSERT_NE(filter, nullptr);
  EXPECT_NE(dynamic_cast<ErrorStateKalmanFilter *>(filter.get()), nullptr);
  EXPECT_TRUE(matrices_near(filter->get_covariance(), default_P0(), 1e-12));
}

TEST(FilterCreator, RejectsUnknownFilterType) {
  EXPECT_THROW(FilterCreator::create_filter("PF", sample_state(), default_P0()),
               std::invalid_argument);
  EXPECT_THROW(FilterCreator::create_filter("", sample_state(), default_P0()),
               std::invalid_argument);

  // filter names are case sensitive
  EXPECT_THROW(FilterCreator::create_filter("ukf", sample_state(), default_P0()),
               std::invalid_argument);
  EXPECT_THROW(FilterCreator::create_filter("eskf", sample_state(), default_P0()),
               std::invalid_argument);
}
