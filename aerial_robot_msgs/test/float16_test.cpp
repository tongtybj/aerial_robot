#include <gtest/gtest.h>
#include <aerial_robot_msgs/float16.h>
#include <util/float16.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>

namespace aerial_robot_msgs
{
namespace
{

constexpr double kMinimumNormal = 1.0 / 16384.0;
constexpr double kRelativeErrorLimit = 1.0 / 2048.0;
constexpr double kSubnormalAbsoluteErrorLimit = 1.0 / 33554432.0;

struct ErrorStats
{
  unsigned int samples = 0;
  double max_absolute_error = 0;
  double max_normal_relative_error = 0;
  double max_subnormal_absolute_error = 0;
  float worst_absolute_input = 0;
  float worst_relative_input = 0;
};

void checkRoundTrip(float input, ErrorStats& stats)
{
  const float restored[] = {
    ::float16ToFloat32(aerial_robot_msgs::Float32ToFloat16(input)),
    aerial_robot_msgs::float16ToFloat32(::Float32ToFloat16(input))
  };
  EXPECT_EQ(restored[0], restored[1]) << "input: " << input;
  ++stats.samples;
  for (float output : restored)
    {
      ASSERT_TRUE(std::isfinite(output)) << "input: " << input;
      const double magnitude = std::abs(double(input));
      const double absolute_error = std::abs(double(output) - double(input));
      if (absolute_error > stats.max_absolute_error)
        {
          stats.max_absolute_error = absolute_error;
          stats.worst_absolute_input = input;
        }
      if (magnitude >= kMinimumNormal)
        {
          const double relative_error = absolute_error / magnitude;
          EXPECT_LE(relative_error, kRelativeErrorLimit) << "input: " << input;
          if (relative_error > stats.max_normal_relative_error)
            {
              stats.max_normal_relative_error = relative_error;
              stats.worst_relative_input = input;
            }
        }
      else
        {
          EXPECT_LE(absolute_error, kSubnormalAbsoluteErrorLimit) << "input: " << input;
          if (absolute_error > stats.max_subnormal_absolute_error)
            stats.max_subnormal_absolute_error = absolute_error;
        }
    }
}

void checkRestoredValue(float input, float expected)
{
  EXPECT_EQ(::float16ToFloat32(aerial_robot_msgs::Float32ToFloat16(input)), expected);
  EXPECT_EQ(aerial_robot_msgs::float16ToFloat32(::Float32ToFloat16(input)), expected);
}

TEST(Float16, RepresentativeRoundTripErrors)
{
  const float values[] = {
    0.0f, std::numeric_limits<float>::denorm_min(), std::numeric_limits<float>::min(),
    1e-8f, 1e-7f, 1e-6f, 1e-4f, 0.001f, 0.01f, 0.1f, 1.0f,
    3.1415927f, 10.0f, 100.0f, 1000.0f, 65504.0f
  };
  ErrorStats stats;
  for (float value : values)
    {
      checkRoundTrip(value, stats);
      checkRoundTrip(-value, stats);
    }
}

TEST(Float16, DenseRoundTripErrors)
{
  ErrorStats stats;
  // Four samples per normal FP16 spacing, including exactly representable values and midpoints.
  for (int exponent = -30; exponent <= 15; ++exponent)
    for (int fraction = 0; fraction < 4096; ++fraction)
      {
        const float value = std::ldexp(1.0f + float(fraction) / 4096.0f, exponent);
        if (value > 65504.0f) continue;
        checkRoundTrip(value, stats);
        checkRoundTrip(-value, stats);
      }

  std::ostringstream summary;
  summary.precision(10);
  summary << "inputs=" << stats.samples
          << ", max absolute error=" << stats.max_absolute_error
          << " (input=" << stats.worst_absolute_input << ")"
          << ", max normal relative error=" << stats.max_normal_relative_error
          << " (input=" << stats.worst_relative_input << ")"
          << ", max subnormal absolute error=" << stats.max_subnormal_absolute_error;
  std::cout << summary.str() << std::endl;
  RecordProperty("round_trip_error_summary", summary.str());
}

TEST(Float16, ExactlyRepresentableValues)
{
  for (int fraction = 0; fraction < 1024; ++fraction)
    for (int exponent = -15; exponent <= 15; ++exponent)
      {
        const float value = exponent == -15 ? std::ldexp(float(fraction), -24) :
          std::ldexp(1.0f + float(fraction) / 1024.0f, exponent);
        checkRestoredValue(value, value);
        checkRestoredValue(-value, -value);
      }
}

TEST(Float16, EveryRoundingBoundary)
{
  for (int fraction = 0; fraction < 1024; ++fraction)
    for (int exponent = -15; exponent <= 15; ++exponent)
      {
        const float spacing = std::ldexp(1.0f, exponent == -15 ? -24 : exponent - 10);
        const float low = exponent == -15 ? float(fraction) * spacing :
          std::ldexp(1.0f + float(fraction) / 1024.0f, exponent);
        if (low >= 65504.0f) continue;
        const float high = low + spacing;
        const float midpoint = (low + high) * 0.5f;
        const float even = fraction % 2 == 0 ? low : high;
        const float below = std::nextafter(midpoint, 0.0f);
        const float above = std::nextafter(midpoint, std::numeric_limits<float>::infinity());
        checkRestoredValue(below, low);
        checkRestoredValue(midpoint, even);
        checkRestoredValue(above, high);
        checkRestoredValue(-below, -low);
        checkRestoredValue(-midpoint, -even);
        checkRestoredValue(-above, -high);
      }
}

TEST(Float16, SpecialValuesAndOverflow)
{
  for (float sign : {1.0f, -1.0f})
    {
      const float zero = sign * 0.0f;
      EXPECT_EQ(std::signbit(::float16ToFloat32(aerial_robot_msgs::Float32ToFloat16(zero))),
                std::signbit(zero));
      EXPECT_EQ(std::signbit(aerial_robot_msgs::float16ToFloat32(::Float32ToFloat16(zero))),
                std::signbit(zero));
      checkRestoredValue(sign * std::nextafter(65520.0f, 0.0f), sign * 65504.0f);
      checkRestoredValue(sign * 65520.0f, sign * std::numeric_limits<float>::infinity());
      checkRestoredValue(sign * std::numeric_limits<float>::max(),
                         sign * std::numeric_limits<float>::infinity());
      checkRestoredValue(sign * std::numeric_limits<float>::infinity(),
                         sign * std::numeric_limits<float>::infinity());
      const float nan = sign * std::numeric_limits<float>::quiet_NaN();
      EXPECT_TRUE(std::isnan(::float16ToFloat32(aerial_robot_msgs::Float32ToFloat16(nan))));
      EXPECT_TRUE(std::isnan(aerial_robot_msgs::float16ToFloat32(::Float32ToFloat16(nan))));
    }
}

}  // namespace
}  // namespace aerial_robot_msgs

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
