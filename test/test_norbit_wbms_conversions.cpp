// This code was written by ChatGPT (GPT-6.2).
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "marine_acoustic_msgs/msg/detection_flag.hpp"
#include "marine_acoustic_msgs/msg/sonar_image_data.hpp"
#include "norbit_wbms_interfaces/msg/bathymetry_beam.hpp"
#include "sonar_msgs_translators/norbit_wbms_conversions.hpp"

namespace
{
using norbit_wbms_interfaces::msg::Bathymetry;
using norbit_wbms_interfaces::msg::BathymetryBeam;
using norbit_wbms_interfaces::msg::WaterColumn;
using marine_acoustic_msgs::msg::DetectionFlag;
using marine_acoustic_msgs::msg::RawSonarImage;
using marine_acoustic_msgs::msg::SonarImageData;
using sonar_msgs_translators::to_raw_sonar_image;
using sonar_msgs_translators::to_sonar_detections;

constexpr char kFrame[] = "test_acoustic_frame";

// Fail at compile time if the unmodified unsigned interface is used.
static_assert(
  std::is_same < decltype(RawSonarImage{}.sample0), std::int32_t > ::value,
  "RawSonarImage.sample0 must be signed int32");

Bathymetry make_bathymetry()
{
  Bathymetry source;
  source.time = 1700000000.25;
  source.time_net = 1700000001.0;  // Must not be used as the TX timestamp.
  source.sample_rate = 80000.0f;
  source.snd_velocity = 1500.0f;
  source.tx_freq = 200000.0f;
  source.tx_angle = 0.125f;

  BathymetryBeam first;
  first.sample_number = 1600;
  first.angle = -0.5f;
  first.intensity = 12.5f;
  first.quality_flag = 3;
  first.flags = 0;  // Not the quality flag.
  first.range = 999.0f;  // TWTT must come from sample_number, not range.

  BathymetryBeam second;
  second.sample_number = 3200;
  second.angle = 0.75f;
  second.intensity = 300.25f;
  second.quality_flag = 1;
  second.flags = 7;
  second.range = 999.0f;

  source.beams = {first, second};
  source.num_beams = 2;
  return source;
}

WaterColumn make_watercolumn()
{
  WaterColumn source;
  source.time = 1700000000.25;
  source.time_net = 1700000001.0;
  source.sample_rate = 10000.0f;
  source.snd_velocity = 1490.0f;
  source.tx_freq = 400000.0f;
  source.tx_angle = -0.125f;
  source.num_beams = 2;
  source.num_samples = 3;
  source.t0 = -2;
  source.dtype = 0x15;  // Native Float32; ROS data is also Float32.
  source.watercolumn_beam_directions = {-0.5f, 0.75f};

  // Non-square image, stored sample-major, followed by beam directions.
  //             Beam 0   Beam 1
  // Sample 0       1.0     -2.5
  // Sample 1     256.0      0.5
  // Sample 2     -0.0   10211.0
  source.watercolumn_raw.data = {
    1.0f, -2.5f,
    256.0f, 0.5f,
    -0.0f, 10211.0f,
    -0.5f, 0.75f
  };
  return source;
}

TEST(NorbitBathymetry, HeaderAndPingInfo)
{
  const auto target = to_sonar_detections(make_bathymetry(), kFrame);
  EXPECT_EQ(target.header.stamp.sec, 1700000000);
  // Multiplying a Unix-scale double by 1e9 can round by up to 128 ns
  // at this epoch. Allow one 256 ns step without requiring that rounding.
  EXPECT_NEAR(target.header.stamp.nanosec, 250000000.0, 256.0);
  EXPECT_EQ(target.header.frame_id, kFrame);
  EXPECT_FLOAT_EQ(target.ping_info.frequency, 200000.0f);
  EXPECT_FLOAT_EQ(target.ping_info.sound_speed, 1500.0f);
  EXPECT_TRUE(target.ping_info.tx_beamwidths.empty());
  EXPECT_TRUE(target.ping_info.rx_beamwidths.empty());
}

TEST(NorbitBathymetry, ConvertsAllPerDetectionFields)
{
  const auto target = to_sonar_detections(make_bathymetry(), kFrame);
  ASSERT_EQ(target.two_way_travel_times.size(), 2u);
  EXPECT_FLOAT_EQ(target.two_way_travel_times[0], 0.02f);
  EXPECT_FLOAT_EQ(target.two_way_travel_times[1], 0.04f);
  EXPECT_EQ(target.rx_angles, (std::vector<float>{-0.5f, 0.75f}));
  EXPECT_EQ(target.tx_angles, (std::vector<float>{0.125f, 0.125f}));
  EXPECT_EQ(target.intensities, (std::vector<float>{12.5f, 300.25f}));
  EXPECT_EQ(target.tx_delays, (std::vector<float>{0.0f, 0.0f}));
  ASSERT_EQ(target.flags.size(), 2u);
  EXPECT_EQ(target.flags[0].flag, DetectionFlag::DETECT_OK);
  EXPECT_EQ(target.flags[1].flag, DetectionFlag::DETECT_BAD_SONAR);
}

TEST(NorbitBathymetry, MapsQualityBitsAndIgnoresUnusedBits)
{
  auto source = make_bathymetry();
  // Include all combinations of bits 0/1 and some unused high bits.
  const std::vector<std::uint8_t> inputs{0, 1, 2, 3, 4, 7, 128, 255};
  const std::vector<std::uint8_t> expected{
    DetectionFlag::DETECT_BAD_SONAR, DetectionFlag::DETECT_BAD_SONAR,
    DetectionFlag::DETECT_BAD_SONAR, DetectionFlag::DETECT_OK,
    DetectionFlag::DETECT_BAD_SONAR, DetectionFlag::DETECT_OK,
    DetectionFlag::DETECT_BAD_SONAR, DetectionFlag::DETECT_OK
  };
  source.beams.resize(inputs.size());
  source.num_beams = static_cast<std::uint32_t>(inputs.size());
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    source.beams[i].quality_flag = inputs[i];
    source.beams[i].flags = 7;
  }
  const auto target = to_sonar_detections(source, kFrame);
  ASSERT_EQ(target.flags.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(target.flags[i].flag, expected[i]);
  }
}

TEST(NorbitBathymetry, UsesActualBeamCount)
{
  auto source = make_bathymetry();
  // The recorded driver data advertised one more beam than it contained.
  source.num_beams = 3;
  const auto target = to_sonar_detections(source, kFrame);
  EXPECT_EQ(target.flags.size(), 2u);
  EXPECT_EQ(target.two_way_travel_times.size(), 2u);
  EXPECT_EQ(target.tx_delays.size(), 2u);
  EXPECT_EQ(target.intensities.size(), 2u);
  EXPECT_EQ(target.tx_angles.size(), 2u);
  EXPECT_EQ(target.rx_angles.size(), 2u);
  EXPECT_EQ(target.intensities, (std::vector<float>{12.5f, 300.25f}));
}

TEST(NorbitBathymetry, AllowsEmptyDetections)
{
  auto source = make_bathymetry();
  source.num_beams = 0;
  source.beams.clear();
  const auto target = to_sonar_detections(source, kFrame);
  EXPECT_TRUE(target.flags.empty());
  EXPECT_TRUE(target.two_way_travel_times.empty());
  EXPECT_TRUE(target.tx_delays.empty());
  EXPECT_TRUE(target.intensities.empty());
  EXPECT_TRUE(target.tx_angles.empty());
  EXPECT_TRUE(target.rx_angles.empty());
}

TEST(NorbitWaterColumn, HeaderAndPingInfo)
{
  const auto target = to_raw_sonar_image(make_watercolumn(), kFrame);
  EXPECT_EQ(target.header.stamp.sec, 1700000000);
  // Multiplying a Unix-scale double by 1e9 can round by up to 128 ns
  // at this epoch. Allow one 256 ns step without requiring that rounding.
  EXPECT_NEAR(target.header.stamp.nanosec, 250000000.0, 256.0);
  EXPECT_EQ(target.header.frame_id, kFrame);
  EXPECT_FLOAT_EQ(target.ping_info.frequency, 400000.0f);
  EXPECT_FLOAT_EQ(target.ping_info.sound_speed, 1490.0f);
  EXPECT_TRUE(target.ping_info.tx_beamwidths.empty());
  EXPECT_TRUE(target.ping_info.rx_beamwidths.empty());
}

TEST(NorbitWaterColumn, DimensionsEncodingAndBeamMetadata)
{
  const auto target = to_raw_sonar_image(make_watercolumn(), kFrame);
  EXPECT_FLOAT_EQ(target.sample_rate, 10000.0f);
  EXPECT_EQ(target.samples_per_beam, 3u);
  EXPECT_EQ(target.image.beam_count, 2u);
  EXPECT_EQ(target.image.dtype, SonarImageData::DTYPE_FLOAT32);
  EXPECT_FALSE(target.image.is_bigendian);
  EXPECT_EQ(target.image.data.size(), 24u);
  EXPECT_EQ(target.tx_delays, (std::vector<float>{0.0f, 0.0f}));
  EXPECT_EQ(target.tx_angles, (std::vector<float>{-0.125f, -0.125f}));
  EXPECT_EQ(target.rx_angles, (std::vector<float>{-0.5f, 0.75f}));
}

TEST(NorbitWaterColumn, PreservesSignedSampleOffset)
{
  auto source = make_watercolumn();
  for (const std::int32_t offset : {-2, 0, 17}) {
    SCOPED_TRACE(offset);
    source.t0 = offset;
    EXPECT_EQ(to_raw_sonar_image(source, kFrame).sample0, offset);
  }
}

TEST(NorbitWaterColumn, SerializesBeamMajorLittleEndianFloat32Exactly)
{
  const auto target = to_raw_sonar_image(make_watercolumn(), kFrame);
  // Independent, literal expected bytes. No production indexing or bit shifts.
  // Beam 0: 1.0, 256.0, -0.0; beam 1: -2.5, 0.5, 10211.0.
  // The signed zero checks that the original bit representation survives.
  const std::vector<std::uint8_t> expected{
    0x00, 0x00, 0x80, 0x3f,  // 1.0
    0x00, 0x00, 0x80, 0x43,  // 256.0
    0x00, 0x00, 0x00, 0x80,  // -0.0
    0x00, 0x00, 0x20, 0xc0,  // -2.5
    0x00, 0x00, 0x00, 0x3f,  // 0.5
    0x00, 0x8c, 0x1f, 0x46   // 10211.0
  };
  // This also proves no appended beam directions enter the image payload.
  EXPECT_EQ(target.image.data, expected);
}

TEST(NorbitWaterColumn, RejectsZeroDimensions)
{
  auto source = make_watercolumn();
  source.num_beams = 0;
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
  source = make_watercolumn();
  source.num_samples = 0;
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
}

TEST(NorbitWaterColumn, RejectsWrongBeamDirectionCount)
{
  auto source = make_watercolumn();
  source.watercolumn_beam_directions.pop_back();
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
  source = make_watercolumn();
  source.watercolumn_beam_directions.push_back(1.0f);
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
}

TEST(NorbitWaterColumn, RejectsWrongPayloadSize)
{
  auto source = make_watercolumn();
  source.watercolumn_raw.data.pop_back();
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
  source = make_watercolumn();
  source.watercolumn_raw.data.push_back(0.0f);
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
  // Pixel-only payloads do not satisfy the existing NORBIT ROS layout.
  source = make_watercolumn();
  source.watercolumn_raw.data.resize(6);
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
}

class InvalidSampleRate : public ::testing::TestWithParam<float> {};

TEST_P(InvalidSampleRate, BathymetryThrows)
{
  auto source = make_bathymetry();
  source.sample_rate = GetParam();
  EXPECT_THROW(to_sonar_detections(source, kFrame), std::invalid_argument);
}

TEST_P(InvalidSampleRate, WaterColumnThrows)
{
  auto source = make_watercolumn();
  source.sample_rate = GetParam();
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  InvalidRates, InvalidSampleRate, ::testing::Values(
    0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()));

class UnavailableSoundSpeed : public ::testing::TestWithParam<float> {};

TEST_P(UnavailableSoundSpeed, BathymetryUsesZero)
{
  auto source = make_bathymetry();
  source.snd_velocity = GetParam();
  EXPECT_FLOAT_EQ(to_sonar_detections(source, kFrame).ping_info.sound_speed, 0.0f);
}

TEST_P(UnavailableSoundSpeed, WaterColumnUsesZero)
{
  auto source = make_watercolumn();
  source.snd_velocity = GetParam();
  EXPECT_FLOAT_EQ(to_raw_sonar_image(source, kFrame).ping_info.sound_speed, 0.0f);
}

INSTANTIATE_TEST_SUITE_P(
  InvalidSpeeds, UnavailableSoundSpeed, ::testing::Values(
    0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()));

class InvalidTimestamp : public ::testing::TestWithParam<double> {};

TEST_P(InvalidTimestamp, BathymetryThrows)
{
  auto source = make_bathymetry();
  source.time = GetParam();
  EXPECT_THROW(to_sonar_detections(source, kFrame), std::invalid_argument);
}

TEST_P(InvalidTimestamp, WaterColumnThrows)
{
  auto source = make_watercolumn();
  source.time = GetParam();
  EXPECT_THROW(to_raw_sonar_image(source, kFrame), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  InvalidTimes, InvalidTimestamp, ::testing::Values(
    -1.0, std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
    2147483648.0));  // One second beyond int32 ROS seconds, within int64 ns.

TEST(NorbitTimestamp, RoundsAndCarriesIntoNextSecond)
{
  auto bathy = make_bathymetry();
  auto water = make_watercolumn();
  bathy.time = water.time = 1.99999999975;
  const auto bathy_stamp = to_sonar_detections(bathy, kFrame).header.stamp;
  const auto water_stamp = to_raw_sonar_image(water, kFrame).header.stamp;
  EXPECT_EQ(bathy_stamp.sec, 2);
  EXPECT_EQ(bathy_stamp.nanosec, 0u);
  EXPECT_EQ(water_stamp.sec, 2);
  EXPECT_EQ(water_stamp.nanosec, 0u);
}

TEST(NorbitTimestamp, AcceptsZeroAndLargestWholeSecond)
{
  auto bathy = make_bathymetry();
  auto water = make_watercolumn();
  for (const std::int32_t seconds : {0, std::numeric_limits<std::int32_t>::max()}) {
    SCOPED_TRACE(seconds);
    bathy.time = water.time = static_cast<double>(seconds);
    const auto bathy_stamp = to_sonar_detections(bathy, kFrame).header.stamp;
    const auto water_stamp = to_raw_sonar_image(water, kFrame).header.stamp;
    EXPECT_EQ(bathy_stamp.sec, seconds);
    EXPECT_EQ(bathy_stamp.nanosec, 0u);
    EXPECT_EQ(water_stamp.sec, seconds);
    EXPECT_EQ(water_stamp.nanosec, 0u);
  }
}
}  // namespace
