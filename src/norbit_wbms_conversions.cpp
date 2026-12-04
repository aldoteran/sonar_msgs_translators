#include "sonar_msgs_translators/norbit_wbms_conversions.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <algorithm>

#include <builtin_interfaces/msg/time.hpp>
#include <marine_acoustic_msgs/msg/sonar_image_data.hpp>

namespace {

// Helper for translating norbit to ROS time.
builtin_interfaces::msg::Time to_ros_time(double timestamp) {
  if (!std::isfinite(timestamp) || timestamp < 0.0) {
    throw std::invalid_argument("Invalid timestamp from Norbit msg.");
  }

  const auto nanoseconds = static_cast<int64_t>(std::llround(timestamp * 1e9));

  builtin_interfaces::msg::Time stamp;
  const auto seconds = nanoseconds / 1000000000LL;

  if (seconds > std::numeric_limits<int32_t>::max()) {
    throw std::invalid_argument("Timestamp exceeds ROS time range.");
  }

  stamp.sec = static_cast<int32_t>(seconds);
  stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);

  return stamp;
}

}  // namespace

namespace sonar_msgs_translators {

marine_acoustic_msgs::msg::SonarDetections to_sonar_detections(
    const norbit_wbms_interfaces::msg::Bathymetry &source,
    const std::string &frame_id) {

  if(!std::isfinite(source.sample_rate) || source.sample_rate <= 0.0f){
    throw std::invalid_argument("Invalid bathymetry sample rate.");
  }

  marine_acoustic_msgs::msg::SonarDetections target;
  target.header.stamp = to_ros_time(source.time);
  target.header.frame_id = frame_id;
  // Ping info.
  // FIXME: seems that the norbit driver is alway setting the
  // sng_velocity to nan. Set to zero if unavailable!
  target.ping_info.frequency = source.tx_freq;
  target.ping_info.sound_speed =
      std::isfinite(source.snd_velocity) && source.snd_velocity > 0.0f
          ? source.snd_velocity
          : 0.0f;

  // We'll use the number of beams to preallocate the arrays.
  const std::size_t n_beams = source.beams.size();
  target.two_way_travel_times.reserve(n_beams);
  target.tx_delays.assign(n_beams, 0.0f);
  target.tx_angles.reserve(n_beams);
  target.rx_angles.reserve(n_beams);
  target.intensities.reserve(n_beams);

  // Iterate through all beams (i.e. norbit_""/BathymetryBeam) and convert
  // measurements.
  target.flags.reserve(n_beams);
  for (const auto &beam : source.beams) {
    // Norbit calculates ranges using sample number and sample rate as the
    // acoustic measurement, marine_acoustic_messages expects two-way travel
    // time.
    target.two_way_travel_times.push_back(beam.sample_number /
                                          source.sample_rate);
    target.tx_angles.push_back(source.tx_angle);
    target.rx_angles.push_back(beam.angle);
    target.intensities.push_back(beam.intensity);

    // Quality flags. According to norbit, bit0=(snr tests), bit1=(collinear test).
    // We're assigning a valid detection when both tests pass.
    constexpr uint8_t quality_mask = 0x03;
    const bool valid = (beam.quality_flag & quality_mask) == quality_mask;
    marine_acoustic_msgs::msg::DetectionFlag detection_flag;
    detection_flag.flag =
        valid ? marine_acoustic_msgs::msg::DetectionFlag::DETECT_OK
              : marine_acoustic_msgs::msg::DetectionFlag::DETECT_BAD_SONAR;
    target.flags.push_back(detection_flag);
  }

  return target;
}


marine_acoustic_msgs::msg::RawSonarImage to_raw_sonar_image(
    const norbit_wbms_interfaces::msg::WaterColumn &source,
    const std::string &frame_id){
  
  const std::size_t n_beams = source.num_beams;
  const std::size_t n_samples = source.num_samples;

  if (n_beams == 0 || n_samples == 0) {
    throw std::invalid_argument("Invalid watercolumn dimensions.");
  }
  if (!std::isfinite(source.sample_rate) || source.sample_rate <=0.0f){
    throw std::invalid_argument("Invalid watercolumn sample rate.");
  }
  if (source.watercolumn_beam_directions.size() != n_beams){
    throw std::invalid_argument("Invalid beam direction count.");
  }

  // Check for overflow (apparently "good practice" :P).
  // Max number of samples per beam without overflowing when accounting for 
  // the appended beam directions in the Norbit watercolumn data field.
  const std::size_t max_samples =
      (std::numeric_limits<std::size_t>::max() - n_beams) / n_beams;
  if (n_samples > max_samples){
    throw std::overflow_error("Watercolumn dimensions overflow.");
  }

  const std::size_t n_pixels = n_beams * n_samples;
  const auto &pixels = source.watercolumn_raw.data;
  if (pixels.size() != n_pixels + n_beams) {
    throw std::invalid_argument("Unexpected watercolumn data size.");
  }

  marine_acoustic_msgs::msg::RawSonarImage target;
  target.header.stamp = to_ros_time(source.time);
  target.header.frame_id = frame_id;
  // Ping info. 
  target.ping_info.sound_speed =
      std::isfinite(source.snd_velocity) && source.snd_velocity > 0.0f
          ? source.snd_velocity
          : 0.0f;
  target.ping_info.frequency = source.tx_freq;
  // Sampling info.
  target.sample_rate = source.sample_rate;
  target.samples_per_beam = source.num_samples;
  // Preserve the signed first sample negative offset defined by the norbit
  // protocol.
  target.sample0 = source.t0;
  
  // The norbits just report a single tx timestamp and steering angle per packet,
  // no per-beam transmission delays.
  target.tx_delays.assign(n_beams, 0.0f);
  target.tx_angles.assign(n_beams, source.tx_angle);
  target.rx_angles = source.watercolumn_beam_directions; 

  target.image.beam_count = source.num_beams;
  target.image.dtype = marine_acoustic_msgs::msg::SonarImageData::DTYPE_FLOAT32;
  target.image.is_bigendian = false;

  // More defensive programming that I'm learning about.
  static_assert(sizeof(float) == 4);
  static_assert(std::numeric_limits<float>::is_iec559);
  constexpr std::size_t bytes_per_pixel = sizeof(float);
  if (n_pixels > target.image.data.max_size() / bytes_per_pixel) {
    throw std::overflow_error("Image byte size overflow.");
  }

  // Beam-mayor serialized image data, following message convention. TODO: is
  // there a betterway to do this?
  target.image.data.resize(n_pixels * bytes_per_pixel);
  for (std::size_t beam = 0; beam < n_beams; ++beam){
    for (std::size_t sample = 0; sample < n_samples; ++sample){
      const std::size_t src_index = sample * n_beams + beam;
      const std::size_t dst_index = (beam * n_samples + sample) * bytes_per_pixel;
      
      uint32_t bits;
      std::memcpy(&bits, &pixels[src_index], sizeof(bits));

      for (std::size_t byte = 0; byte < bytes_per_pixel; ++byte){
        target.image.data[dst_index + byte] =
            static_cast<uint8_t>((bits >> (8 * byte)) & 0xFF);
      }
    }
  }

  return target;
}


} // namespace sonar_msgs_translators

