#ifndef NORBIT_WBMS_CONVERSIONS_HPP_
#define NORBIT_WBMS_CONVERSIONS_HPP_

#include <string>

#include "norbit_wbms_interfaces/msg/bathymetry.hpp"
#include "norbit_wbms_interfaces/msg/water_column.hpp"
#include "marine_acoustic_msgs/msg/sonar_detections.hpp"
#include "marine_acoustic_msgs/msg/raw_sonar_image.hpp"
#include "marine_acoustic_msgs/msg/detection_flag.hpp"

namespace sonar_msgs_translators {

// Converts a norbit_wbms_interfaces/Bathymetry message to its corresponding
// marine_acoustic_msgs/SonarDetections message.
// frame_id is the acoustic center of the sensor.
marine_acoustic_msgs::msg::SonarDetections to_sonar_detections(
    const norbit_wbms_interfaces::msg::Bathymetry &source,
    const std::string &frame_id);

// Converts a norbit_wmbs_interfaces/WaterColumn image to 
// the marine_acoustic_msgs/RawSonarImage.
// frame_id is the acoustic center of the sensor.
marine_acoustic_msgs::msg::RawSonarImage to_raw_sonar_image(
    const norbit_wbms_interfaces::msg::WaterColumn &source,
    const std::string &frame_id);

} // namespace sonar_msgs_translators

#endif // NORBIT_WBMS_CONVERSIONS_HPP_
