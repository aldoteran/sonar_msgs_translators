#include <exception>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sonar_msgs_translators/norbit_wbms_conversions.hpp"

namespace sonar_msgs_translators {

using norbit_wbms_interfaces::msg::Bathymetry;
using norbit_wbms_interfaces::msg::WaterColumn;

using marine_acoustic_msgs::msg::RawSonarImage;
using marine_acoustic_msgs::msg::SonarDetections;

class NorbitWBMSTranslatorNode : public rclcpp::Node {
 public:
  NorbitWBMSTranslatorNode() : Node("norbit_wbms_translator") {
    // Parameters
    frame_id_ =
        declare_parameter<std::string>("frame_id", "norbit_acoustic_frame");

    // QoS
    const auto qos = rclcpp::SensorDataQoS();

    // Publishers
    sonar_detections_pub_ =
        create_publisher<SonarDetections>("sonar_detections", qos);

    raw_sonar_image_pub_ =
        create_publisher<RawSonarImage>("sonar_image_raw", qos);

    // Subscribers
    bathymetry_sub_ = create_subscription<Bathymetry>(
        "lolo/sensors/mbes/bathymetry", qos,
        [this](Bathymetry::ConstSharedPtr msg) { bathymetry_callback(msg); });

    watercolumn_sub_ = create_subscription<WaterColumn>(
        "/lolo/sensors/fls/watercolumn", qos,
        [this](WaterColumn::ConstSharedPtr msg) { watercolumn_callback(msg); });

    RCLCPP_INFO(get_logger(), "NORBIT WBMS translator initialized. Frame: %s",
                frame_id_.c_str());
  }

 private:
  // Parameters
  std::string frame_id_;

  // Subscribers
  rclcpp::Subscription<Bathymetry>::SharedPtr bathymetry_sub_;
  rclcpp::Subscription<WaterColumn>::SharedPtr watercolumn_sub_;

  // Publishers
  rclcpp::Publisher<SonarDetections>::SharedPtr sonar_detections_pub_;
  rclcpp::Publisher<RawSonarImage>::SharedPtr raw_sonar_image_pub_;

  // Bathymetry callback
  void bathymetry_callback(Bathymetry::ConstSharedPtr msg) {
    try {
      const auto converted_msg = to_sonar_detections(*msg, frame_id_);
      sonar_detections_pub_->publish(converted_msg);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Bathymetry conversion failed: %s", e.what());
    }
  }

  // Water-column callback
  void watercolumn_callback(WaterColumn::ConstSharedPtr msg) {
    try {
      const auto converted_msg = to_raw_sonar_image(*msg, frame_id_);
      raw_sonar_image_pub_->publish(converted_msg);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Water-column conversion failed: %s", e.what());
    }
  }
};

}  // namespace sonar_msgs_translators

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node =
      std::make_shared<sonar_msgs_translators::NorbitWBMSTranslatorNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
