#include <exception>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sonar_msgs_translators/norbit_wbms_conversions.hpp"

namespace sonar_msgs_translators
{

using norbit_wbms_interfaces::msg::Bathymetry;
using marine_acoustic_msgs::msg::SonarDetections;

class NorbitBathymetryTranslatorNode : public rclcpp::Node
{
public:
  NorbitBathymetryTranslatorNode()
  : Node("norbit_bathymetry_translator")
  {
    // Parameters
    frame_id_ =
      declare_parameter<std::string>("frame_id", "norbit_acoustic_frame");
    const auto input_topic =
      declare_parameter<std::string>("input_topic", "bathymetry");
    const auto output_topic =
      declare_parameter<std::string>("output_topic", "sonar_detections");

    // QoS
    const auto qos = rclcpp::SensorDataQoS();

    // Publishers
    sonar_detections_pub_ =
      create_publisher<SonarDetections>(output_topic, qos);

    // Subscribers
    bathymetry_sub_ = create_subscription<Bathymetry>(
      input_topic, qos,
      [this](Bathymetry::ConstSharedPtr msg) {bathymetry_callback(msg);});

    RCLCPP_INFO(
      get_logger(), "NORBIT WBMS bathymetry translator initialized. Frame: %s",
      frame_id_.c_str());
  }

private:
  // Parameters
  std::string frame_id_;

  // Subscribers
  rclcpp::Subscription<Bathymetry>::SharedPtr bathymetry_sub_;

  // Publishers
  rclcpp::Publisher<SonarDetections>::SharedPtr sonar_detections_pub_;

  // Bathymetry callback
  void bathymetry_callback(Bathymetry::ConstSharedPtr msg)
  {
    try {
      const auto converted_msg = to_sonar_detections(*msg, frame_id_);
      sonar_detections_pub_->publish(converted_msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Bathymetry conversion failed: %s", e.what());
    }
  }
};

}  // namespace sonar_msgs_translators

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<sonar_msgs_translators::NorbitBathymetryTranslatorNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
