#include <exception>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sonar_msgs_translators/norbit_wbms_conversions.hpp"

namespace sonar_msgs_translators
{

using norbit_wbms_interfaces::msg::WaterColumn;
using marine_acoustic_msgs::msg::RawSonarImage;

class NorbitWaterColumnTranslatorNode : public rclcpp::Node
{
public:
  NorbitWaterColumnTranslatorNode()
  : Node("norbit_watercolumn_translator")
  {
    // Parameters
    frame_id_ =
      declare_parameter<std::string>("frame_id", "norbit_acoustic_frame");
    const auto input_topic =
      declare_parameter<std::string>("input_topic", "watercolumn");
    const auto output_topic =
      declare_parameter<std::string>("output_topic", "sonar_image_raw");

    // QoS
    const auto qos = rclcpp::SensorDataQoS();

    // Publishers
    raw_sonar_image_pub_ =
      create_publisher<RawSonarImage>(output_topic, qos);

    // Subscribers
    watercolumn_sub_ = create_subscription<WaterColumn>(
      input_topic, qos,
      [this](WaterColumn::ConstSharedPtr msg) {watercolumn_callback(msg);});

    RCLCPP_INFO(
      get_logger(), "NORBIT WBMS Watercolumn translator initialized. Frame: %s",
      frame_id_.c_str());
  }

private:
  // Parameters
  std::string frame_id_;

  // Subscribers
  rclcpp::Subscription<WaterColumn>::SharedPtr watercolumn_sub_;

  // Publishers
  rclcpp::Publisher<RawSonarImage>::SharedPtr raw_sonar_image_pub_;

  // Water-column callback
  void watercolumn_callback(WaterColumn::ConstSharedPtr msg)
  {
    try {
      const auto converted_msg = to_raw_sonar_image(*msg, frame_id_);
      raw_sonar_image_pub_->publish(converted_msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Water-column conversion failed: %s", e.what());
    }
  }
};

}  // namespace sonar_msgs_translators

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<sonar_msgs_translators::NorbitWaterColumnTranslatorNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
