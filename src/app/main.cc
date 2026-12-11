#include "app/localization_node.hh"

#include <rclcpp/rclcpp.hpp>

#include <memory>

auto main(int argc, char* argv[]) -> int {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<rmcs::app::LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}
