#include "removert/Removerter.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Removerter>();
    RCLCPP_INFO(node->get_logger(), "\033[1;32m----> Removert Main Started.\033[0m");

    node->run();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
