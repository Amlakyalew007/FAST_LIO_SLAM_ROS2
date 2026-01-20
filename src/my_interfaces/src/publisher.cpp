#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include "my_interfaces/msg/person.hpp"  // Your custom message

using namespace std::chrono_literals;

class Talker : public rclcpp::Node {
public:
  Talker() : Node("talker"), count_(0) {
    publisher_ = this->create_publisher<my_interfaces::msg::Person>("chatter", 10);
    timer_ = this->create_wall_timer(1s, std::bind(&Talker::timer_callback, this));  // Publish every 1 second
  }

private:
  void timer_callback() {
    auto message = my_interfaces::msg::Person();
    message.first_name = "John";
    message.last_name = "Doe";
    message.age = static_cast<uint8_t>(20 + (count_ % 10));  // Example: Age from 20-29, cycling
    message.height = 1.75f + (static_cast<float>(count_ % 5) / 10.0f);  // Example: Height from 1.75 to 1.79m
   // message.hobbies.resize(3);  // Ensure the vector is sized for 3 elements (generated as std::vector<std::string>)
    message.hobbies[0] = "Reading";
    message.hobbies[1] = "Sports";
    message.hobbies[2] = "Music";
    RCLCPP_INFO(this->get_logger(), "Publishing: '%s %s' (age: %u, height: %.2f, hobbies: [%s, %s, %s])",
                message.first_name.c_str(), message.last_name.c_str(), message.age, message.height,
                message.hobbies[0].c_str(), message.hobbies[1].c_str(), message.hobbies[2].c_str());
    publisher_->publish(message);
    count_++;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<my_interfaces::msg::Person>::SharedPtr publisher_;
  size_t count_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Talker>());
  rclcpp::shutdown();
  return 0;
}
