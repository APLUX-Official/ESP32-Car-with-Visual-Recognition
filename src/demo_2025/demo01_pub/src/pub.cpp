//包含头文件
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
//创建节点类
class MinimalPublisher : public rclcpp::Node {
public:
    MinimalPublisher()
    : Node("minimal_publisher"), count(0) {
        //创建发布方
        pub_ = this->create_publisher<std_msgs::msg::String>("chatter", 20);
        //创建定时器
        timer_ = this->create_wall_timer(500ms, std::bind(&MinimalPublisher::timer_callback, this));
    }

private:
    void timer_callback() {
        auto message = std_msgs::msg::String();
        message.data = "hello, world! ->" + std::to_string(count++);
        RCLCPP_INFO(this->get_logger(), "发布的消息是 %s:", message.data.c_str());
        pub_->publish(message);
    }

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    size_t count;
};

int main(int argc, char *argv[]) {
    //初始化 ROS2 客户端
    rclcpp::init(argc, argv);
    //回调函数
    rclcpp::spin(std::make_shared<MinimalPublisher>());
    //释放
    rclcpp::shutdown();
}










