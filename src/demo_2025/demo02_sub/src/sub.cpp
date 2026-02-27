// 包含头文件

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using std::placeholders::_1;

//创建节点类
class MinimalSubscription : public rclcpp::Node {
public:
    MinimalSubscription(): Node("minimal_subscription") {
        //创建订阅方
        sub_ = this->create_subscription<std_msgs::msg::String>("chatter", 20, std::bind(&MinimalSubscription::topic_callback, this, _1));
    }

private:
    void topic_callback(const std_msgs::msg::String &msg) {
        RCLCPP_INFO(this->get_logger(), "订阅到的消息是：%s", msg.data.c_str());
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

int main(int argc, char *argv[]) {
    //初始化 ROS2 客户端
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalSubscription>());
    //释放资源
    rclcpp::shutdown();
}
