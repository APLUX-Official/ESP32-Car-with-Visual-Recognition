/*  
  需求：读取智能车的视频流，并发布

*/
// 包含头文件；
#include "rclcpp/rclcpp.hpp"
#include "opencv2/opencv.hpp"
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/msg/image.hpp"
// 自定义节点类；
class WIFI_cam : public rclcpp::Node{
public:
    WIFI_cam(): Node("wifi_cam"){
        RCLCPP_INFO(this->get_logger(), "WIFI_cam创建！");
        cap.open("http://192.168.4.1:81/stream");
        // 定时器
        img_pub = this->create_publisher<sensor_msgs::msg::Image>("image_raw",10);
        timer = this->create_wall_timer(std::chrono::milliseconds(50),std::bind(&WIFI_cam::on_timer,this));
    }
private:
    // 创建视频流操作对象
    cv::VideoCapture cap;
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub;
    void on_timer(){
        
        // 发布图像数据
        // 将OpenCV图像转换成 Image
        cv::Mat mat;
        cap.read(mat);

        // 显示图像
        // cv::imshow("show mat",mat);
        // cv::waitKey(1);
        // 转换，并发布
        auto img_msg = cv_bridge::CvImage(std_msgs::msg::Header(),"bgr8",mat).toImageMsg();
        img_pub->publish(*img_msg);

    }

};

int main(int argc, char * argv[]){
    // 初始化 ROS2 客户端；
    rclcpp::init(argc, argv);
    // 调用 spin 函数，并传入节点对象指针。
    rclcpp::spin(std::make_shared<WIFI_cam>());
    // 释放资源；
    rclcpp::shutdown();
    return 0;
}

