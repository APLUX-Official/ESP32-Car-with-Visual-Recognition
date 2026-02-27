/*  
  要求：读取视频流数据，并发布
  实现：
    1.通过OpenCV读视频流;
    2.通过cv_bridge 转换成ROS2消息；
    3.发布消息。
*/
// 包含头文件；
#include "rclcpp/rclcpp.hpp"
#include "opencv2/opencv.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"

using namespace std::chrono_literals;

// 自定义节点类；
class VideoStreamPublisher : public rclcpp::Node{
public:
    VideoStreamPublisher(): Node("video_stream_publisher"){
        RCLCPP_INFO(this->get_logger(), "VideoStreamPublisher创建！");

        this->declare_parameter("url","http://192.168.4.1:81/stream");
        this->declare_parameter("fps",30);

        url = this->get_parameter("url").as_string();
        fps = this->get_parameter("fps").as_int();
        
        // 读取视频数据
        cap.open(url);
        if (cap.isOpened())
        {
          RCLCPP_INFO(this->get_logger(),"视频流已打开....");
        } else {
          
          RCLCPP_INFO(this->get_logger(),"无法打开视频流...");
        }
        
        image_pub = this->create_publisher<sensor_msgs::msg::Image>("image_raw",10);
        timer = this->create_wall_timer(std::chrono::milliseconds(1000 / fps),std::bind(&VideoStreamPublisher::on_timer,this));

    }
private:
    cv::VideoCapture cap;
    std::string url;
    int fps;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
    rclcpp::TimerBase::SharedPtr timer;
    void on_timer(){
        // 发布图像数据
        if (!cap.isOpened())
        {
          return;
        }
        // 将OpenCV图像转换成 Image
        cv::Mat mat;
        bool flag = cap.read(mat);
        if (!flag)
        {
          return;
        }
        // 转换，并发布
        auto img_msg = cv_bridge::CvImage(std_msgs::msg::Header(),"bgr8",mat).toImageMsg();
        image_pub->publish(*img_msg);
    }
};

int main(int argc, char * argv[]){
    // 初始化 ROS2 客户端；
    rclcpp::init(argc, argv);
    // 调用 spin 函数，并传入节点对象指针。
    rclcpp::spin(std::make_shared<VideoStreamPublisher>());
    // 释放资源；
    rclcpp::shutdown();
    return 0;
}



