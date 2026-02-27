/*  
  需求：订阅数据，实现交通标识(车道线、斑马线、红灯、停止线)检测
  实现框架：
      1.订阅视频流；
      2.创建发布对象；
      3.检测过程:
        订阅的ROS2图像 --> opencv 图像 --> 基于OpenCV处理 --> 处理结果转换成ROS2消息发布
*/
// 包含头文件；
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "cv_bridge/cv_bridge.h"
#include "opencv2/opencv.hpp"

using namespace std::placeholders;

// 自定义节点类；
class ComputerVision : public rclcpp::Node{
public:
    ComputerVision(): Node("computer_vision"){
        RCLCPP_INFO(this->get_logger(), "ComputerVision创建！");
        // 初始化参数 
        init_params();
        // 创建图像订阅
        sub_img = this->create_subscription<sensor_msgs::msg::Image>("image_raw",10,std::bind(&ComputerVision::do_img,this,_1));
        // 创建结果发布
        lane_detect_pub = this->create_publisher<std_msgs::msg::Float32>("lane_offset",10);
        zebra_crossing_pub = this->create_publisher<std_msgs::msg::String>("zebra_crossing_detect",10);
        traffic_light_pub = this->create_publisher<std_msgs::msg::String>("traffic_light_detect",10);
        finish_line_pub  = this->create_publisher<std_msgs::msg::String>("finish_line_detect",10);
    }
private:
    
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr lane_detect_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr zebra_crossing_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr traffic_light_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr finish_line_pub;

    // 图像预处理函数
    cv::Mat preprocessImage(const cv::Mat& cv_img){
        cv::Mat preprocess_img;
        // 1.图像镜像
        // cv::flip(cv_img,preprocess_img,1);
        // 2.降噪
        cv::GaussianBlur(cv_img,preprocess_img,cv::Size(5,5),0);
        // 3.色彩空间转换(转换成HSV色彩空间)
        cv::cvtColor(preprocess_img,preprocess_img,cv::COLOR_BGR2HSV);

        return preprocess_img;
    }

    // 图像订阅回调函数
    void do_img(const sensor_msgs::msg::Image & img){
        // 1.将ROS2图像转换成OpenCV图像
        cv::Mat cv_img = cv_bridge::toCvCopy(img,"bgr8")->image;
        cv::flip(cv_img,cv_img,1);
        
        // 2.图像预处理
        cv::Mat preprocess_img = preprocessImage(cv_img);
        // cv::imshow("pre_img",preprocess_img);
        // 3.识别以及发布
        // 3-1.车道线(不光要绘制车道线轮廓,还要计算车辆相对于车道中心的偏移量)
        
        float offset = detectLaneOffset(preprocess_img,cv_img);
        publishLaneOffset(offset);

        // 3-2.斑马线
        bool is_zebra_crossing = detectZebraCrossing(preprocess_img,cv_img);
        publishZebraCrossing(is_zebra_crossing);
        // 3-3.红灯
        bool is_red = detectRed(preprocess_img,cv_img);
        publishRed(is_red);
        // 3-4.停止线
        // 图像处理,判断是否检测到蓝线
        bool is_finish_line = detectFinishLine(preprocess_img,cv_img);
        // 根据检测结果,发布数据
        publishFinishLine(is_finish_line);
        
        
        cv::imshow("cv_img",cv_img);
        cv::waitKey(1);

    }

    // 车道线偏移量检测
    float detectLaneOffset(cv::Mat& preprocess_img, cv::Mat & cv_img){
        // ------------------------------------------------
        // 检测车道线
        // 1.截取感兴趣区域
        int height = preprocess_img.rows; // 高
        int width = preprocess_img.cols; // 宽
        int bottom_height = height / lane_roi_height_ratio_;
        cv::Mat roi = preprocess_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        cv::Mat cv_img_roi = cv_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        
        // 2.设置颜色阈值
        cv::Scalar lower(white_min_h_,white_min_s_,white_min_v_);
        cv::Scalar upper(white_max_h_,white_max_s_,white_max_v_);

        // 3.图像分割:提取白色部分
        cv::Mat mask;
        cv::inRange(roi,lower,upper,mask);

        // 4.降噪
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,cv::Size(5,5));
        cv::morphologyEx(mask,mask,cv::MORPH_OPEN,kernel);

        // 5.查找色区域轮廓
        // 查询轮廓
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);

        // 6.判断是否是车道线
        // 遍历每一个轮廓,逐一判断是不是车道线
        // for (const auto& contour : contours)
        // 存储车道线中心点
        std::vector<float> lanes;
        for (size_t i = 0; i < contours.size(); i++)
        {
            // 给轮廓外接矩形
            cv::Rect con_rect = cv::boundingRect(contours[i]);
            int x = con_rect.x;
            int y = con_rect.y;
            int w = con_rect.width;
            int height = con_rect.height;
            
            // 判断
            if (con_rect.area() > min_contour_area_)
            {
                // 绘制轮廓
                cv::drawContours(cv_img_roi,contours,i,cv::Scalar(0,0,255),2);
                lanes.push_back(x + w / 2.0);
            }
            
            
        }
        // ------------------------------------------------
        // 计算偏移量
        // 判断是不是检测到两条车道线,两条车道线的中心点相加,再 / 2,就获取了车道中心点,再和屏幕中心点相减,即可计算偏移量
        if (lanes.size() != 2)
        {
            return 0.0;
        }
        // 计算车道中心点
        float lane_center = (lanes[0] + lanes[1]) / 2; 

        cv::line(cv_img_roi,cv::Point(lane_center,0),cv::Point(lane_center,bottom_height),cv::Scalar(0,0,255),2);

        float center = width / 2.0;
        float offset = center - lane_center;
        return offset;
    }
    void publishLaneOffset(float offset){
        std_msgs::msg::Float32 offset_msg;
        offset_msg.data = offset;
        lane_detect_pub->publish(offset_msg);
    }

    bool detectRed(cv::Mat& preprocess_img, cv::Mat & cv_img){

        // 1.截取感兴趣区域
        int height = preprocess_img.rows; // 高
        int width = preprocess_img.cols; // 宽

        int bottom_height = height / red_roi_height_ratio_;
        cv::Mat roi = preprocess_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        cv::Mat cv_img_roi = cv_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        
        // 2.设置颜色阈值
        cv::Scalar lower1(red_min_h1_,red_min_s_,red_min_v_);
        cv::Scalar upper1(red_max_h1_,red_max_s_,red_max_v_);

        cv::Scalar lower2(red_min_h2_,red_min_s_,red_min_v_);
        cv::Scalar upper2(red_max_h2_,red_max_s_,red_max_v_);

        // 3.图像分割:提取红色部分
        cv::Mat mask1, mask2;
        cv::inRange(roi,lower1,upper1,mask1);
        cv::inRange(roi,lower2,upper2,mask2);

        // 将 mask1 和 mask2 分割的红色区域相加
        cv::Mat mask;
        cv::bitwise_or(mask1,mask2,mask);

        // 4.降噪
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,cv::Size(5,5));
        cv::morphologyEx(mask,mask,cv::MORPH_OPEN,kernel);
        // cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,kernel);

        // 5.判断红区域的像素数,并判断是否大于阈值
        int zebra_crossing_count = cv::countNonZero(mask);
        if (zebra_crossing_count < min_red_area_)
        {
            // RCLCPP_INFO(this->get_logger(),"line_count = %d", line_count);
            return false;
        }

        // 6.绘制红色区域轮廓
        // 查询轮廓
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
        // 绘制轮廓
        cv::drawContours(cv_img_roi,contours,-1,cv::Scalar(255,0,0),3);

        return true;

    }

    void publishRed(bool is_red){
        std_msgs::msg::String red_msg;
        red_msg.data = is_red ? "RED" : "GREEN";
        traffic_light_pub->publish(red_msg);
    }

    // 斑马线检测
    bool detectZebraCrossing(cv::Mat& preprocess_img, cv::Mat & cv_img){
        // 1.截取感兴趣区域
        int height = preprocess_img.rows; // 高
        int width = preprocess_img.cols; // 宽
        int bottom_height = height / zebra_roi_height_ratio_;
        cv::Mat roi = preprocess_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        cv::Mat cv_img_roi = cv_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        
        // 2.设置颜色阈值
        cv::Scalar lower(yellow_min_h_,yellow_min_s_,yellow_min_v_);
        cv::Scalar upper(yellow_max_h_,yellow_max_s_,yellow_max_v_);

        // 3.图像分割:提取黄色部分
        cv::Mat mask;
        cv::inRange(roi,lower,upper,mask);

        // 4.降噪
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,cv::Size(3,3));
        cv::morphologyEx(mask,mask,cv::MORPH_OPEN,kernel,cv::Point(-1, -1), 1);

        // 5.判断蓝色区域的像素数,并判断是否大于阈值
        int zebra_crossing_count = cv::countNonZero(mask);
        int total_count = width * bottom_height;
        if (zebra_crossing_count < total_count * zebra_area_threshold_ratio_)
        {
            // RCLCPP_INFO(this->get_logger(),"line_count = %d", line_count);
            return false;
        }

        // 6.绘制黄色区域轮廓
        // 查询轮廓
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
        // 绘制轮廓
        cv::drawContours(cv_img_roi,contours,-1,cv::Scalar(0,255,0),1);

        return true;
    }
    void publishZebraCrossing(bool is_zebra_crossing){
        std_msgs::msg::String zebra_cross_msg;
        zebra_cross_msg.data = is_zebra_crossing ? "DETECTED" : "NOT_DETECTED";
        zebra_crossing_pub->publish(zebra_cross_msg);
    }
    // 斑马线发布

    // 终点线检测
    bool detectFinishLine(cv::Mat& preprocess_img, cv::Mat & cv_img){

        // 1.截取感兴趣区域
        int height = preprocess_img.rows; // 高
        int width = preprocess_img.cols; // 宽
        int bottom_height = height / finish_roi_height_ratio_;
        cv::Mat roi = preprocess_img(cv::Rect(0,height - bottom_height,width,bottom_height));
        cv::Mat cv_img_roi = cv_img(cv::Rect(0,height - bottom_height,width,bottom_height));

        // 2.设置颜色阈值
        cv::Scalar lower(blue_min_h_,blue_min_s_,blue_min_v_);
        cv::Scalar upper(blue_max_h_,blue_max_s_,blue_max_v_);
        // 3.图像分割:提取蓝色部分
        cv::Mat mask;
        cv::inRange(roi,lower,upper,mask);
        // 4.降噪
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,cv::Size(5,5));
        cv::morphologyEx(mask,mask,cv::MORPH_OPEN,kernel);
        
        // 5.判断蓝色区域的像素数,并判断是否大于阈值
        int line_count = cv::countNonZero(mask);
        int total_count = width * bottom_height;
        // double ratio = 0.2;
        if (line_count < total_count * finish_area_threshold_ratio_)
        {
            // RCLCPP_INFO(this->get_logger(),"line_count = %d", line_count);
            return false;
        }
        
        // 6.绘制蓝色区域轮廓
        // 查询轮廓
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
        // 绘制轮廓
        cv::drawContours(cv_img_roi,contours,-1,cv::Scalar(0,0,255),3);
        // cv::imshow("mask",mask);
        // cv::waitKey(1);
        return true;
    }
    // 发布终点线的检测结果
    void publishFinishLine(bool is_finish_line){
        // 组织消息
        std_msgs::msg::String finish_line;
        // 设置数据
        finish_line.data = is_finish_line ? "DETECTED" : "NOT_DETECTED";
        // 发布
        finish_line_pub->publish(finish_line);
    }

    // 参数变量

    void init_params(){
        // 声明
        // 车道线检测参数
        this->declare_parameter<int>("lane_detection.roi_height_ratio", 3);  // 图像底部1/3作为ROI
        this->declare_parameter<int>("lane_detection.white_min_h", 0);
        this->declare_parameter<int>("lane_detection.white_min_s", 0);
        this->declare_parameter<int>("lane_detection.white_min_v", 150);
        this->declare_parameter<int>("lane_detection.white_max_h", 180);
        this->declare_parameter<int>("lane_detection.white_max_s", 50);
        this->declare_parameter<int>("lane_detection.white_max_v", 255);
        this->declare_parameter<float>("lane_detection.min_contour_area", 10000.0f);
        this->declare_parameter<float>("lane_detection.aspect_ratio_min", 0.2f);
        this->declare_parameter<float>("lane_detection.aspect_ratio_max", 5.0f);

        // 斑马线检测参数
        this->declare_parameter<int>("zebra_detection.roi_height_ratio", 5);  // 图像底部1/5作为ROI
        this->declare_parameter<int>("zebra_detection.yellow_min_h", 15);
        this->declare_parameter<int>("zebra_detection.yellow_min_s", 30);
        this->declare_parameter<int>("zebra_detection.yellow_min_v", 30);
        this->declare_parameter<int>("zebra_detection.yellow_max_h", 35);
        this->declare_parameter<int>("zebra_detection.yellow_max_s", 255);
        this->declare_parameter<int>("zebra_detection.yellow_max_v", 255);
        this->declare_parameter<float>("zebra_detection.area_threshold_ratio", 0.1f);

        // 红绿灯检测参数
        this->declare_parameter<int>("traffic_light.red_roi_height_ratio", 2);
        this->declare_parameter<int>("traffic_light.red_min_h1", 0);
        this->declare_parameter<int>("traffic_light.red_min_s", 50);
        this->declare_parameter<int>("traffic_light.red_min_v", 50);
        this->declare_parameter<int>("traffic_light.red_max_h1", 10);
        this->declare_parameter<int>("traffic_light.red_max_s", 255);
        this->declare_parameter<int>("traffic_light.red_max_v", 255);
        this->declare_parameter<int>("traffic_light.red_min_h2", 170);
        this->declare_parameter<int>("traffic_light.red_max_h2", 180);
        this->declare_parameter<int>("traffic_light.min_red_area", 5000);

        // 终点线检测参数
        this->declare_parameter<int>("finish_line.roi_height_ratio", 3);  // 图像底部1/3作为ROI
        this->declare_parameter<int>("finish_line.blue_min_h", 100);
        this->declare_parameter<int>("finish_line.blue_min_s", 50);
        this->declare_parameter<int>("finish_line.blue_min_v", 50);
        this->declare_parameter<int>("finish_line.blue_max_h", 140);
        this->declare_parameter<int>("finish_line.blue_max_s", 255);
        this->declare_parameter<int>("finish_line.blue_max_v", 255);
        this->declare_parameter<float>("finish_line.area_threshold_ratio", 0.1f);
        // 获取


        // 加载车道线检测参数
        lane_roi_height_ratio_ = this->get_parameter("lane_detection.roi_height_ratio").as_int();
        white_min_h_ = this->get_parameter("lane_detection.white_min_h").as_int();
        white_min_s_ = this->get_parameter("lane_detection.white_min_s").as_int();
        white_min_v_ = this->get_parameter("lane_detection.white_min_v").as_int();
        white_max_h_ = this->get_parameter("lane_detection.white_max_h").as_int();
        white_max_s_ = this->get_parameter("lane_detection.white_max_s").as_int();
        white_max_v_ = this->get_parameter("lane_detection.white_max_v").as_int();
        min_contour_area_ = this->get_parameter("lane_detection.min_contour_area").as_double();
        aspect_ratio_min_ = this->get_parameter("lane_detection.aspect_ratio_min").as_double();
        aspect_ratio_max_ = this->get_parameter("lane_detection.aspect_ratio_max").as_double();

        // 加载斑马线检测参数
        zebra_roi_height_ratio_ = this->get_parameter("zebra_detection.roi_height_ratio").as_int();
        yellow_min_h_ = this->get_parameter("zebra_detection.yellow_min_h").as_int();
        yellow_min_s_ = this->get_parameter("zebra_detection.yellow_min_s").as_int();
        yellow_min_v_ = this->get_parameter("zebra_detection.yellow_min_v").as_int();
        yellow_max_h_ = this->get_parameter("zebra_detection.yellow_max_h").as_int();
        yellow_max_s_ = this->get_parameter("zebra_detection.yellow_max_s").as_int();
        yellow_max_v_ = this->get_parameter("zebra_detection.yellow_max_v").as_int();
        zebra_area_threshold_ratio_ = this->get_parameter("zebra_detection.area_threshold_ratio").as_double();

        // 加载红绿灯检测参数
        // traffic_light.red_roi_height_ratio
        red_roi_height_ratio_ = this->get_parameter("traffic_light.red_roi_height_ratio").as_int();
        red_min_h1_ = this->get_parameter("traffic_light.red_min_h1").as_int();
        red_min_s_ = this->get_parameter("traffic_light.red_min_s").as_int();
        red_min_v_ = this->get_parameter("traffic_light.red_min_v").as_int();
        red_max_h1_ = this->get_parameter("traffic_light.red_max_h1").as_int();
        red_max_s_ = this->get_parameter("traffic_light.red_max_s").as_int();
        red_max_v_ = this->get_parameter("traffic_light.red_max_v").as_int();
        red_min_h2_ = this->get_parameter("traffic_light.red_min_h2").as_int();
        red_max_h2_ = this->get_parameter("traffic_light.red_max_h2").as_int();
        min_red_area_ = this->get_parameter("traffic_light.min_red_area").as_int();

        // 加载终点线检测参数
        finish_roi_height_ratio_ = this->get_parameter("finish_line.roi_height_ratio").as_int();
        blue_min_h_ = this->get_parameter("finish_line.blue_min_h").as_int();
        blue_min_s_ = this->get_parameter("finish_line.blue_min_s").as_int();
        blue_min_v_ = this->get_parameter("finish_line.blue_min_v").as_int();
        blue_max_h_ = this->get_parameter("finish_line.blue_max_h").as_int();
        blue_max_s_ = this->get_parameter("finish_line.blue_max_s").as_int();
        blue_max_v_ = this->get_parameter("finish_line.blue_max_v").as_int();
        finish_area_threshold_ratio_ = this->get_parameter("finish_line.area_threshold_ratio").as_double();
    }
        // 车道线检测参数
    int lane_roi_height_ratio_;
    int white_min_h_, white_min_s_, white_min_v_;
    int white_max_h_, white_max_s_, white_max_v_;
    double min_contour_area_;
    double aspect_ratio_min_, aspect_ratio_max_;

    // 斑马线检测参数
    int zebra_roi_height_ratio_;
    int yellow_min_h_, yellow_min_s_, yellow_min_v_;
    int yellow_max_h_, yellow_max_s_, yellow_max_v_;
    double zebra_area_threshold_ratio_;

    // 红绿灯检测参数
    int red_roi_height_ratio_;
    int red_min_h1_, red_min_s_, red_min_v_;
    int red_max_h1_, red_max_s_, red_max_v_;
    int red_min_h2_, red_max_h2_;
    int min_red_area_;

    // 终点线检测参数
    int finish_roi_height_ratio_;
    int blue_min_h_, blue_min_s_, blue_min_v_;
    int blue_max_h_, blue_max_s_, blue_max_v_;
    double finish_area_threshold_ratio_;
};

int main(int argc, char * argv[]){
    // 初始化 ROS2 客户端；
    rclcpp::init(argc, argv);
    // 调用 spin 函数，并传入节点对象指针。
    rclcpp::spin(std::make_shared<ComputerVision>());
    // 释放资源；
    rclcpp::shutdown();
    return 0;
}


