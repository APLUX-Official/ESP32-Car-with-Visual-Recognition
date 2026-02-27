/*  
  需求：决策层实现

    入口:
        订阅感知层发布的消息
        1.车道线偏移量
        2.红灯
        3.斑马线
        4.停止线
    过程：
        1.状态机切换车辆状态; ----- (enum 保存状态)
        2.根据最新的状态生成速度指令。 ------- （PID控制）
    出口：
        控制坦克运动
*/
// 包含头文件；
#include "rclcpp/rclcpp.hpp"
#include "tank_interface/msg/tank_command.hpp"
#include "tank_interface/srv/toggle.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::placeholders;

class PIDController {
public:
    PIDController(double kp, double ki, double kd) : kp_(kp), ki_(ki), kd_(kd), prev_error_(0), integral_(0) {}

    double compute(double error, double dt) {
        integral_ += error * dt;
        double derivative = (error - prev_error_) / dt;
        prev_error_ = error;
        return kp_ * error + ki_ * integral_ + kd_ * derivative;
    }

    void reset() {
        integral_ = 0;
        prev_error_ = 0;
    }

private:
    double kp_;
    double ki_;
    double kd_;
    double prev_error_;
    double integral_;
};

// 自定义节点类；
class ControlLogic : public rclcpp::Node{
public:
    ControlLogic(): Node("control_logic"){
        RCLCPP_INFO(this->get_logger(), "ControlLogic创建！}");

        this->declare_parameter("kp",0.3);
        this->declare_parameter("ki",0.05);
        this->declare_parameter("kd",0.01);
        this->declare_parameter("normal_speed",60);
        this->declare_parameter("slow_speed",30);
        this->declare_parameter("min_speed",20);
        this->declare_parameter("max_speed",100);

        kp = this->get_parameter("kp").as_double();
        ki = this->get_parameter("ki").as_double();
        kd = this->get_parameter("kd").as_double();

        normal_speed = (int8_t)(this->get_parameter("normal_speed").as_int());
        slow_speed = (int8_t)(this->get_parameter("slow_speed").as_int());
        min_speed = (int8_t)(this->get_parameter("min_speed").as_int());
        max_speed = (int8_t)(this->get_parameter("max_speed").as_int());


        pid_control = std::make_shared<PIDController>(kp,ki,kd);

        current_state = State::STOP;
        // 订阅感知层发布的消息
        lane_offset_sub = this->create_subscription<std_msgs::msg::Float32>(
            "lane_offset",10,std::bind(&ControlLogic::do_lane_offset,this,_1));
        zebra_crossing_sub = this->create_subscription<std_msgs::msg::String>(
            "zebra_crossing_detect", 10, std::bind(&ControlLogic::do_zebra_crossing, this, _1));
        traffic_light_sub = this->create_subscription<std_msgs::msg::String>(
            "traffic_light_detect", 10, std::bind(&ControlLogic::do_traffic_light, this, _1));
        finish_line_sub = this->create_subscription<std_msgs::msg::String>(
            "finish_line_detect", 10, std::bind(&ControlLogic::do_finish_line, this, _1));
        // 速度指令发布对象
        command_pub = this->create_publisher<tank_interface::msg::TankCommand>("tank_command",10);
        
        // 服务
        toggle_service = this->create_service<tank_interface::srv::Toggle>("toggle",std::bind(&ControlLogic::toggle,this,_1,_2));

        last_time = this->now();

    }
    ~ControlLogic(){
        send_command(0,0); // 向控制层控制层发送停止指令
    }
private:

    void toggle(const tank_interface::srv::Toggle::Request::SharedPtr request, tank_interface::srv::Toggle::Response::SharedPtr response){
      RCLCPP_ERROR(this->get_logger(),"flag = %d",flag);
      flag = request->flag;
      pid_control->reset();
    }

    rclcpp::Publisher<tank_interface::msg::TankCommand>::SharedPtr command_pub;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr lane_offset_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr traffic_light_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zebra_crossing_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr finish_line_sub;
    rclcpp::Service<tank_interface::srv::Toggle>::SharedPtr toggle_service;
    float lane_offset;
    int flag;
    std::string zebra_crossing_detected;
    std::string traffic_light_state;
    std::string finish_line_detected;
    std::shared_ptr<PIDController> pid_control;
    rclcpp::Time last_time; // 上次调速的时刻

    double kp,ki,kd;
    int8_t normal_speed, slow_speed, min_speed, max_speed;

    enum class State{
      NORMAL_DRIVE,
      SLOW_DOWN,
      STOP
    };

    State current_state;

    // 根据订阅到的消息，区更新车辆状态
    void updateState(){
      // 根据当前状态以及感知数据进行状态更改
      // 状态优先级 STOP > SLOW_DOWN > NORMAL_DRIVE
      // 根据当前状态以及感知数据按照逻辑切换
      if (flag == 0)
      {
        return;
      }
      
      switch (current_state)
      {
      case State::NORMAL_DRIVE: // 当前正常行驶
        if (traffic_light_state == "RED" || finish_line_detected == "DETECTED")
        {
          current_state = State::STOP;
        } else if (zebra_crossing_detected == "DETECTED")
        {
          current_state = State::SLOW_DOWN;
        }
        break;
      case State::SLOW_DOWN:
        if (traffic_light_state == "RED" || finish_line_detected == "DETECTED")
        {
          current_state = State::STOP;
        } else if (zebra_crossing_detected == "NOT_DETECTED")
        {
          current_state = State::NORMAL_DRIVE;
        }
        
        break;
      
      case State::STOP:
        if (traffic_light_state != "RED" && finish_line_detected != "DETECTED")
        {
          if (zebra_crossing_detected == "DETECTED")
          {
            current_state = State::SLOW_DOWN;
          } else {
            current_state = State::NORMAL_DRIVE;
          }
          
        }
        break;
      }

    }
    // 根据更新后的状态，发布速度指令
    void executeState(){
        if (flag == 0)
        {

          RCLCPP_INFO(this->get_logger(),"未开启智能驾驶功能....");
          send_command(0,0);
          return;
        }
        
        RCLCPP_INFO(this->get_logger(),"------------------------------------------------");
        RCLCPP_INFO(this->get_logger(),"-----当前状态:%d (0：正常 1：慢速 2：停止)------", current_state);
        RCLCPP_INFO(this->get_logger(),"------------------------------------------------");

        rclcpp::Time now = this->now();
        double dt = (now - last_time).seconds();
        last_time = now;

        switch (current_state)
        {
        case State::NORMAL_DRIVE:
          // PID控制
          // send_command(60,60);
          pid_ctl(dt,normal_speed);
          break;
        case State::SLOW_DOWN:
          // 减速行驶
          pid_ctl(dt,slow_speed);
          // send_command(30,30);
          break;
        case State::STOP:
          // 停止
          send_command(0,0);
          break;
        }

    }
    void pid_ctl(double dt,int8_t base_speed){

        // 主要调用 PID 工具类的函数,产生一个输出（这个输出是调节左右轮的速度差的）
        // compute(double error, double dt) 参数1误差 参数2是两次调速的时间间隔
        double out = pid_control->compute(lane_offset,dt);
        // 分析 : 误差 = 屏幕中心 - 车道线中心 
        // 误差 > 0 那么 右轮快 左轮慢
        
        int8_t left = base_speed - out;
        int8_t right = base_speed + out;

        left = std::clamp(left,min_speed,max_speed);
        right = std::clamp(right,min_speed,max_speed);

        send_command(left,right);
    }
    void send_command(int8_t left, int8_t right){
        tank_interface::msg::TankCommand command;
        command.left_speed = left;
        command.right_speed = right;
        command_pub->publish(command);
    } 
    void do_lane_offset(const std_msgs::msg::Float32 & offset){
        // 获取发布的数据
      lane_offset = offset.data;
      RCLCPP_INFO(this->get_logger(),"车道偏移量:%.2f", lane_offset);
      updateState();
      executeState();
    }
    void do_zebra_crossing(const std_msgs::msg::String & zebra_crossing){
      zebra_crossing_detected = zebra_crossing.data;
      RCLCPP_INFO(this->get_logger(),"斑马线检测状态:%s",zebra_crossing_detected.c_str());
      updateState();
      executeState();
    
    }
    void do_traffic_light(const std_msgs::msg::String & traffic_light){
      traffic_light_state = traffic_light.data;
      RCLCPP_INFO(this->get_logger(),"红灯检测状态:%s",traffic_light_state.c_str());
      updateState();
      executeState();
    }
    void do_finish_line(const std_msgs::msg::String & finish_line){
      finish_line_detected = finish_line.data;
      RCLCPP_INFO(this->get_logger(),"停止线检测状态:%s",finish_line_detected.c_str());
      updateState();
      executeState();
    }
};

int main(int argc, char * argv[]){
    // 初始化 ROS2 客户端；
    rclcpp::init(argc, argv);
    // 调用 spin 函数，并传入节点对象指针。
    rclcpp::spin(std::make_shared<ControlLogic>());
    // 释放资源；
    rclcpp::shutdown();
    return 0;
}


