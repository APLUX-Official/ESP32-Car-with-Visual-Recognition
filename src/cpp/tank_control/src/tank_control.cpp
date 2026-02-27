/*  
  需求：订阅速度消息，并解析成机器人所需的字节数组，通过wifi以UDP的方式发送出去。
  核心:
      1.订阅速度消息，并解析出速度指令；
      2.转换并发送速度消息。
*/
// 包含头文件；
#include "rclcpp/rclcpp.hpp"
#include "tank_interface/msg/tank_command.hpp"
#include "sys/socket.h"
#include "netinet/in.h"
#include "arpa/inet.h"

using namespace std::placeholders;
// 自定义节点类；
class TankControl : public rclcpp::Node{
public:
    TankControl(): Node("tank_control"){
        RCLCPP_INFO(this->get_logger(), "TankControl创建！");

        // 参数化设置 IP 与 端口
        this->declare_parameter("ip","192.168.4.1");
        this->declare_parameter("port",9000);
        this->declare_parameter("reversed",-1); // 翻转

        ip_address = this->get_parameter("ip").as_string();
        port = this->get_parameter("port").as_int();
        reversed = this->get_parameter("reversed").as_int();

        // 初始化UDP通信
        init_udp();
        // 订阅速度消息，并解析出速度指令；
        command_sub = this->create_subscription<tank_interface::msg::TankCommand>
                ("tank_command",10,std::bind(&TankControl::do_command,this,_1));
    }
    ~TankControl(){
      send_command(0,0);
    }
private:
    int socket_cli;
    int port;
    std::string ip_address;
    int reversed;
    struct sockaddr_in socket_server;
    rclcpp::Subscription<tank_interface::msg::TankCommand>::SharedPtr command_sub;
    void do_command(const tank_interface::msg::TankCommand & command){
        int8_t left = command.left_speed * reversed;
        int8_t right = command.right_speed * reversed;
        send_command(left,right);
    }
    // 单独封装一个函数用于数据的发送

    
    void send_command(int8_t left, int8_t right){
        // 组织数据
        std::vector<int8_t> buf = {
          0x24, (int8_t)0xc1, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00
        };
        buf[6] = left;
        buf[8] = right;
        // 发送函数
        /*
            sendto(
                socket_cli,       // 1. 客户端套接字描述符（由 socket() 创建）
                buf.data(),       // 2. 待发送数据的缓冲区（如 std::vector 或 std::string 的数据指针）
                buf.size(),       // 3. 数据长度（字节数）
                0,                // 4. 发送标志（0 表示默认行为，无特殊选项）
                (const sockaddr *)&socket_server, // 5. 目标服务器地址结构体（强制转换为 sockaddr* 类型）
                sizeof(socket_server) // 6. 地址结构体的大小
            );
        */
        sendto(socket_cli,buf.data(),buf.size(),0,(const sockaddr *)&socket_server,sizeof(socket_server));
    }
    void init_udp(){
        // 创建客户端
        socket_cli = socket(AF_INET,SOCK_DGRAM,0);
        // 创建服务端
        socket_server.sin_family = AF_INET;
        socket_server.sin_port = htons(port); // 主机字节序转换为网络字节序
        // 将点分十进制的 IP 地址字符串（如 "192.168.1.100"）转换为二进制形式（struct in_addr），并存入 socket_server.sin_addr。
        inet_pton(AF_INET,ip_address.c_str(),&socket_server.sin_addr);

   }
};

int main(int argc, char * argv[]){
    // 初始化 ROS2 客户端；
    rclcpp::init(argc, argv);
    // 调用 spin 函数，并传入节点对象指针。
    rclcpp::spin(std::make_shared<TankControl>());
    // 释放资源；
    rclcpp::shutdown();
    return 0;
}













































// /*  
//   需求:通过 Socke 发送数据到智能车
// */
// // 包含头文件；
// #include "rclcpp/rclcpp.hpp"
// #include <sys/socket.h>
// #include <netinet/in.h>
// #include <arpa/inet.h>

// using namespace std::chrono_literals;

// // 自定义节点类；
// class TankControl : public rclcpp::Node{
// public:
//     TankControl(): Node("tank_control"){
//         RCLCPP_INFO(this->get_logger(), "TankControl创建！");

//         ip_addr = "192.168.4.1";

//         // 创建 Socket 客户端
//         socket_cli = socket(AF_INET,SOCK_DGRAM,0); //
//         // 声明服务端信息
//         sock_in.sin_family = AF_INET;
//         sock_in.sin_port = htons(9000);
//         inet_pton(AF_INET,ip_addr.c_str(),&sock_in.sin_addr);
//         // 发送
//         timer_ = this->create_wall_timer(100ms,std::bind(&TankControl::on_timer,this));
//     }
// private:
//     int socket_cli;
//     struct sockaddr_in sock_in;
//     std::string ip_addr;
//     rclcpp::TimerBase::SharedPtr timer_;

//     void on_timer(){
//       // udp 消息发送
//       std::vector<int8_t> buf = {
//         0x24, (int8_t)0xc1, 0x00, 0x00, 0x0a, 0x00, 0x50, 0x00, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00
//       };
//       //
//       sendto(socket_cli,buf.data(),buf.size(),0,(const sockaddr *)&sock_in,sizeof(sock_in));
//     }
// };

// int main(int argc, char * argv[]){
//     // 初始化 ROS2 客户端；
//     rclcpp::init(argc, argv);
//     // 调用 spin 函数，并传入节点对象指针。
//     rclcpp::spin(std::make_shared<TankControl>());
//     // 释放资源；
//     rclcpp::shutdown();
//     return 0;
// }

