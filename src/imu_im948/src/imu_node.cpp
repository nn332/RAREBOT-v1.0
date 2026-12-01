#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <serial/serial.h>
#include "imu_im948/im948_CMD.h"
#include <memory>
#include <chrono>
#include <string>

// im948_CMD.cpp 提供的 publisher 注入接口
extern "C" void im948_set_publisher(
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub,
    rclcpp::Clock::SharedPtr clk);

serial::Serial com;

// im948_CMD.cpp 会调用这个函数发送串口数据
int UART_Write(const U8* buf, int Len)
{
    return static_cast<int>(com.write(buf, Len));
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("imu_node");

    // ===== 参数：端口、波特率 =====
    node->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    node->declare_parameter<int>("baudrate", 115200);
    node->declare_parameter<int>("report_hz", 60);

    std::string port = node->get_parameter("port").as_string();
    int baud = node->get_parameter("baudrate").as_int();
    int report_hz = node->get_parameter("report_hz").as_int();

    // ===== 创建 publisher =====
    auto imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 20);
    im948_set_publisher(imu_pub, node->get_clock());

    // ===== 打开串口 =====
    try {
        com.setPort(port);
        com.setBaudrate(baud);
        serial::Timeout to = serial::Timeout::simpleTimeout(1000);
        com.setTimeout(to);
        com.open();
    }
    catch (serial::IOException& e) {
        RCLCPP_ERROR(node->get_logger(), "无法打开串口 %s: %s",
            port.c_str(), e.what());
        rclcpp::shutdown();
        return -1;
    }

    if (!com.isOpen()) {
        RCLCPP_ERROR(node->get_logger(), "串口未打开");
        rclcpp::shutdown();
        return -1;
    }

    RCLCPP_INFO(node->get_logger(), "✅ 串口已打开: %s @ %d bps", port.c_str(), baud);

    // ===== 初始化 IM948 模块 =====
    // Cmd_12: 参数 = 静止加速度阈值5, 静止归零255, 动态归零0, 融合磁场0, 气压滤波2,
    //          上报频率, 陀螺滤波1, 加速滤波3, 磁滤波5, 订阅tag
    // 0x0026 = bit1(含重力加速度) + bit2(角速度) + bit5(四元数)
    Cmd_12(5, 255, 0, 0, 2, (U8)report_hz, 1, 3, 5, 0x0026);
    Cmd_03();  // 唤醒传感器
    Cmd_19();  // 开启主动上报

    RCLCPP_INFO(node->get_logger(), "✅ IM948 已配置，开始发布 /imu/data");

    // ===== 主循环 =====
    unsigned char tmpdata[4096];
    rclcpp::WallRate loop_rate(200);

    while (rclcpp::ok()) {
        auto data_size = com.available();
        if (data_size) {
            com.read(tmpdata, data_size);
            for (size_t i = 0; i < data_size; i++) {
                Cmd_GetPkt(tmpdata[i]);
            }
        }
        rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    com.close();
    RCLCPP_INFO(node->get_logger(), "IMU 节点已退出");
    rclcpp::shutdown();
    return 0;
}