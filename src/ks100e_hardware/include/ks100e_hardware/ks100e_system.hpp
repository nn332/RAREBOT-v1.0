// ks100e_hardware/include/ks100e_hardware/ks100e_system.hpp
#ifndef KS100E_SYSTEM_HPP_
#define KS100E_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>
#include <atomic>
#include <thread>
#include <mutex>
#include <fstream>
#include <sstream>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "soem/soem.h"

namespace ks100e_hardware
{

struct PdoOffsets {
    int ctrl_off;
    int target_off;
    int status_off;
    int pos_off;
};

class KS100ESystem : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(KS100ESystem)

    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

private:
    bool init_ethercat(const std::string & ifname);
    bool enable_drives();
    void ethercat_thread_func();

    void set_ctrl(int slave, uint16_t val);
    void set_target(int slave, int32_t val);
    uint16_t get_status(int slave);
    int32_t get_position_pdo(int slave);

    ecx_contextt ctx_;
    int slave_count_ = 0;
    std::vector<PdoOffsets> offsets_;
    std::vector<std::string> joint_names_;
    std::vector<double> hw_positions_;
    std::vector<double> hw_commands_;
    std::vector<int32_t> target_positions_;
    std::vector<int32_t> actual_positions_;
    std::vector<double> gear_ratios_;
    std::vector<double> prev_hw_positions_; // 用于计算全局速度
    
    static constexpr size_t CYCLE_TIME_US = 10000;
    std::atomic<bool> running_{false};
    std::unique_ptr<std::thread> ethercat_thread_;
    std::mutex data_mutex_;

    std::string ifname_;
    double default_gear_ratio_;

    // IOmap 缓冲区
    static const int EC_IO_MAP_SIZE = 4096;
    uint8_t io_map_[EC_IO_MAP_SIZE];

    // 物理从站索引 -> URDF 关节索引的映射
    std::vector<int> joint_mapping_;
    std::atomic<long long> last_imu_rx_ms_{0};
    // ===== IMU 相关 =====
    rclcpp::Node::SharedPtr imu_node_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr imu_executor_;
    std::thread imu_thread_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    std::atomic<double> imu_pitch_deg_{0.0};
    std::atomic<bool> imu_running_{false};
    std::atomic<bool> imu_data_valid_{false};
    bool imu_enabled_ = true;

    // 二次标定系数：j2_true_deg = c2 * imu^2 + c1 * imu + c0
    double imu_c2_ =  0.0007545218;
    double imu_c1_ = -0.9020679362;
    double imu_c0_ = -1.7497774883;
        // IMU 标定参数（零位 + 符号模型）
    double imu_zero_raw_ = 0.0;
    double imu_sign_ = -1.0;
    double imu_zero_phys_ = 0.0;
    
    // IMU 标定范围外的外推保护
    double imu_range_min_ = -70.0;   // 度
    double imu_range_max_ =   0.0;   // 度
    double current_deformation_rad_ = 0.0;   // 当前形变（物理角 − 编码器），供 write() 补偿
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void load_imu_calib();

    // ===== 用于 J2 速度判断 =====
    double prev_j2_enc_ = 0.0;
    double filtered_v_j2_ = 0.0;

    // ===== 齿隙补偿状态（用于 read() 修正）=====
    double last_J4_cmd_ = 0.0;
    double last_J5_cmd_ = 0.0;
    double J4_backlash_state_ = 0.0;  // 当前生效的 J4 齿隙补偿值（rad）
    double J5_backlash_state_ = 0.0;  // 当前生效的 J5 齿隙补偿值（rad）

    // ===== J2 重力形变单次补偿状态机 =====
    enum J2State { 
        J2_MOVING,       // 运动中
        J2_SAMPLING,     // 停稳后，采样 IMU 阶段
        J2_COMPENSATING, // 执行单次补偿动作阶段
        J2_LOCKED        // 补偿完毕，死锁状态
    };
    J2State j2_state_ = J2_MOVING;
    
    double last_j2_cmd_rad_ = 0.0;     // 记录上一次的目标指令，用于检测新动作
    double j2_comp_offset_rad_ = 0.0;  // 计算出的最终单次补偿量
    double stable_time_sec_ = 0.0;     // 稳定计时器 (秒)
    
    int imu_sample_count_ = 0;         // IMU采样计数器
    double imu_sample_sum_rad_ = 0.0;  // IMU角度累加器 (用于求平均)
};

}  // namespace ks100e_hardware

#endif
