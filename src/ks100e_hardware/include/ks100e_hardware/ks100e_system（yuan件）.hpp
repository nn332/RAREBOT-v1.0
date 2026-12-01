// ks100e_hardware/include/ks100e_hardware/ks100e_system.hpp
#ifndef KS100E_SYSTEM_HPP_
#define KS100E_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>
#include <atomic>
#include <thread>
#include <mutex>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"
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

    static constexpr size_t CYCLE_TIME_US = 10000;
    std::atomic<bool> running_{false};
    std::unique_ptr<std::thread> ethercat_thread_;
    std::mutex data_mutex_;

    std::string ifname_;
    double default_gear_ratio_;

    // IOmap 缓冲区
    static const int EC_IO_MAP_SIZE = 4096;
    uint8_t io_map_[EC_IO_MAP_SIZE];

    // 新增：物理从站索引 -> URDF 关节索引的映射
    std::vector<int> joint_mapping_;
};

}  // namespace ks100e_hardware

#endif
