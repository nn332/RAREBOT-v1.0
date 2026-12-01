#include "ks100e_hardware/ks100e_system.hpp"
#include <chrono>
#include <thread>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace ks100e_hardware
{

static void print_slave_state(ecx_contextt *ctx, int slave)
{
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d: state=0x%02X, ALstatus=0x%04X, name=%s",
                slave, ctx->slavelist[slave].state, ctx->slavelist[slave].ALstatuscode,
                ctx->slavelist[slave].name);
}

hardware_interface::CallbackReturn KS100ESystem::on_init(const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
        return hardware_interface::CallbackReturn::ERROR;

    ifname_ = "enp1s0";
    if (info.hardware_parameters.find("interface") != info.hardware_parameters.end())
        ifname_ = info.hardware_parameters.at("interface");
    else
        RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "No 'interface' param, using default: %s", ifname_.c_str());

    default_gear_ratio_ = 636620.0;
    if (info.hardware_parameters.find("gear_ratio") != info.hardware_parameters.end())
        default_gear_ratio_ = std::stod(info.hardware_parameters.at("gear_ratio"));

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Init on %s, gear_ratio=%.2f", ifname_.c_str(), default_gear_ratio_);

    if (!init_ethercat(ifname_))
        return hardware_interface::CallbackReturn::ERROR;

    // 从 URDF 中 ros2_control 部分获取实际控制的关节（j1~j5）
    for (const auto & joint : info_.joints)
        joint_names_.push_back(joint.name);

    if (slave_count_ != (int)joint_names_.size()) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Slave count %d != joint count %zu", slave_count_, joint_names_.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 添加虚拟关节 j6（用于运动学，无实际电机）
    joint_names_.push_back("j6");

    // ========== 映射：物理从站索引 -> URDF 关节索引 ==========
    // 接线变更：物理电机1（索引0）对应 URDF j3（索引2）
    //          物理电机2（索引1）对应 URDF j1（索引0）
    //          物理电机3（索引2）对应 URDF j2（索引1）
    //          物理电机4（索引3）对应 URDF j4（索引3）
    //          物理电机5（索引4）对应 URDF j5（索引4）
    joint_mapping_ = {2, 0, 1, 3, 4};
    // =====================================================

    // 调整内部缓冲区大小（实际电机数据只更新前 slave_count_ 个）
    hw_positions_.resize(joint_names_.size(), 0.0);
    hw_commands_.resize(joint_names_.size(), 0.0);
    target_positions_.resize(joint_names_.size(), 0);
    actual_positions_.resize(joint_names_.size(), 0);
    gear_ratios_.resize(joint_names_.size(), default_gear_ratio_);
    offsets_.resize(slave_count_ + 1);

    for (int i = 1; i <= slave_count_; i++) {
        offsets_[i] = {0, 2, 0, 2};
        RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d offsets: ctrl=%d, target=%d, status=%d, pos=%d",
                    i, offsets_[i].ctrl_off, offsets_[i].target_off, offsets_[i].status_off, offsets_[i].pos_off);
    }

    running_ = true;
    ethercat_thread_ = std::make_unique<std::thread>(&KS100ESystem::ethercat_thread_func, this);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KS100ESystem::on_configure(const rclcpp_lifecycle::State &)
{
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KS100ESystem::on_activate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Activating and enabling drives...");
    if (!enable_drives())
        return hardware_interface::CallbackReturn::ERROR;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KS100ESystem::on_deactivate(const rclcpp_lifecycle::State &)
{
    running_ = false;
    if (ethercat_thread_ && ethercat_thread_->joinable())
        ethercat_thread_->join();

    for (int i = 1; i <= slave_count_; i++) {
        set_target(i, 0);
        set_ctrl(i, 0x06);
    }
    ecx_send_processdata(&ctx_);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ecx_close(&ctx_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> KS100ESystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    for (size_t i = 0; i < joint_names_.size(); ++i)
        interfaces.emplace_back(joint_names_[i], "position", &hw_positions_[i]);
    return interfaces;
}

std::vector<hardware_interface::CommandInterface> KS100ESystem::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (size_t i = 0; i < joint_names_.size(); ++i)
        interfaces.emplace_back(joint_names_[i], "position", &hw_commands_[i]);
    return interfaces;
}

hardware_interface::return_type KS100ESystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    static const double gear_ratios_phys[5] = {
        -2235000.0,    // 物理电机0（j3）
        -2086000.0,    // 物理电机1（j1）
        -2086000.0,    // 物理电机2（j2）
        4624702.0,     // 物理电机3（j4）
        5660896.0 // 物理电机4（j5）
    };
    
    std::vector<int32_t> motor_actual(5);
    for (size_t i = 0; i < slave_count_; ++i) {
        motor_actual[i] = actual_positions_[i];
    }
    
    double ang_j1 = static_cast<double>(motor_actual[1]) / gear_ratios_phys[1];
    double ang_j2 = static_cast<double>(motor_actual[2]) / gear_ratios_phys[2];
    double ang_j3 = static_cast<double>(motor_actual[0]) / gear_ratios_phys[0];
    double ang_j4 = static_cast<double>(motor_actual[3]) / gear_ratios_phys[3];
    double ang_j5 = static_cast<double>(motor_actual[4]) / gear_ratios_phys[4];
    
    // 耦合补偿：
    // J4 = j4 + 2*j3
    // J5 = j5 + j4 - 2*j3
    hw_positions_[0] = ang_j1;
    hw_positions_[1] = ang_j2;
    hw_positions_[2] = ang_j3;
    hw_positions_[3] = ang_j4 -  ang_j3*0.723;
    hw_positions_[4] = ang_j5 + ang_j4*0.911 - ang_j3*0.723;
    hw_positions_[5] = 0.0;

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type KS100ESystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    static const double gear_ratios_phys[5] = {
        -2235000.0,
        -2086000.0,
        -2086000.0,
        4624702.0,
        5660896.0
    };

    std::fill(target_positions_.begin(), target_positions_.end(), 0);

    // 获取 URDF 目标角度
    double J1 = hw_commands_[0];
    double J2 = hw_commands_[1];
    double J3 = hw_commands_[2];
    double J4 = hw_commands_[3];
    double J5 = hw_commands_[4];

    // ----- 死区过滤：滤除微小指令 -----
    const double DEAD_ZONE = 1e-3;
    if (std::abs(J1) < DEAD_ZONE) J1 = 0.0;
    if (std::abs(J2) < DEAD_ZONE) J2 = 0.0;
    if (std::abs(J3) < DEAD_ZONE) J3 = 0.0;
    if (std::abs(J4) < DEAD_ZONE) J4 = 0.0;
    if (std::abs(J5) < DEAD_ZONE) J5 = 0.0;

    // ----- J5 齿隙补偿（16°）-----
    const double BACKLASH_ANGLE = 16.0 * 3.141592653 / 180.0;
    static double last_J5_cmd = 0.0;
    double J5_compensated = J5;

    if (std::abs(J5) > 1e-6 && (J5 * last_J5_cmd < 0.0)) {
        J5_compensated = (J5 > 0) ? (J5 + BACKLASH_ANGLE) : (J5 - BACKLASH_ANGLE);
    }
    last_J5_cmd = J5;
    J5 = J5_compensated;

    // ----- J4 齿隙补偿（5°）-----
    const double BACKLASH_ANGLE_J4 = 7.0 * 3.141592653 / 180.0;
    static double last_J4_cmd = 0.0;
    double J4_compensated = J4;

    if (std::abs(J4) > 1e-6 && (J4 * last_J4_cmd < 0.0)) {
        J4_compensated = (J4 > 0) ? (J4 + BACKLASH_ANGLE_J4) : (J4 - BACKLASH_ANGLE_J4);
    }
    last_J4_cmd = J4;
    J4 = J4_compensated;

    // 反向解算物理未补偿角度
    double j3 = J3;
    double j4 = J4 + j3 * 0.723;
    double j5 = J5 - j4 * 0.911 + j3 * 0.723;
    double j1 = J1;
    double j2 = J2;

    // 转换为物理电机目标脉冲
    std::vector<int32_t> motor_targets(5, 0);
    motor_targets[0] = static_cast<int32_t>(j3 * gear_ratios_phys[0]);
    motor_targets[1] = static_cast<int32_t>(j1 * gear_ratios_phys[1]);
    motor_targets[2] = static_cast<int32_t>(j2 * gear_ratios_phys[2]);
    motor_targets[3] = static_cast<int32_t>(j4 * gear_ratios_phys[3]);
    motor_targets[4] = static_cast<int32_t>(j5 * gear_ratios_phys[4]);

    for (size_t i = 0; i < slave_count_; ++i) {
        target_positions_[i] = motor_targets[i];
    }

    return hardware_interface::return_type::OK;
}
// ==================== EtherCAT 核心函数（与您之前成功版本完全一致） ====================

bool KS100ESystem::init_ethercat(const std::string & ifname)
{
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "=== Initializing SOEM on %s ===", ifname.c_str());

    if (!ecx_init(&ctx_, ifname.c_str())) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "ecx_init failed on %s", ifname.c_str());
        return false;
    }

    if (ecx_config_init(&ctx_) <= 0) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "No slaves found");
        return false;
    }
    slave_count_ = ctx_.slavecount;
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Found %d slaves", slave_count_);
    for (int i = 1; i <= slave_count_; i++) {
        print_slave_state(&ctx_, i);
    }

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Waiting for PRE_OP...");
    for (int i = 1; i <= slave_count_; i++) {
        int retry = 100;
        while (retry--) {
            ecx_readstate(&ctx_);
            if (ctx_.slavelist[i].state == EC_STATE_PRE_OP) break;
            usleep(10000);
        }
        if (ctx_.slavelist[i].state != EC_STATE_PRE_OP) {
            RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Slave %d not in PRE_OP", i);
            return false;
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Configuring PDO mapping...");
    ecx_config_map_group(&ctx_, io_map_, 0);

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Configuring DC...");
    ecx_configdc(&ctx_);
    ctx_.DCtime = 10000000;
    uint32_t shift_time = 20000;
    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        ecx_dcsync0(&ctx_, cnt, TRUE, ctx_.DCtime, shift_time);
    }
    while (ctx_.ecaterror) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "DC config error: %s", ecx_elist2string(&ctx_));
    }

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Waiting for SAFE_OP...");
    ecx_statecheck(&ctx_, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 3);
    if (ctx_.slavelist[0].state != EC_STATE_SAFE_OP) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Not all slaves reached SAFE_OP");
        for (int i = 1; i <= slave_count_; i++) {
            if (ctx_.slavelist[i].state != EC_STATE_SAFE_OP)
                RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Slave %d state=0x%02X", i, ctx_.slavelist[i].state);
        }
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "All slaves in SAFE_OP");

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Setting CSP mode (8) via SDO...");
    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        uint8_t mode = 8;
        if (ecx_SDOwrite(&ctx_, cnt, 0x6060, 0, FALSE, sizeof(mode), &mode, EC_TIMEOUTRXM) <= 0) {
            RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Failed to set mode 8 on slave %d", cnt);
            return false;
        }
        int8_t mode_disp;
        int lsize = sizeof(mode_disp);
        if (ecx_SDOread(&ctx_, cnt, 0x6061, 0, FALSE, &lsize, &mode_disp, EC_TIMEOUTRXM) > 0) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d mode display = %d", cnt, mode_disp);
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Requesting OP state...");
    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        ctx_.slavelist[cnt].state = EC_STATE_OPERATIONAL;
        ecx_writestate(&ctx_, cnt);
    }

    int timeout = 200;
    bool all_op = false;
    while (timeout-- && !all_op) {
        ecx_send_processdata(&ctx_);
        ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
        ecx_readstate(&ctx_);
        all_op = true;
        for (int i = 1; i <= slave_count_; i++) {
            if (ctx_.slavelist[i].state != EC_STATE_OPERATIONAL) {
                all_op = false;
                break;
            }
        }
        if (!all_op) usleep(10000);
    }

    for (int i = 1; i <= slave_count_; i++) {
        print_slave_state(&ctx_, i);
        if (ctx_.slavelist[i].state != EC_STATE_OPERATIONAL) {
            RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Slave %d failed to reach OP", i);
            return false;
        }
    }

    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d: Out %d bits (%d bytes), In %d bits (%d bytes)",
                    cnt, ctx_.slavelist[cnt].Obits, ctx_.slavelist[cnt].Obytes,
                    ctx_.slavelist[cnt].Ibits, ctx_.slavelist[cnt].Ibytes);
    }
    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        uint32_t motor_rev = 0, shaft_rev = 0;
        int lsize = sizeof(uint32_t);
        if (ecx_SDOread(&ctx_, cnt, 0x6091, 0x01, FALSE, &lsize, &motor_rev, EC_TIMEOUTRXM) > 0) {
            lsize = sizeof(uint32_t);
            if (ecx_SDOread(&ctx_, cnt, 0x6091, 0x02, FALSE, &lsize, &shaft_rev, EC_TIMEOUTRXM) > 0) {
                RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"),
                            "Slave %d gear ratio (6091): %u / %u = %.6f",
                            cnt, motor_rev, shaft_rev, (double)motor_rev / shaft_rev);
            }
        } else {
            RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "Failed to read 6091 from slave %d", cnt);
        }
    }
    // 读取并打印每个从站的制造商参数（用于确定编码器类型和分辨率）
    for (int cnt = 1; cnt <= slave_count_; cnt++) {
        uint16_t motor_sn = 0;
        uint16_t encoder_ver = 0;
        uint16_t bus_motor_sn = 0;
        uint16_t encoder_pulses = 0;
        int lsize = sizeof(uint16_t);

        // 读取电机编号 (2000h:01h)
        if (ecx_SDOread(&ctx_, cnt, 0x2000, 0x01, FALSE, &lsize, &motor_sn, EC_TIMEOUTRXM) > 0) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"),
                        "Slave %d Motor SN: %d (0x%04X)", cnt, motor_sn, motor_sn);
        } else {
            RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "Failed to read Motor SN from slave %d", cnt);
        }

        // 读取编码器版本 (2000h:05h)
        if (ecx_SDOread(&ctx_, cnt, 0x2000, 0x05, FALSE, &lsize, &encoder_ver, EC_TIMEOUTRXM) > 0) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"),
                        "Slave %d Encoder Version: 0x%04X", cnt, encoder_ver);
        } else {
            RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "Failed to read Encoder Version from slave %d", cnt);
        }

        // 读取总线电机型号 (2000h:06h)
        if (ecx_SDOread(&ctx_, cnt, 0x2000, 0x06, FALSE, &lsize, &bus_motor_sn, EC_TIMEOUTRXM) > 0) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"),
                        "Slave %d Bus Motor SN: %d (0x%04X)", cnt, bus_motor_sn, bus_motor_sn);
        } else {
            RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "Failed to read Bus Motor SN from slave %d", cnt);
        }

        // 读取编码器分频脉冲数 (2005h:12h) —— 电机转一圈的脉冲数
        if (ecx_SDOread(&ctx_, cnt, 0x2005, 0x12, FALSE, &lsize, &encoder_pulses, EC_TIMEOUTRXM) > 0) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"),
                        "Slave %d Encoder Pulses per Revolution: %d", cnt, encoder_pulses);
        } else {
            RCLCPP_WARN(rclcpp::get_logger("KS100ESystem"), "Failed to read Encoder Pulses from slave %d", cnt);
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "EtherCAT initialization successful (all slaves in OP).");
    return true;
}

bool KS100ESystem::enable_drives()
{
    RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "=== Enabling drives ===");

    // 先等待一段时间，让驱动器稳定
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 清零输出区
    for (int i = 1; i <= slave_count_; i++) {
        memset(ctx_.slavelist[i].outputs, 0, ctx_.slavelist[i].Obytes);
        set_target(i, 0);
    }
    ecx_send_processdata(&ctx_);
    ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
    usleep(50000);

    // 故障复位（多次）
    for (int retry = 0; retry < 3; retry++) {
        for (int i = 1; i <= slave_count_; i++) set_ctrl(i, 0x80);
        ecx_send_processdata(&ctx_);
        ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
        usleep(200000);
        for (int i = 1; i <= slave_count_; i++) set_ctrl(i, 0x00);
        ecx_send_processdata(&ctx_);
        ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
        usleep(200000);
    }

    // 使能序列
    uint16_t cmds[] = {0x06, 0x07, 0x0F};
    const char* cmd_names[] = {"Shutdown", "Switch on disabled", "Operation enabled"};
    for (int step = 0; step < 3; step++) {
        RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Send command: %s (0x%04X)", cmd_names[step], cmds[step]);
        for (int i = 1; i <= slave_count_; i++) set_ctrl(i, cmds[step]);
        ecx_send_processdata(&ctx_);
        ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
        usleep(200000);  // 200ms 延时
    }

    // 等待并检查状态字
    bool all_ok = true;
    for (int i = 1; i <= slave_count_; i++) {
        uint16_t status = get_status(i);
        // 等待最多 1 秒
        int timeout = 100;
        while (timeout-- && (status != 0x1637 && status != 0x1237 && ((status & 0x006F) != 0x0027))) {
            usleep(10000);
            status = get_status(i);
        }
        RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d status word = 0x%04X", i, status);
        uint8_t* in = ctx_.slavelist[i].inputs;
        if (in) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d inputs first 8: %02X %02X %02X %02X %02X %02X %02X %02X",
                        i, in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7]);
        }
        if ((status & 0x006F) == 0x0027 || status == 0x1637 || status == 0x1237) {
            RCLCPP_INFO(rclcpp::get_logger("KS100ESystem"), "Slave %d is in Operation Enabled", i);
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "Slave %d NOT in Operation Enabled (status=0x%04X)", i, status);
            all_ok = false;
        }
    }
    return all_ok;
}

void KS100ESystem::ethercat_thread_func()
{
    const auto cycle_time = std::chrono::microseconds(CYCLE_TIME_US);
    while (rclcpp::ok() && running_) {
        auto start = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            for (int i = 1; i <= slave_count_; i++) {
                set_ctrl(i, 0x0F);
                if (i <= (int)target_positions_.size())
                    set_target(i, target_positions_[i-1]);
            }
        }
        ecx_send_processdata(&ctx_);
        ecx_receive_processdata(&ctx_, EC_TIMEOUTRET);
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            for (int i = 1; i <= slave_count_; i++) {
                if (i <= (int)actual_positions_.size())
                    actual_positions_[i-1] = get_position_pdo(i);
            }
        }
        auto end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        if (elapsed < cycle_time)
            std::this_thread::sleep_for(cycle_time - elapsed);
    }
}

void KS100ESystem::set_ctrl(int slave, uint16_t val)
{
    if (slave < 1 || slave > slave_count_ || offsets_[slave].ctrl_off < 0) return;
    uint8_t * out = ctx_.slavelist[slave].outputs;
    if (!out) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "set_ctrl: outputs NULL for slave %d", slave);
        return;
    }
    *(uint16_t*)(out + offsets_[slave].ctrl_off) = val;
}

void KS100ESystem::set_target(int slave, int32_t val)
{
    if (slave < 1 || slave > slave_count_ || offsets_[slave].target_off < 0) return;
    uint8_t * out = ctx_.slavelist[slave].outputs;
    if (!out) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "set_target: outputs NULL for slave %d", slave);
        return;
    }
    *(int32_t*)(out + offsets_[slave].target_off) = val;
}

uint16_t KS100ESystem::get_status(int slave)
{
    if (slave < 1 || slave > slave_count_ || offsets_[slave].status_off < 0) return 0;
    uint8_t * in = ctx_.slavelist[slave].inputs;
    if (!in) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "get_status: inputs NULL for slave %d", slave);
        return 0;
    }
    return *(uint16_t*)(in + offsets_[slave].status_off);
}

int32_t KS100ESystem::get_position_pdo(int slave)
{
    if (slave < 1 || slave > slave_count_ || offsets_[slave].pos_off < 0) return 0;
    uint8_t * in = ctx_.slavelist[slave].inputs;
    if (!in) {
        RCLCPP_ERROR(rclcpp::get_logger("KS100ESystem"), "get_position_pdo: inputs NULL for slave %d", slave);
        return 0;
    }
    return *(int32_t*)(in + offsets_[slave].pos_off);
}

}  // namespace ks100e_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(ks100e_hardware::KS100ESystem, hardware_interface::SystemInterface)
