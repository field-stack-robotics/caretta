#include "caretta_hardware/caretta_system.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <termios.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace caretta_hardware
{

    namespace
    {
    // int -> LibSerial enum; returns false for a rate we do not support
    bool to_baud_rate(int baud, LibSerial::BaudRate &out)
    {
        switch (baud)
        {
        case 57600:
            out = LibSerial::BaudRate::BAUD_57600;
            return true;
        case 115200:
            out = LibSerial::BaudRate::BAUD_115200;
            return true;
        case 230400:
            out = LibSerial::BaudRate::BAUD_230400;
            return true;
        case 460800:
            out = LibSerial::BaudRate::BAUD_460800;
            return true;
        case 921600:
            out = LibSerial::BaudRate::BAUD_921600;
            return true;
        default:
            return false;
        }
    }

    // ---- battery ----
    constexpr double BATTERY_TIMEOUT_S = 1.0;     // no 'b' line this long: battery data missing
    constexpr double BATTERY_ABSENT_CELL_V = 2.5; // below this per cell nothing is plugged in
                                                  // (the INA219 runs from the ESP32's 3V3 and reads ~0 V)
    constexpr double PACK_RESISTANCE_OHM = 0.05;  // 3S 2200 mAh 35C pack + leads, for the sag under load
    constexpr double REST_CURRENT_A = 0.15;       // below this the voltage is close to the resting voltage
    constexpr double REST_SETTLE_S = 10.0;        // ... once it has stayed low this long
    constexpr double REST_PULL_TAU_S = 60.0;      // then the charge moves towards it with this time constant
    constexpr double LOW_CELL_V = 3.5;            // warn below this (resting, per cell), again once above
    constexpr double LOW_CELL_CLEAR_V = 3.6;
    constexpr double MAX_INTEGRATION_DT_S = 1.0;  // a longer gap is not integrated
    constexpr double SOC_RESET_GAP_S = 30.0;      // no data this long: the charge is estimated afresh

    // Resting voltage per cell -> state of charge, typical LiPo curve
    struct OcvPoint
    {
        double volts;
        double soc;
    };
    constexpr OcvPoint LIPO_OCV[] = {
        {3.27, 0.00}, {3.61, 0.05}, {3.69, 0.10}, {3.71, 0.15}, {3.73, 0.20}, {3.75, 0.25},
        {3.77, 0.30}, {3.79, 0.35}, {3.80, 0.40}, {3.82, 0.45}, {3.84, 0.50}, {3.85, 0.55},
        {3.87, 0.60}, {3.91, 0.65}, {3.95, 0.70}, {3.98, 0.75}, {4.02, 0.80}, {4.08, 0.85},
        {4.11, 0.90}, {4.15, 0.95}, {4.20, 1.00}};

    double lipo_soc(double cell_volts)
    {
        constexpr size_t n = sizeof(LIPO_OCV) / sizeof(LIPO_OCV[0]);
        if (cell_volts <= LIPO_OCV[0].volts)
        {
            return 0.0;
        }
        for (size_t k = 1; k < n; k++)
        {
            if (cell_volts <= LIPO_OCV[k].volts)
            {
                const double f = (cell_volts - LIPO_OCV[k - 1].volts) / (LIPO_OCV[k].volts - LIPO_OCV[k - 1].volts);
                return LIPO_OCV[k - 1].soc + f * (LIPO_OCV[k].soc - LIPO_OCV[k - 1].soc);
            }
        }
        return 1.0;
    }
    } // namespace

    CallbackReturn CarettaSystem::on_init(const hardware_interface::HardwareInfo &info)
    {
        // 1. Let the base class store the URDF info in info_
        if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }

        auto logger = rclcpp::get_logger("CarettaSystem");
        const auto &params = info_.hardware_parameters; // std::unordered_map<std::string, std::string>

        // 2. Required parameter: serial port
        auto it = params.find("port");
        if (it == params.end())
        {
            RCLCPP_FATAL(logger, "Missing hardware parameter 'port'");
            return CallbackReturn::ERROR;
        }
        port_ = it->second;

        // 3. Optional parameter: baud_rate (keep 115200 if missing)
        it = params.find("baud_rate");
        if (it != params.end())
        {
            try
            {
                baud_rate_ = std::stoi(it->second);
            }
            catch (const std::exception &e)
            {
                RCLCPP_FATAL(logger, "Bad 'baud_rate' value '%s': %s", it->second.c_str(), e.what());
                return CallbackReturn::ERROR;
            }
        }

        // 4. Required parameter: counts_per_rev, must be > 0
        it = params.find("counts_per_rev");
        if (it == params.end())
        {
            RCLCPP_FATAL(logger, "Missing hardware parameter 'counts_per_rev'");
            return CallbackReturn::ERROR;
        }
        try
        {
            counts_per_rev_ = std::stod(it->second);
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(logger, "Bad 'counts_per_rev' value '%s': %s", it->second.c_str(), e.what());
            return CallbackReturn::ERROR;
        }
        if (counts_per_rev_ <= 0.0)
        {
            RCLCPP_FATAL(logger, "'counts_per_rev' must be > 0, got %.3f", counts_per_rev_);
            return CallbackReturn::ERROR;
        }

        // 5. Exactly 2 joints: [0] left, [1] right
        if (info_.joints.size() != 2)
        {
            RCLCPP_FATAL(logger, "Expected 2 joints, got %zu", info_.joints.size());
            return CallbackReturn::ERROR;
        }
        if (info_.joints[0].name.find("left") == std::string::npos ||
            info_.joints[1].name.find("right") == std::string::npos)
        {
            RCLCPP_FATAL(logger, "Joint order must be left, right; got '%s', '%s'",
                         info_.joints[0].name.c_str(), info_.joints[1].name.c_str());
            return CallbackReturn::ERROR;
        }

        // 6. Fix the vector sizes once (the controller will hold pointers into them)
        cmd_velocity_.resize(info_.joints.size(), 0.0);
        state_position_.resize(info_.joints.size(), 0.0);
        state_velocity_.resize(info_.joints.size(), 0.0);

        // 7. Optional battery parameters
        try
        {
            if ((it = params.find("battery_topic")) != params.end())
                battery_topic_ = it->second;
            if ((it = params.find("battery_frame_id")) != params.end())
                battery_frame_id_ = it->second;
            if ((it = params.find("battery_capacity")) != params.end())
                battery_capacity_ah_ = std::stod(it->second);
            if ((it = params.find("battery_cells")) != params.end())
                battery_cells_ = std::stoi(it->second);
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(logger, "Bad battery parameter '%s': %s", it->second.c_str(), e.what());
            return CallbackReturn::ERROR;
        }
        if (battery_capacity_ah_ <= 0.0 || battery_cells_ < 1)
        {
            RCLCPP_FATAL(logger, "battery_capacity must be > 0 and battery_cells >= 1");
            return CallbackReturn::ERROR;
        }

        // 8. Battery publisher on its own node. No global arguments: the remaps and parameter
        // files given to ros2_control_node are not meant for it (a __node remap would rename it)
        // Reliable (the default QoS), so Nav2's IsBatteryLow condition, which subscribes reliable,
        // gets it too.
        std::string battery_topic_name;
        try
        {
            battery_node_ = std::make_shared<rclcpp::Node>(
                "caretta_battery",
                rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false));
            auto publisher = battery_node_->create_publisher<sensor_msgs::msg::BatteryState>(battery_topic_, 10);
            battery_topic_name = publisher->get_topic_name();
            battery_pub_ = std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::BatteryState>>(publisher);
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(logger, "Cannot create the battery publisher: %s", e.what());
            return CallbackReturn::ERROR;
        }

        RCLCPP_INFO(logger, "port %s, %d baud, %.1f counts/rev; battery %dS %.2f Ah on %s",
                    port_.c_str(), baud_rate_, counts_per_rev_, battery_cells_, battery_capacity_ah_,
                    battery_topic_name.c_str());
        return CallbackReturn::SUCCESS;
    }

    void CarettaSystem::set_raw_mode()
    {
        // LibSerial keeps the terminal modes the port already has. After a boot a USB serial port is
        // in "cooked" mode (icanon, echo, icrnl, ixon): the kernel then echoes every byte back to the
        // ESP32 and holds the data line by line, and no 'e' line ever reaches read(). Make it raw,
        // the baud rate set above stays.
        const int fd = serial_.GetFileDescriptor();
        termios tty{};
        if (tcgetattr(fd, &tty) != 0)
        {
            throw std::runtime_error("tcgetattr failed");
        }
        cfmakeraw(&tty);
        tty.c_cflag |= (CLOCAL | CREAD); // ignore modem lines, enable the receiver
        tty.c_cc[VMIN] = 0;              // read() never blocks the control loop
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd, TCSANOW, &tty) != 0)
        {
            throw std::runtime_error("tcsetattr failed");
        }
    }

    CallbackReturn CarettaSystem::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        auto logger = rclcpp::get_logger("CarettaSystem");

        LibSerial::BaudRate baud;
        if (!to_baud_rate(baud_rate_, baud))
        {
            RCLCPP_FATAL(logger, "Unsupported baud_rate %d", baud_rate_);
            return CallbackReturn::ERROR;
        }

        try
        {
            // Opening the port resets the ESP32 (auto-reset circuit); its boot text is ignored by read()
            serial_.Open(port_);
            serial_.SetBaudRate(baud);
            set_raw_mode();
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(logger, "Cannot open %s: %s", port_.c_str(), e.what());
            if (serial_.IsOpen())
            {
                serial_.Close(); // Open worked but SetBaudRate failed: do not leave it half open
            }
            return CallbackReturn::ERROR;
        }

        rx_buffer_.clear();
        RCLCPP_INFO(logger, "Opened %s at %d baud", port_.c_str(), baud_rate_);
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn CarettaSystem::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        if (serial_.IsOpen())
        {
            serial_.Close();
        }
        RCLCPP_INFO(rclcpp::get_logger("CarettaSystem"), "Closed %s", port_.c_str());
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> CarettaSystem::export_state_interfaces()
    {
        // Give the controllers the addresses of our state variables; read() keeps them up to date
        std::vector<hardware_interface::StateInterface> state_interfaces;
        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            state_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_POSITION, &state_position_[i]);
            state_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &state_velocity_[i]);
        }
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> CarettaSystem::export_command_interfaces()
    {
        // diff_drive_controller writes wheel speeds (rad/s) straight into cmd_velocity_; write() sends them
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            command_interfaces.emplace_back(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &cmd_velocity_[i]);
        }
        return command_interfaces;
    }

    void CarettaSystem::send_line(const std::string &line)
    {
        // Throws on a serial error; the callers decide what that means for them
        serial_.Write(line);
    }

    CallbackReturn CarettaSystem::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        auto logger = rclcpp::get_logger("CarettaSystem");

        // Start from rest: no command, positions re-zeroed on the first 'e' line
        std::fill(cmd_velocity_.begin(), cmd_velocity_.end(), 0.0);
        std::fill(state_position_.begin(), state_position_.end(), 0.0);
        std::fill(state_velocity_.begin(), state_velocity_.end(), 0.0);
        have_ticks_ = false;
        warned_silent_ = false;
        first_read_ = true;
        bytes_received_ = 0;
        last_line_.clear();
        have_battery_ = false;
        warned_battery_silent_ = false;
        warned_battery_low_ = false;
        soc_valid_ = false; // the battery may have been swapped while inactive
        rest_s_ = 0.0;

        try
        {
            serial_.FlushIOBuffers(); // drop old bytes (boot text of the ESP32, stale 'e' lines)
            rx_buffer_.clear();
            send_line("v 0 0\n");
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(logger, "Serial error on activate: %s", e.what());
            return CallbackReturn::ERROR;
        }

        RCLCPP_INFO(logger, "Activated, waiting for encoder data");
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn CarettaSystem::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
    {
        // Stop the motors now instead of waiting for the firmware timeout
        try
        {
            send_line("v 0 0\n");
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("CarettaSystem"), "Could not send stop: %s", e.what());
        }
        RCLCPP_INFO(rclcpp::get_logger("CarettaSystem"), "Deactivated, motors stopped");
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type CarettaSystem::read(const rclcpp::Time &time,
                                                        const rclcpp::Duration & /*period*/)
    {
        auto logger = rclcpp::get_logger("CarettaSystem");

        // 1. Take whatever bytes are waiting, never block the control loop
        try
        {
            const int available = serial_.GetNumberOfBytesAvailable();
            if (available > 0)
            {
                std::string chunk;
                serial_.Read(chunk, available, 1); // the bytes are already there, so this returns at once
                rx_buffer_ += chunk;
                bytes_received_ += chunk.size();
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(logger, "Serial read failed: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }

        // 2. Split complete lines, keep the newest 'e' and 'b' line; a partial line stays in rx_buffer_
        bool got_e = false;
        long long ticks[2] = {0, 0};
        bool got_b = false;
        double battery_volts = 0.0, battery_ma = 0.0;
        size_t nl;
        while ((nl = rx_buffer_.find('\n')) != std::string::npos)
        {
            const std::string line = rx_buffer_.substr(0, nl);
            rx_buffer_.erase(0, nl + 1);
            last_line_ = line;

            long long l = 0, r = 0;
            if (std::sscanf(line.c_str(), "e %lld %lld", &l, &r) == 2)
            {
                ticks[0] = l;
                ticks[1] = r;
                got_e = true;
            }
            else
            {
                double v = 0.0, ma = 0.0;
                if (std::sscanf(line.c_str(), "b %lf %lf", &v, &ma) == 2 && std::isfinite(v) && std::isfinite(ma))
                {
                    battery_volts = v;
                    battery_ma = ma;
                    got_b = true;
                }
            }
            // anything else (ok ..., ready ..., boot text, garbage) is ignored
        }
        if (rx_buffer_.size() > 256)
        {
            rx_buffer_.clear(); // no newline for a long time: noise, start over
        }

        // 3. No new encoder data: keep the old values, warn once if it stays silent
        if (first_read_)
        {
            first_read_ = false;
            first_read_time_ = time;
            last_b_time_ = time;         // same clock as 'time' from here on, so the
            last_stale_pub_time_ = time; // differences below never mix clock types
        }

        // Battery first: it does not depend on the encoder data below
        if (got_b)
        {
            update_battery(time, battery_volts, battery_ma / 1000.0);
        }
        else if ((time - last_b_time_).seconds() > (have_battery_ ? BATTERY_TIMEOUT_S : 2.0))
        {
            if (!warned_battery_silent_)
            {
                if (have_battery_)
                    RCLCPP_WARN(logger, "No battery data for %.1f s (INA219 lost?)", BATTERY_TIMEOUT_S);
                else
                    RCLCPP_WARN(logger, "No 'b' line 2 s after activation: INA219 not found, or old firmware");
                warned_battery_silent_ = true;
            }
            publish_battery_absent(time);
        }

        if (!got_e)
        {
            if (!have_ticks_ && !warned_silent_ && (time - first_read_time_).seconds() > 2.0)
            {
                // Never got an 'e' line: tell apart "nothing arrives" from "data we cannot parse"
                RCLCPP_WARN(logger, "No 'e' line 2 s after activation: %zu bytes received, last line '%s'",
                            bytes_received_, last_line_.c_str());
                warned_silent_ = true;
            }
            if (have_ticks_ && !warned_silent_ && (time - last_e_time_).seconds() > 0.5)
            {
                RCLCPP_WARN(logger, "No encoder data for 0.5 s, is the ESP32 running?");
                warned_silent_ = true;
            }
            return hardware_interface::return_type::OK;
        }
        warned_silent_ = false;

        // 4. The first line after activation defines position zero
        if (!have_ticks_)
        {
            tick_offset_[0] = ticks[0];
            tick_offset_[1] = ticks[1];
            last_e_position_[0] = 0.0;
            last_e_position_[1] = 0.0;
            last_e_time_ = time;
            have_ticks_ = true;
            return hardware_interface::return_type::OK;
        }

        // 5. Ticks -> wheel angle (rad); speed from the change since the previous 'e' line
        const double dt = (time - last_e_time_).seconds();
        for (size_t i = 0; i < 2; i++)
        {
            const double pos = static_cast<double>(ticks[i] - tick_offset_[i]) / counts_per_rev_ * 2.0 * M_PI;
            state_position_[i] = pos;
            if (dt > 0.0)
            {
                state_velocity_[i] = (pos - last_e_position_[i]) / dt;
            }
            last_e_position_[i] = pos;
        }
        last_e_time_ = time;

        return hardware_interface::return_type::OK;
    }

    // One 'b' line: volts at the battery, amps drawn (+ = discharging)
    void CarettaSystem::update_battery(const rclcpp::Time &time, double volts, double amps)
    {
        auto logger = rclcpp::get_logger("CarettaSystem");
        const double gap = have_battery_ ? (time - last_b_time_).seconds() : 0.0;
        const double dt = std::min(gap, MAX_INTEGRATION_DT_S);
        if (gap > SOC_RESET_GAP_S)
        {
            soc_valid_ = false; // gone long enough for a battery swap: start again from the voltage
        }
        last_b_time_ = time;
        have_battery_ = true;
        if (warned_battery_silent_)
        {
            RCLCPP_INFO(logger, "Battery data back");
            warned_battery_silent_ = false;
        }

        const double cells = static_cast<double>(battery_cells_);
        const bool present = volts >= BATTERY_ABSENT_CELL_V * cells;
        // what the voltage would be without the load, from the sag across the pack resistance
        const double rest_cell_v = (volts + std::max(amps, 0.0) * PACK_RESISTANCE_OHM) / cells;

        if (!present)
        {
            soc_valid_ = false; // start again from the voltage of the next battery
            rest_s_ = 0.0;
        }
        else if (!soc_valid_)
        {
            charge_ah_ = lipo_soc(rest_cell_v) * battery_capacity_ah_;
            soc_valid_ = true;
            rest_s_ = 0.0;
        }
        else
        {
            // Coulomb counting; while the current stays low the resting voltage is a good measure
            // too, so the count is pulled towards it slowly and its drift does not build up
            charge_ah_ -= amps * dt / 3600.0;
            rest_s_ = amps < REST_CURRENT_A ? rest_s_ + dt : 0.0;
            if (rest_s_ >= REST_SETTLE_S)
            {
                const double target = lipo_soc(rest_cell_v) * battery_capacity_ah_;
                charge_ah_ += (target - charge_ah_) * std::min(1.0, dt / REST_PULL_TAU_S);
            }
            charge_ah_ = std::clamp(charge_ah_, 0.0, battery_capacity_ah_);
        }

        if (present && !warned_battery_low_ && rest_cell_v < LOW_CELL_V)
        {
            RCLCPP_WARN(logger, "Battery low: %.2f V (%.2f V per cell), charge it", volts, volts / cells);
            warned_battery_low_ = true;
        }
        else if (warned_battery_low_ && rest_cell_v > LOW_CELL_CLEAR_V)
        {
            warned_battery_low_ = false;
        }

        if (!battery_pub_->trylock())
        {
            return; // the previous message is still going out; the next line comes in 100 ms
        }
        using sensor_msgs::msg::BatteryState;
        auto &msg = battery_pub_->msg_;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        msg.header.stamp = time;
        msg.header.frame_id = battery_frame_id_;
        msg.voltage = static_cast<float>(volts);
        msg.temperature = nan;
        msg.current = static_cast<float>(-amps); // BatteryState: negative while discharging
        msg.charge = present && soc_valid_ ? static_cast<float>(charge_ah_) : nan;
        msg.capacity = static_cast<float>(battery_capacity_ah_);
        msg.design_capacity = static_cast<float>(battery_capacity_ah_);
        msg.percentage = present && soc_valid_ ? static_cast<float>(charge_ah_ / battery_capacity_ah_) : nan;
        if (amps > 0.02)
            msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
        else if (amps < -0.02)
            msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_CHARGING;
        else
            msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
        if (!present)
            msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
        else if (volts / cells > 4.25)
            msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_OVERVOLTAGE;
        else if (rest_cell_v < 3.0)
            msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_DEAD;
        else
            msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_GOOD;
        msg.power_supply_technology = BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
        msg.present = present;
        // only the pack voltage is measured, not the single cells
        msg.cell_voltage.assign(battery_cells_, nan);
        msg.cell_temperature.assign(battery_cells_, nan);
        msg.location = "";
        msg.serial_number = "";
        battery_pub_->unlockAndPublish();
    }

    // No battery data (INA219 missing or lost): say so once a second instead of going quiet
    void CarettaSystem::publish_battery_absent(const rclcpp::Time &time)
    {
        if ((time - last_stale_pub_time_).seconds() < 1.0 || !battery_pub_->trylock())
        {
            return;
        }
        last_stale_pub_time_ = time;
        using sensor_msgs::msg::BatteryState;
        auto &msg = battery_pub_->msg_;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        msg = BatteryState();
        msg.header.stamp = time;
        msg.header.frame_id = battery_frame_id_;
        msg.voltage = nan;
        msg.temperature = nan;
        msg.current = nan;
        msg.charge = nan;
        msg.capacity = static_cast<float>(battery_capacity_ah_);
        msg.design_capacity = static_cast<float>(battery_capacity_ah_);
        msg.percentage = nan;
        msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
        msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
        msg.power_supply_technology = BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
        msg.present = false;
        battery_pub_->unlockAndPublish();
    }

    hardware_interface::return_type CarettaSystem::write(const rclcpp::Time & /*time*/,
                                                         const rclcpp::Duration & /*period*/)
    {
        // Send both wheel speeds (rad/s) every cycle; this also keeps the firmware timeout from firing
        double left = cmd_velocity_[0];
        double right = cmd_velocity_[1];
        if (!std::isfinite(left) || !std::isfinite(right))
        {
            left = 0.0; // a NaN must never reach the motors
            right = 0.0;
        }

        char buf[48];
        std::snprintf(buf, sizeof(buf), "v %.3f %.3f\n", left, right);
        try
        {
            send_line(buf);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("CarettaSystem"), "Serial write failed: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

} // namespace caretta_hardware

PLUGINLIB_EXPORT_CLASS(caretta_hardware::CarettaSystem, hardware_interface::SystemInterface)