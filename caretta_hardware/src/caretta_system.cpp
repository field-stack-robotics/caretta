#include "caretta_hardware/caretta_system.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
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

        RCLCPP_INFO(logger, "port %s, %d baud, %.1f counts/rev", port_.c_str(), baud_rate_, counts_per_rev_);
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

        // 2. Split complete lines, keep the newest 'e' line; a partial line stays in rx_buffer_
        bool got_e = false;
        long long ticks[2] = {0, 0};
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