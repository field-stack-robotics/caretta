#ifndef CARETTA_HARDWARE__CARETTA_SYSTEM_HPP_
#define CARETTA_HARDWARE__CARETTA_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>
#include <libserial/SerialPort.h>
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
    namespace caretta_hardware
{
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
    class CarettaSystem : public hardware_interface::SystemInterface
    {
    public:
        RCLCPP_SHARED_PTR_DEFINITIONS(CarettaSystem)
        CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
        std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
        std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
        CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
        hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    private:
        // Parameters from the URDF
        std::string port_;
        int baud_rate_{115200};
        double counts_per_rev_{0.0};

        // Serial link to the ESP32
        LibSerial::SerialPort serial_;
        std::string rx_buffer_; // keeps a partial line until its '\n' arrives

        // One entry per joint, index 0 = left, 1 = right (firmware order)
        std::vector<double> cmd_velocity_;   // rad/s, written by diff_drive_controller
        std::vector<double> state_position_; // rad
        std::vector<double> state_velocity_; // rad/s

        // Encoder bookkeeping for read()
        bool have_ticks_{false};             // got the first 'e' line since activation?
        long long tick_offset_[2]{0, 0};     // ticks at that first line = position zero
        double last_e_position_[2]{0.0, 0.0}; // position at the previous 'e' line, for the speed
        rclcpp::Time last_e_time_;           // time of the previous 'e' line
        bool warned_silent_{false};          // logged "no encoder data" already?

        // Diagnostics until the first 'e' line arrives
        bool first_read_{true};
        rclcpp::Time first_read_time_;
        size_t bytes_received_{0};
        std::string last_line_;               // last complete line, shown in the warning

        void set_raw_mode();                       // open port -> raw terminal modes, throws on error
        void send_line(const std::string &line); // write one command line to the ESP32
    };
} // namespace caretta_hardware

#endif // CARETTA_HARDWARE__CARETTA_SYSTEM_HPP_
