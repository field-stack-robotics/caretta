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
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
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

        // Battery: the INA219 on the ESP32 sends 'b <volts> <mA>' at 10 Hz; published as
        // sensor_msgs/BatteryState from its own small node (Humble hardware components have none)
        std::string battery_topic_{"battery_state"};
        std::string battery_frame_id_;
        double battery_capacity_ah_{2.2};
        int battery_cells_{3};
        rclcpp::Node::SharedPtr battery_node_;   // declared before the publisher: destroyed after it
        std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::BatteryState>> battery_pub_;
        bool have_battery_{false};               // got a 'b' line since activation?
        rclcpp::Time last_b_time_;               // time of the newest 'b' line
        rclcpp::Time last_stale_pub_time_;       // "not present" messages go out at 1 Hz
        bool warned_battery_silent_{false};
        bool warned_battery_low_{false};
        // State of charge: coulomb counting, started from the resting voltage and pulled back to
        // it while the robot draws little current
        bool soc_valid_{false};
        double charge_ah_{0.0};
        double rest_s_{0.0};                     // how long the current has stayed low

        void set_raw_mode();                       // open port -> raw terminal modes, throws on error
        void send_line(const std::string &line); // write one command line to the ESP32
        void update_battery(const rclcpp::Time &time, double volts, double amps);
        void publish_battery_absent(const rclcpp::Time &time);
    };
} // namespace caretta_hardware

#endif // CARETTA_HARDWARE__CARETTA_SYSTEM_HPP_
