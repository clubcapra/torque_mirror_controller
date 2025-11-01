#include <memory>
#include <vector>
#include <chrono>
#include <mutex>
#include <type_traits>
#include <numeric>

#include "controller_interface/chainable_controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "std_msgs/msg/float64.hpp"

#include "torque_mirror_controller/torque_mirror_controller_parameters.hpp"

namespace torque_mirror_controller {

using CallbackReturn = controller_interface::CallbackReturn;
using MapOfReferencesToCommandInterfaces = std::unordered_map<
  std::string, std::reference_wrapper<hardware_interface::LoanedCommandInterface>>;

class TorqueMirrorControllerInterface : public controller_interface::ChainableControllerInterface {
public:
    TorqueMirrorControllerInterface();

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
    controller_interface::return_type update_reference_from_subscribers() override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    MapOfReferencesToCommandInterfaces command_interfaces_map_ = {};
    // Parameters
    std::shared_ptr<ParamListener> param_listener_;
    Params params_;

    // Parameter values
    std::string name_ = {};
    std::string main_joint_ = {};
    std::vector<std::string> mirrored_joints_ = {};
    std::vector<bool> mirrored_inverted_ = {};

    // Joint values
    double main_position_feedback_ = 0.0;
    double main_set_velocity_ = 0.0;
    double main_torque_feedback_ = 0.0;
    double average_velocity = 0.0;
    std::vector<double> mirrored_velocity_feedbacks_ = {};
    std::vector<double> mirrored_torque_feedbacks_ = {};

    // indices into the provided state/command interface vectors
    int idx_main_state_effort_ = -1;
    int idx_main_state_velocity_ = -1;
    int idx_main_cmd_velocity_ = -1;
    std::vector<int> idx_mirrored_cmd_effort_ = {};
    std::vector<int> idx_mirrored_state_effort_ = {};
    std::vector<int> idx_mirrored_state_velocity_ = {};

    // small history to compute acceleration (finite difference)
    double last_avg_velocity_ = 0.0;
    rclcpp::Time last_time_;
};

TorqueMirrorControllerInterface::TorqueMirrorControllerInterface() {}

controller_interface::CallbackReturn TorqueMirrorControllerInterface::on_init()
{
    try {
        param_listener_ = std::make_shared<ParamListener>(get_node());
        params_ = param_listener_->get_params();

        reference_interfaces_.resize(1, 0.0);

        return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
        RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception thrown during init stage with message: " << e.what() << std::endl);
        return CallbackReturn::ERROR;
    }
}

controller_interface::CallbackReturn TorqueMirrorControllerInterface::on_configure(const rclcpp_lifecycle::State &previous_state)
{
    try {
        name_ = params_.name;

        main_joint_ = params_.velocity_joint;
        for (auto joint_name : params_.torque_mirrored_joints) {
            mirrored_joints_.emplace_back(joint_name);
            mirrored_inverted_.emplace_back(
                std::find(params_.mirrored_inverted_joints.cbegin(), params_.mirrored_inverted_joints.cend(), joint_name) != 
                params_.mirrored_inverted_joints.cend()
            );
        }

        // Allocate joint values
        mirrored_velocity_feedbacks_.assign(mirrored_joints_.size(), 0.0);
        mirrored_torque_feedbacks_.assign(mirrored_joints_.size(), 0.0);
        idx_mirrored_cmd_effort_.assign(mirrored_joints_.size(), -1);
        idx_mirrored_state_effort_.assign(mirrored_joints_.size(), -1);
        idx_mirrored_state_velocity_.assign(mirrored_joints_.size(), -1);

        last_time_ = get_node()->now();

        return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
        RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception thrown during configure stage with message: " << e.what());
        return CallbackReturn::ERROR;
    }
}

controller_interface::CallbackReturn TorqueMirrorControllerInterface::on_activate(const rclcpp_lifecycle::State &previous_state)
{
    // nothing special for now
    last_time_ = get_node()->now();
    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TorqueMirrorControllerInterface::on_deactivate(const rclcpp_lifecycle::State &previous_state)
{
    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TorqueMirrorControllerInterface::on_cleanup(const rclcpp_lifecycle::State &previous_state)
{
    // clear indices and data
    idx_main_state_effort_ = -1;
    idx_main_state_velocity_ = -1;
    idx_main_cmd_velocity_ = -1;
    idx_mirrored_cmd_effort_.clear();
    idx_mirrored_state_effort_.clear();
    idx_mirrored_state_velocity_.clear();
    mirrored_velocity_feedbacks_.clear();
    mirrored_torque_feedbacks_.clear();
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration TorqueMirrorControllerInterface::command_interface_configuration() const
{
    // Request the velocity command for main joint and effort commands for mirrored joints
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    config.names.push_back(main_joint_ + "/velocity");
    for (const auto & j : mirrored_joints_) {
        config.names.push_back(j + "/effort");
    }

    return config;
}

controller_interface::InterfaceConfiguration TorqueMirrorControllerInterface::state_interface_configuration() const
{
    // Request the effort and velocity states for the main joint and mirrored joints
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    // main joint states
    config.names.push_back(main_joint_ + "/effort");
    config.names.push_back(main_joint_ + "/velocity");
    config.names.push_back(main_joint_ + "/position");

    // mirrored joints states
    for (const auto & j : mirrored_joints_) {
        config.names.push_back(j + "/effort");
        config.names.push_back(j + "/velocity");
    }

    return config;
}

controller_interface::return_type TorqueMirrorControllerInterface::update_reference_from_subscribers()
{
    // Chainable controllers receive input through reference_interfaces_. If an upstream controller
    // provided a velocity command for the main joint, it will appear in reference_interfaces_.
    // We assume that the upstream provides a single interface: main_joint/velocity

    if (!reference_interfaces_.empty()) {
        // take the first input as the velocity for main joint
        main_set_velocity_ = reference_interfaces_[0];
    }

    return controller_interface::return_type::OK;
}

std::vector<hardware_interface::CommandInterface> TorqueMirrorControllerInterface::on_export_reference_interfaces()
{
    // Export position, velocity and effort state under the controller name_
    state_interfaces_.emplace_back(
        hardware_interface::StateInterface(name_ + "/position", "position", &main_position_feedback_));
    state_interfaces_.emplace_back(
        hardware_interface::StateInterface(name_ + "/velocity", "velocity", &average_velocity));


    std::vector<hardware_interface::CommandInterface> exported;
    exported.emplace_back(hardware_interface::CommandInterface(
        name_ + "/velocity", "velocity", &reference_interfaces_[0]));  // <-- bind to the same storage
    return exported;
}

controller_interface::return_type TorqueMirrorControllerInterface::update_and_write_commands(const rclcpp::Time &time, const rclcpp::Duration &period)
{
    // The ordering of state_interfaces_ matches what was requested in state_interface_configuration()
    // [ main/effort, main/velocity, m1/effort, m1/velocity, m2/effort, m2/velocity, ... ]

    // sanity checks
    const size_t expected_states = 2 + mirrored_joints_.size() * 2;
    if (state_interfaces_.size() < expected_states) {
        RCLCPP_ERROR(get_node()->get_logger(), "State interfaces size (%zu) smaller than expected (%zu)", state_interfaces_.size(), expected_states);
        return controller_interface::return_type::ERROR;
    }

    // read main joint feedbacks
    main_torque_feedback_ = state_interfaces_[0].get_value();
    double main_velocity_feedback = state_interfaces_[1].get_value();
    main_position_feedback_ = state_interfaces_[2].get_value();

    // read mirrored joints feedbacks
    for (size_t i = 0; i < mirrored_joints_.size(); ++i) {
        // effort index: 2 + i*2
        size_t idx_eff = 2 + i * 2;
        size_t idx_vel = idx_eff + 1;
        if (idx_vel < state_interfaces_.size()) {
            mirrored_velocity_feedbacks_[i] = state_interfaces_[idx_vel].get_value();
        }
    }

    // compute averages across main + mirrored
    double sum_velocity = main_velocity_feedback;
    size_t count = 1;
    for (size_t i = 0; i < mirrored_joints_.size(); ++i) {
        sum_velocity += mirrored_velocity_feedbacks_[i];
        ++count;
    }
    average_velocity = sum_velocity / static_cast<double>(count);

    // Now write commands:
    // - set commanded velocity for the main joint from main_set_velocity_
    // - set effort commands for mirrored joints to mirror the main torque feedback

    // command_interfaces_ ordering corresponds to command_interface_configuration():
    // [ main/velocity, mirrored1/effort, mirrored2/effort, ... ]
    if (command_interfaces_.size() < 1 + mirrored_joints_.size()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Command interfaces size (%zu) smaller than expected (%zu)", command_interfaces_.size(), 1 + mirrored_joints_.size());
        return controller_interface::return_type::ERROR;
    }

    // main velocity command
    command_interfaces_[0].set_value(main_set_velocity_);

    // mirrored efforts: mirror main_torque_feedback_ (apply inversion if requested)
    for (size_t i = 0; i < mirrored_joints_.size(); ++i) {
        double cmd = mirrored_inverted_[i] ? -main_torque_feedback_ : main_torque_feedback_;
        command_interfaces_[1 + i].set_value(cmd);
    }

    return controller_interface::return_type::OK;
}

} // namespace torque_mirror_controller

PLUGINLIB_EXPORT_CLASS(torque_mirror_controller::TorqueMirrorControllerInterface, controller_interface::ChainableControllerInterface)
