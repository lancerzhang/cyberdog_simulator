// Copyright (c) 2023-2023 Beijing Xiaomi Mobile Software Co., Ltd. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <functional>
#include <memory>
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <netinet/in.h>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <gazebo/sensors/sensors.hh>
#include <lcm/lcm-cpp.hpp>

#include "legged_simparam.hpp"
#include "actuator.hpp"
#include "lcmhandler.hpp"

#include <cyberdog_msg/msg/apply_force.hpp>
#include <cyberdog_msg/msg/yaml_param.hpp>

namespace gazebo
{

  struct _contact_force //Holds contact force data from foot contact sensors 
  {
    Eigen::Vector3d force; 
    std::string parent_name;
  };

  struct _apply_force //Holds apply force command from apply_force message
  {
    std::string name; 
    double time; 
    ignition::math::Vector3d force; 
    ignition::math::Vector3d rel_pos;
  };

  class LeggedPlugin : public ModelPlugin
  {
  public:
    /**
     * @brief Called once when gazebo start up.
     *        For more detail, visit https://classic.gazebosim.org/tutorials?tut=plugins_model&cat=write_plugin
     * 
     * @param _parent A model is a collections of links, joints, and plugins
     * @param _sdf A pointer to the SDF element for the plugin in the world file
     */
    void Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf);

  
    /**
     * @brief Called by the world update start event
     * 
     */
    void OnUpdate();

    Eigen::Vector3d forceToBody(_contact_force &_contact_force, physics::ModelPtr _model);

  private:
    /**
     * @brief update joint states from gazebo
     * 
     */
    void GetJointStates();

    /**
     * @brief send sharedmemory data to control program
     * 
     */
    void SendSMData();
    
    /**
     * @brief Set the joint command of robot in gazebo
     * 
     */
    void SetJointCom();

    void V11TorqueHandler(const cyberdog_msg::msg::YamlParam::SharedPtr msg);
    void ApplyV11Torque(
        const std::array<double, 12> &torque, uint16_t flags,
        int64_t episode, double max_delta_rad);
    void ExperienceResetHandler(const cyberdog_msg::msg::YamlParam::SharedPtr msg);
    void PollExperienceResetSocket();
    void UpdateExperienceBaseline();
    bool UpdateExperienceReset();

    /**
     * @brief Handle gamepad command lcm messages 
     * 
     * @param rbuf the lcm buffer to receive message
     * @param chan the channel to subscribe the lcm message
     * @param msg the gamepad command message
     */

    void HandleCommand(const lcm::ReceiveBuffer *rbuf, const std::string &chan, const gamepad_lcmt *msg);

    /**
     * @brief Get the Contact Force from foot contact sensor
     * 
     */
    void GetContactForce4();

    /**
     * @brief Handle ApplyForce topic message 
     * 
     * @param msg ApplyForce topic message
     */
    void ForceHandler(const cyberdog_msg::msg::ApplyForce::SharedPtr msg);

    /**
     * @brief Apply force to the links of robot with the command from ApplyForce topic message 
     * 
     */
    void ApplyForce();
    
    // Pointer to the model
    physics::ModelPtr model_;

    // Pointer to the update event connection
    event::ConnectionPtr update_connection_;

    // gazebo sensors
    gazebo::sensors::Sensor_V sensors_;

    // gazebo sensors attached to the current robot
    gazebo::sensors::Sensor_V sensors_attached_to_robot_;

    // imu sensor
    gazebo::sensors::ImuSensorPtr imu_sensor_;

    // contact sensor
    gazebo::sensors::ContactSensorPtr contact_sensor_fl_;
    gazebo::sensors::ContactSensorPtr contact_sensor_fr_;
    gazebo::sensors::ContactSensorPtr contact_sensor_hl_;
    gazebo::sensors::ContactSensorPtr contact_sensor_hr_;

    // Gazebo joint names vector
    std::vector<std::string> joint_names_;

    // Gazebo joint map
    std::map<std::string, gazebo::physics::JointPtr> joint_map_;

    // ApplyForce topic subscription
    std::shared_ptr<GazeboNode> force_node_;
    rclcpp::Subscription<cyberdog_msg::msg::ApplyForce>::SharedPtr for_sub_;    
    rclcpp::Subscription<cyberdog_msg::msg::YamlParam>::SharedPtr v11_torque_sub_;
    rclcpp::Subscription<cyberdog_msg::msg::YamlParam>::SharedPtr
        experience_reset_sub_;
    rclcpp::Publisher<cyberdog_msg::msg::YamlParam>::SharedPtr
        v13_teacher_command_pub_;
    rclcpp::Publisher<cyberdog_msg::msg::YamlParam>::SharedPtr
        v13_foot_force_pub_;
    rclcpp::Publisher<cyberdog_msg::msg::YamlParam>::SharedPtr
        v13_torque_safety_pub_;
    rclcpp::Publisher<cyberdog_msg::msg::YamlParam>::SharedPtr
        experience_reset_complete_pub_;
    std::array<double, 12> v11_torque_{};
    uint16_t v11_torque_mask_{};
    bool v11_torque_residual_{};
    bool v11_torque_damping_{};
    std::chrono::steady_clock::time_point v11_torque_seen_{};
    uint32_t v13_teacher_command_counter_{};
    std::array<double, 12> v13_action_start_q_{};
    std::array<double, 12> v13_safety_torque_{};
    uint16_t v13_recovery_mask_{};
    uint16_t v13_recovery_source_mask_{};
    int64_t v13_episode_id_{};
    int64_t v13_recovery_episode_id_{};
    int64_t v13_blocked_episode_id_{};
    double v13_max_delta_rad_{};
    uint32_t v13_settled_steps_{};
    std::array<uint32_t, 12> v13_positive_power_steps_{};
    uint32_t v13_safety_sequence_{};
    std::mutex v13_torque_mutex_;
    std::mutex experience_reset_mutex_;
    int64_t experience_reset_requested_generation_{};
    int64_t experience_reset_active_generation_{};
    int64_t experience_reset_requested_charge_successes_{};
    int64_t experience_reset_active_charge_successes_{};
    double experience_reset_stable_since_{};
    bool experience_reset_pose_applied_{};
    bool experience_baseline_ready_{};
    double experience_baseline_stable_since_{};
    int experience_reset_socket_{-1};
    sockaddr_in experience_reset_peer_{};
    socklen_t experience_reset_peer_length_{sizeof(experience_reset_peer_)};
    ignition::math::Pose3d experience_initial_model_pose_;
    ignition::math::Pose3d experience_initial_ball_pose_;
    std::vector<double> experience_initial_joint_positions_;
    static constexpr int v13_torque_safety_schema_ = 2;
    _apply_force apply_force_;

    // Shared memory message
    SimulatorToRobotMessage simToRobot;

    // Lcm message of simulator state 
    simulator_lcmt lcm_sim_handler_;

    SimParam*     simparam_     =   nullptr;
    LCMHandler*   lcmhandler_   =   nullptr;
    NodeExc*      node_executor_ =   nullptr;
    
    std::vector<double> q_;
    std::vector<double> dq_;
    std::vector<double> tau_;
    std::vector<double> contact_;
    std::vector<double> q_ctrl_;
    std::vector<double> dq_ctrl_;
    std::vector<double> tau_ctrl_;
    Actuator motor_;

    int foot_counter_;
    int frequency_counter_;

    Eigen::Quaterniond q_body_;
    uint kleg_map[4] = {1, 0, 3, 2};
    
    bool use_currentloop_response_;
    bool use_TNcurve_motormodel_;
    bool use_torque_response_;
    bool use_force_contact_sensor_;
  };
}
