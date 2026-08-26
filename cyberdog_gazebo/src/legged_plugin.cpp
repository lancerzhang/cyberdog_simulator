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

#include "legged_plugin.hpp"

namespace gazebo
{

  // Register this plugin with the simulator
  GZ_REGISTER_MODEL_PLUGIN(LeggedPlugin)

  _contact_force GetContactForce(const msgs::Contacts &contacts)
  { 
    Eigen::Vector3d force;
    std::string parent_name;
    unsigned int count_ = contacts.contact_size();
    for (unsigned int i = 0; i < count_; ++i) {

      if (contacts.contact(i).position_size() != 1) {

        std::cerr << "Contact count isn't correct!!!!" << std::endl;
      }

      for (int j = 0; j < contacts.contact(i).position_size(); ++j) {
        force[0] += contacts.contact(i).wrench(0).body_1_wrench().force().x(); // Notice: the force is in local coordinate, not in world or base coordnate.
        force[1] += contacts.contact(i).wrench(0).body_1_wrench().force().y();
        force[2] += contacts.contact(i).wrench(0).body_1_wrench().force().z();
      }
            
    }
    
    if (count_ != 0) {
      
      force[0] = force[0] / double(count_);
      force[1] = force[1] / double(count_);
      force[2] = force[2] / double(count_);

      
      
      parent_name = contacts.contact(0).wrench(0).body_1_name();
      int index = parent_name.find("::");
      parent_name = parent_name.substr(index+2,parent_name.length());
      index = parent_name.find("::");
      parent_name = parent_name.substr(0,index);  
    }
    else {
      force[0] = 0;
      force[1] = 0;
      force[2] = 0;
      parent_name = "";
    }
     
    return {force, parent_name};
  }

  void LeggedPlugin::Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf)
  {
    std::cout << "**************Enter plugin**************" << std::endl;
    // Store the pointer to the model
    model_ = _parent;
    
    std::cout<<model_->GetName()<<" is import"<<std::endl;

    // Initialize node executor the recieve topic messages 
    node_executor_ = new NodeExc();

    force_node_ = std::make_shared<GazeboNode>("force_node");
    for_sub_ = force_node_->create_subscription<cyberdog_msg::msg::ApplyForce>("apply_force", 10, std::bind(&LeggedPlugin::ForceHandler,this,std::placeholders::_1));
    v11_torque_sub_ = force_node_->create_subscription<cyberdog_msg::msg::YamlParam>(
        "v11_joint_torque", 10,
        std::bind(&LeggedPlugin::V11TorqueHandler, this, std::placeholders::_1));
    experience_reset_sub_ =
        force_node_->create_subscription<cyberdog_msg::msg::YamlParam>(
            "experience_reset_request", rclcpp::QoS(1).reliable(),
            std::bind(
                &LeggedPlugin::ExperienceResetHandler, this,
                std::placeholders::_1));
    v13_teacher_command_pub_ =
        force_node_->create_publisher<cyberdog_msg::msg::YamlParam>(
            "v13_teacher_joint_command",
            rclcpp::QoS(1).reliable());
    v13_foot_force_pub_ =
        force_node_->create_publisher<cyberdog_msg::msg::YamlParam>(
            "v13_physical_foot_force",
            rclcpp::QoS(1).reliable());
    v13_torque_safety_pub_ =
        force_node_->create_publisher<cyberdog_msg::msg::YamlParam>(
            "v13_torque_safety",
            rclcpp::QoS(10).reliable());
    experience_reset_complete_pub_ =
        force_node_->create_publisher<cyberdog_msg::msg::YamlParam>(
            "experience_reset_complete",
            rclcpp::QoS(1).reliable());
    node_executor_->AddNode(force_node_);

    // Initialize the sender and recieve of simulator parameters
    simparam_ = new SimParam(model_->GetName(),node_executor_);

    // Listen to the update event. This event is broadcast every
    // simulation iteration.
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&LeggedPlugin::OnUpdate, this));

    // get the list of sensors
    sensors_ = gazebo::sensors::SensorManager::Instance()->GetSensors();

    // if multiple robot are simulated we need to get only the sensors attached to our robot
    for (unsigned int i = 0; i < sensors_.size(); ++i){
      if (sensors_[i]->ScopedName().find("::" + model_->GetName() + "::") != std::string::npos)
      {
        sensors_attached_to_robot_.push_back(sensors_[i]);
        std::cout << sensors_attached_to_robot_.back()->ScopedName() << std::endl;
      }
    }

    for (unsigned int i = 0; i < sensors_attached_to_robot_.size(); ++i) {
      if (sensors_attached_to_robot_[i]->Type().compare("imu") == 0) {
        imu_sensor_ = std::static_pointer_cast<gazebo::sensors::ImuSensor>(sensors_attached_to_robot_[i]);
        std::cout << "IMU found: " << imu_sensor_->Name() << std::endl;
      }
      if (sensors_attached_to_robot_[i]->Name().compare("FL_foot_contact") == 0) {
        contact_sensor_fl_ = std::static_pointer_cast<gazebo::sensors::ContactSensor>(sensors_attached_to_robot_[i]);
        std::cout << "Contact sensor found: " << contact_sensor_fl_->Name() << std::endl;
      }
      if (sensors_attached_to_robot_[i]->Name().compare("FR_foot_contact") == 0) {
        contact_sensor_fr_ = std::static_pointer_cast<gazebo::sensors::ContactSensor>(sensors_attached_to_robot_[i]);
        std::cout << "Contact sensor found: " << contact_sensor_fr_->Name() << std::endl;
      }
      if (sensors_attached_to_robot_[i]->Name().compare("RL_foot_contact") == 0) {
        contact_sensor_hl_ = std::static_pointer_cast<gazebo::sensors::ContactSensor>(sensors_attached_to_robot_[i]);
        std::cout << "Contact sensor found: " << contact_sensor_hl_->Name() << std::endl;
      }
      if (sensors_attached_to_robot_[i]->Name().compare("RR_foot_contact") == 0) {
        contact_sensor_hr_ = std::static_pointer_cast<gazebo::sensors::ContactSensor>(sensors_attached_to_robot_[i]);
        std::cout << "Contact sensor found: " << contact_sensor_hr_->Name() << std::endl;

      }
      contact_ = std::vector<double>(4, 1.0);
    }

    // iterate over Gazebo model Joint vector and store Joint pointers in a map
    const gazebo::physics::Joint_V &joints = model_->GetJoints();
    experience_initial_model_pose_ = model_->WorldPose();
    if (auto ball = model_->GetWorld()->ModelByName("charging_ball"))
      experience_initial_ball_pose_ = ball->WorldPose();
    for (unsigned int i = 0; i < joints.size(); i++) {
      std::string joint_name = joints[i]->GetName();
      joint_names_.push_back(joint_name);
      joint_map_[joint_name] = model_->GetJoint(joint_name);
      experience_initial_joint_positions_.push_back(
          joints[i]->Position(0));
      std::cout << "Joint # " << i << " - " << joint_name << std::endl;
    }

    q_.resize(joints.size());
    dq_.resize(joints.size());
    tau_.resize(joints.size());
    q_ctrl_.resize(joints.size());
    dq_ctrl_.resize(joints.size());
    tau_ctrl_.resize(joints.size());
    for (unsigned int i = 0; i < joint_names_.size(); i++){
      unsigned int index = 0;
      std::string n = joint_names_[i];
      q_[i] = joint_map_[n]->Position(index);
      dq_[i] = joint_map_[n]->GetVelocity(index);
      tau_[i] = joint_map_[n]->GetForce(index);
    }

        for (uint i = 0; i < 4; i++)
    {
      q_ctrl_[3*i] = q_[3*i];
      q_ctrl_[3*i+1] = -q_[3*i+1];
      q_ctrl_[3*i+2] = -q_[3*i+2];
      dq_ctrl_[3*i] = dq_[3*i];
      dq_ctrl_[3*i+1] = -dq_[3*i+1];
      dq_ctrl_[3*i+2] = -dq_[3*i+2];
      tau_ctrl_[3*i] = tau_[3*i];
      tau_ctrl_[3*i+1] = -tau_[3*i+1];
      tau_ctrl_[3*i+2] = -tau_[3*i+2];
    }

    // Enable currentloop response limit of the motors
    use_currentloop_response_ = true;
    // Enable TN curve limit of the motors
    use_TNcurve_motormodel_ = true;
    // Disable force contact sensors of the robot
    use_force_contact_sensor_ = true;

    simparam_->FirstRun();

    // Initialize LCMHandler
    lcmhandler_ = new LCMHandler();

    // Matching gazebo update frequency with control program frequency
    frequency_counter_=0; 

    // count leg for transfering contact forces to body coordnate
    foot_counter_ = 0;

  } // LeggedPlugin::Load

  // Called by the world update start event
  void LeggedPlugin::OnUpdate()
  {
    // Matching gazebo update frequency with control program frequency
    frequency_counter_++;

    GetJointStates();

    if (experience_reset_active_generation_) {
      UpdateExperienceReset();
      frequency_counter_ = 0;
      return;
    }

    if(frequency_counter_<2)
    {
      SetJointCom();
      return;
    }
    
    // Send data of robot state by sharedmemory to contorl program 
    SendSMData();

    // Get contact force from foot contact sensor
    if(use_force_contact_sensor_) {
      GetContactForce4();
    }
    
    // Send simulator states by lcm
    lcmhandler_->SendSimData(lcm_sim_handler_);

    // Receive ros topic
    node_executor_->ReceiveTopic();

    // A reset owns one complete physical update: no controller command or
    // external force can leak across its generation boundary.
    if (UpdateExperienceReset()) {
      frequency_counter_ = 0;
      return;
    }

    // Received and set joint command of robot from control program
    SetJointCom();

    // Apply force to the links of robot if command is received 
    ApplyForce();

    frequency_counter_=0; 

  }

  void LeggedPlugin::ExperienceResetHandler(
      const cyberdog_msg::msg::YamlParam::SharedPtr msg)
  {
    if (msg->name != "experience_reset_request") return;
    std::lock_guard<std::mutex> guard(experience_reset_mutex_);
    experience_reset_requested_generation_ = std::max<int64_t>(
        experience_reset_requested_generation_, msg->s64_value);
  }

  bool LeggedPlugin::UpdateExperienceReset()
  {
    int64_t requested = 0;
    {
      std::lock_guard<std::mutex> guard(experience_reset_mutex_);
      requested = experience_reset_requested_generation_;
    }
    if (!experience_reset_active_generation_ && requested <= 0) return false;
    if (!experience_reset_active_generation_) {
      experience_reset_active_generation_ = requested;
      experience_reset_pose_applied_ = false;
      experience_reset_stable_since_ = 0.0;
    }

    {
      std::lock_guard<std::mutex> guard(v13_torque_mutex_);
      v11_torque_.fill(0.0);
      v11_torque_mask_ = 0;
      v11_torque_residual_ = false;
      v11_torque_damping_ = false;
    }
    for (const auto &joint : model_->GetJoints())
      joint->SetForce(0, 0.0);

    if (!experience_reset_pose_applied_) {
      model_->SetWorldPose(experience_initial_model_pose_);
      model_->SetLinearVel(ignition::math::Vector3d::Zero);
      model_->SetAngularVel(ignition::math::Vector3d::Zero);
      for (size_t index = 0;
           index < joint_names_.size()
           && index < experience_initial_joint_positions_.size(); ++index) {
        joint_map_[joint_names_[index]]->SetPosition(
            0, experience_initial_joint_positions_[index], true);
        joint_map_[joint_names_[index]]->SetVelocity(0, 0.0);
      }
      for (const auto &link : model_->GetLinks()) {
        link->SetLinearVel(ignition::math::Vector3d::Zero);
        link->SetAngularVel(ignition::math::Vector3d::Zero);
      }
      if (auto ball = model_->GetWorld()->ModelByName("charging_ball")) {
        ball->SetWorldPose(experience_initial_ball_pose_);
        ball->SetLinearVel(ignition::math::Vector3d::Zero);
        ball->SetAngularVel(ignition::math::Vector3d::Zero);
      }
      experience_reset_pose_applied_ = true;
      return true;
    }

    GetJointStates();
    double maximum_speed = 0.0;
    for (const double value : dq_)
      maximum_speed = std::max(maximum_speed, std::abs(value));
    const double now = model_->GetWorld()->SimTime().Double();
    if (maximum_speed <= 0.05) {
      if (experience_reset_stable_since_ <= 0.0)
        experience_reset_stable_since_ = now;
    } else {
      experience_reset_stable_since_ = 0.0;
    }
    if (
        experience_reset_stable_since_ > 0.0
        && now - experience_reset_stable_since_ >= 0.5
    ) {
      cyberdog_msg::msg::YamlParam complete;
      complete.name = "experience_reset_complete";
      complete.kind = cyberdog_msg::msg::YamlParam::VEC_X_DOUBLE;
      complete.s64_value = experience_reset_active_generation_;
      experience_reset_complete_pub_->publish(complete);
      {
        std::lock_guard<std::mutex> guard(experience_reset_mutex_);
        if (
            experience_reset_requested_generation_
            == experience_reset_active_generation_
        ) experience_reset_requested_generation_ = 0;
      }
      experience_reset_active_generation_ = 0;
      experience_reset_pose_applied_ = false;
      experience_reset_stable_since_ = 0.0;
    }
    return true;
  }

  void LeggedPlugin::GetJointStates(){
    for (unsigned int i = 0; i < joint_names_.size(); i++)
    {
      unsigned int index = 0;
      std::string n = joint_names_[i];
      q_[i] = joint_map_[n]->Position(index);
      dq_[i] = joint_map_[n]->GetVelocity(index);
      tau_[i] = joint_map_[n]->GetForce(index);
      
    }

    for (uint i = 0; i < 4; i++)
    {
      q_ctrl_[3*i] = q_[3*i];
      q_ctrl_[3*i+1] = -q_[3*i+1];
      q_ctrl_[3*i+2] = -q_[3*i+2];
      dq_ctrl_[3*i] = dq_[3*i];
      dq_ctrl_[3*i+1] = -dq_[3*i+1];
      dq_ctrl_[3*i+2] = -dq_[3*i+2];
      tau_ctrl_[3*i] = tau_[3*i];
      tau_ctrl_[3*i+1] = -tau_[3*i+1];
      tau_ctrl_[3*i+2] = -tau_[3*i+2];
    }
  }

  void LeggedPlugin::SendSMData()
  {

    // Read IMU data
    simToRobot.vectorNav.quat[3] = imu_sensor_->Orientation().W();
    simToRobot.vectorNav.quat[0] = imu_sensor_->Orientation().X();
    simToRobot.vectorNav.quat[1] = imu_sensor_->Orientation().Y();
    simToRobot.vectorNav.quat[2] = imu_sensor_->Orientation().Z();

    simToRobot.vectorNav.quat.normalize();

    simToRobot.vectorNav.gyro.x() = imu_sensor_->AngularVelocity()[0];
    simToRobot.vectorNav.gyro.y() = imu_sensor_->AngularVelocity()[1];
    simToRobot.vectorNav.gyro.z() = imu_sensor_->AngularVelocity()[2];

    simToRobot.vectorNav.accelerometer.x() = imu_sensor_->LinearAcceleration()[0];
    simToRobot.vectorNav.accelerometer.y() = imu_sensor_->LinearAcceleration()[1];
    simToRobot.vectorNav.accelerometer.z() = imu_sensor_->LinearAcceleration()[2];
    
    /************to  controller by spiDate************/
    for (uint i = 0; i < 4; i++)
    {
      simToRobot.spiData.q_abad[kleg_map[i]] = q_ctrl_[3 * i + 0];
      simToRobot.spiData.q_hip[kleg_map[i]] = q_ctrl_[3 * i + 1];
      simToRobot.spiData.q_knee[kleg_map[i]] = q_ctrl_[3 * i + 2];
      simToRobot.spiData.qd_abad[kleg_map[i]] = dq_ctrl_[3 * i + 0];
      simToRobot.spiData.qd_hip[kleg_map[i]] = dq_ctrl_[3 * i + 1];
      simToRobot.spiData.qd_knee[kleg_map[i]] = dq_ctrl_[3 * i + 2];
      simToRobot.spiData.tau_abad[kleg_map[i]] = tau_ctrl_[3 * i + 0];
      simToRobot.spiData.tau_hip[kleg_map[i]] = tau_ctrl_[3 * i + 1];
      simToRobot.spiData.tau_knee[kleg_map[i]] = tau_ctrl_[3 * i + 2];
    }

    for (uint i = 0; i < 4; i++)
    {
      for (uint j = 0; j<3; j++)
      {
        lcm_sim_handler_.q[kleg_map[i]*3+j]=q_ctrl_[i*3+j];
        lcm_sim_handler_.qd[kleg_map[i]*3+j]=dq_ctrl_[i*3+j];
        lcm_sim_handler_.tau[kleg_map[i]*3+j]=tau_ctrl_[i*3+j];
      }
    }

    // Read body states
    ignition::math::Pose3d base_pose;
    ignition::math::Vector3d base_vel;
    ignition::math::Vector3d base_omega;

    for (auto &it : model_->GetLinks()) {
      if (it->GetName() == "base_link") {
        base_pose = it->WorldPose();
        base_vel = it->WorldLinearVel();
        base_omega = it->WorldAngularVel();
      }
    }
  
    simToRobot.cheaterState.position.x() = base_pose.Pos()[0];
    simToRobot.cheaterState.position.y() = base_pose.Pos()[1];
    simToRobot.cheaterState.position.z() = base_pose.Pos()[2];
    simToRobot.cheaterState.orientation[0] = base_pose.Rot().W();
    simToRobot.cheaterState.orientation[1] = base_pose.Rot().X();
    simToRobot.cheaterState.orientation[2] = base_pose.Rot().Y();
    simToRobot.cheaterState.orientation[3] = base_pose.Rot().Z();

    Eigen::Quaterniond q(base_pose.Rot().W(),
                        base_pose.Rot().X(),
                        base_pose.Rot().Y(),
                        base_pose.Rot().Z());

    q_body_.w()=base_pose.Rot().W();
    q_body_.x()=base_pose.Rot().X(),
    q_body_.y()=base_pose.Rot().Y(),
    q_body_.z()=base_pose.Rot().Z(),
              

    q_body_.normalize();


    lcm_sim_handler_.quat[0] = base_pose.Rot().W();
    lcm_sim_handler_.quat[1] = base_pose.Rot().X();
    lcm_sim_handler_.quat[2] = base_pose.Rot().Y();
    lcm_sim_handler_.quat[3] = base_pose.Rot().Z();

    
    Eigen::Vector3d eulerAngle=q_body_.matrix().eulerAngles(2,1,0);
    lcm_sim_handler_.rpy[0]=eulerAngle[2];
    lcm_sim_handler_.rpy[1]=eulerAngle[1];
    lcm_sim_handler_.rpy[2]=eulerAngle[0];    

    simToRobot.cheaterState.vBody.x() = base_vel[0];
    simToRobot.cheaterState.vBody.y() = base_vel[1];
    simToRobot.cheaterState.vBody.z() = base_vel[2];
    simToRobot.cheaterState.omegaBody.x() = base_omega[0];
    simToRobot.cheaterState.omegaBody.y() = base_omega[1];
    simToRobot.cheaterState.omegaBody.z() = base_omega[2];

    simToRobot.cheaterState.vBody = q.conjugate() * simToRobot.cheaterState.vBody;
    simToRobot.cheaterState.omegaBody = q.conjugate() * simToRobot.cheaterState.omegaBody;

    for (uint i = 0; i < 3; i++) {
      lcm_sim_handler_.p[i]= base_pose.Pos()[i];
      lcm_sim_handler_.v[i]= base_vel[i];
      lcm_sim_handler_.vb[i] = simToRobot.cheaterState.vBody[i];
      lcm_sim_handler_.omega[i] = base_omega[i];
      lcm_sim_handler_.omegab[i] = simToRobot.cheaterState.omegaBody[i];

    }
    
    // Read gamepad command if gamepad command is received by lcmhandler
    if(lcmhandler_->HasEvent()) {
      simToRobot.gamepadCommand = lcmhandler_->ReceiveGPC();
      simparam_->LcmHasEvent();
    }

    // Send data of robot state by sharedmemory to contorl program 
    simparam_->SendSMData(simToRobot);

  }

  void LeggedPlugin::SetJointCom()
  {
    // Receive joint command by sharedmemory from contorl program 
    SpiCommand cmd = simparam_->ReceiveSMData();
    std::array<double, 12> teacher_effort{};

    // Calculate motor torque by joint command 
    for (int i = 0; i < 4; i++) {
      unsigned int index = 0;
      double abad_effort = cmd.kp_abad[i] * (cmd.q_des_abad[i] - q_ctrl_[kleg_map[i]*3]) + cmd.kd_abad[i] * (cmd.qd_des_abad[i] - dq_ctrl_[kleg_map[i]*3]) + cmd.tau_abad_ff[i];
      double hip_effort = -(cmd.kp_hip[i] * (cmd.q_des_hip[i] - q_ctrl_[kleg_map[i]*3+1]) + cmd.kd_hip[i] * (cmd.qd_des_hip[i] - dq_ctrl_[kleg_map[i]*3+1]) + cmd.tau_hip_ff[i]);
      double knee_effort = -(cmd.kp_knee[i] * (cmd.q_des_knee[i] - q_ctrl_[kleg_map[i]*3+2]) + cmd.kd_knee[i] * (cmd.qd_des_knee[i] - dq_ctrl_[kleg_map[i]*3+2]) + cmd.tau_knee_ff[i]);
      teacher_effort[i * 3] = abad_effort;
      teacher_effort[i * 3 + 1] = -hip_effort;
      teacher_effort[i * 3 + 2] = -knee_effort;

      std::lock_guard<std::mutex> v13_guard(v13_torque_mutex_);
      const bool command_fresh =
          std::chrono::steady_clock::now() - v11_torque_seen_
              < std::chrono::milliseconds(50);
      const bool v13_safety_enabled = v11_torque_damping_;
      uint16_t active_mask = command_fresh ? v11_torque_mask_ : 0;
      // Low-gain viscous tone is sufficient at the 1 kHz final-force layer.
      // The former 1.75/3.5 gains repeatedly crossed zero on a prone contact
      // and kept the LCM joint speed oscillating at 2-5 rad/s for tens of
      // seconds after a soft stop.
      static constexpr std::array<double, 3> damping_gain = {0.4, 0.8, 0.8};
      static constexpr std::array<double, 12> joint_lower = {
          -.6807, -2.7926, .5235, -.6807, -2.7926, .5235,
          -.6807, -3.1417, .5235, -.6807, -3.1417, .5235};
      static constexpr std::array<double, 12> joint_upper = {
          .6807, 1.3265, 2.5308, .6807, 1.3265, 2.5308,
          .6807, .9775, 2.5308, .6807, .9775, 2.5308};
      static constexpr double torque_limit = 7.2;
      uint16_t soft_mask = 0;
      uint16_t hard_mask = 0;
      int hard_reason = 0;
      double worst_speed = 0.0;
      for (int logical = 0; logical < 12; ++logical) {
        const int leg = logical / 3;
        const int axis = logical % 3;
        const double q = q_ctrl_[kleg_map[leg] * 3 + axis];
        const double qd = dq_ctrl_[kleg_map[leg] * 3 + axis];
        worst_speed = std::max(worst_speed, std::abs(qd));
        const double safety = std::clamp(
            -damping_gain[axis] * qd, -torque_limit, torque_limit);
        v13_safety_torque_[logical] = v13_safety_enabled ? safety : 0.0;
        if (!v13_safety_enabled) continue;
        if (!std::isfinite(q) || !std::isfinite(qd)) {
          hard_mask |= uint16_t(1u << logical);
          hard_reason = 1;
        } else if (q < joint_lower[logical] - .02 || q > joint_upper[logical] + .02) {
          hard_mask |= uint16_t(1u << logical);
          hard_reason = 2;
        } else if (std::abs(qd) > 15.0) {
          hard_mask |= uint16_t(1u << logical);
          hard_reason = 3;
        }
        const double dissipative_power = safety * qd;
        if (dissipative_power > .01) ++v13_positive_power_steps_[logical];
        else v13_positive_power_steps_[logical] = 0;
        if (v13_positive_power_steps_[logical] >= 5) {
          hard_mask |= uint16_t(1u << logical);
          hard_reason = 4;
        }
        if (!v13_recovery_mask_) {
          const bool selected = (active_mask & (1u << logical)) != 0;
          if (std::abs(qd) >= (selected ? 6.0 : 3.0))
            soft_mask |= uint16_t(1u << logical);
          const double displacement = q - v13_action_start_q_[logical];
          // Unload before crossing the developmental displacement cap. Waiting
          // for the sampled position to cross it permits momentum overshoot.
          const double projected_displacement = displacement + qd * .02;
          if (selected && v13_max_delta_rad_ > 0.0
              && (std::abs(displacement) >= v13_max_delta_rad_
                  || std::abs(projected_displacement) >= v13_max_delta_rad_))
            soft_mask |= uint16_t(1u << logical);
        }
      }
      int event_code = 0;
      uint16_t event_mask = 0;
      int64_t event_episode = v13_episode_id_;
      if (i == 0 && hard_mask) {
        event_code = 3;
        event_mask = hard_mask;
        event_episode = v13_recovery_mask_
            ? v13_recovery_episode_id_ : v13_episode_id_;
        v13_blocked_episode_id_ = event_episode;
        v13_recovery_mask_ = 0x0fff;
        active_mask = 0;
      } else if (i == 0 && soft_mask) {
        event_code = 1;
        event_mask = soft_mask;
        v13_recovery_source_mask_ = active_mask;
        v13_recovery_mask_ = 0x0fff;
        v13_recovery_episode_id_ = v13_episode_id_;
        v13_blocked_episode_id_ = v13_episode_id_;
        v13_settled_steps_ = 0;
        active_mask = 0;
      } else if (i == 0 && v13_recovery_mask_) {
        active_mask = 0;
        if (worst_speed < .25) ++v13_settled_steps_;
        else v13_settled_steps_ = 0;
        if (v13_settled_steps_ >= 300) {
          event_code = 2;
          event_mask = v13_recovery_mask_;
          event_episode = v13_recovery_episode_id_;
          v13_recovery_mask_ = 0;
          v13_recovery_source_mask_ = 0;
          v13_settled_steps_ = 0;
        }
      }
      if (v13_recovery_mask_) active_mask = 0;
      const auto overlay_effort = [&](int logical) {
        const double exploration =
            (active_mask & (1u << logical)) ? v11_torque_[logical] : 0.0;
        return std::clamp(
            exploration + v13_safety_torque_[logical],
            -torque_limit, torque_limit);
      };
      bool v13_override = false;
      double v13_abad_overlay = 0.0, v13_hip_overlay = 0.0;
      double v13_knee_overlay = 0.0;
      if (v13_safety_enabled || active_mask) {
        v13_override = true;
        v13_abad_overlay = overlay_effort(i * 3);
        v13_hip_overlay = overlay_effort(i * 3 + 1);
        v13_knee_overlay = overlay_effort(i * 3 + 2);
      }
      const bool periodic_safety =
          i == 3 && ++v13_safety_sequence_ % 10 == 0;
      if (event_code || periodic_safety) {
        cyberdog_msg::msg::YamlParam safety;
        safety.name = "v13_torque_safety";
        safety.kind = cyberdog_msg::msg::YamlParam::VEC_X_DOUBLE;
        safety.s64_value = static_cast<int64_t>(v13_recovery_mask_)
            | (static_cast<int64_t>(event_code) << 12)
            | (static_cast<int64_t>(hard_reason) << 16)
            | (static_cast<int64_t>(event_mask) << 20);
        safety.is_user = event_episode;
        safety.double_value = worst_speed;
        for (int joint = 0; joint < 12; ++joint)
          safety.vecxd_value[joint] = v13_safety_torque_[joint];
        v13_torque_safety_pub_->publish(safety);
      }


      if(use_TNcurve_motormodel_){
          abad_effort = motor_.GetTorque(abad_effort, dq_[kleg_map[i]*3]);
          hip_effort = motor_.GetTorque(hip_effort, dq_[kleg_map[i]*3+1]);
          knee_effort = motor_.GetTorque(knee_effort, dq_[kleg_map[i]*3+2]);
        }
        
      if(use_currentloop_response_){
          abad_effort = motor_.CerrentLoopResponse(abad_effort,dq_[kleg_map[i]*3],kleg_map[i]*3);
          hip_effort = motor_.CerrentLoopResponse(hip_effort,dq_[kleg_map[i]*3+1],kleg_map[i]*3+1);
          knee_effort = motor_.CerrentLoopResponse(knee_effort,dq_[kleg_map[i]*3+2],kleg_map[i]*3+2);
       }

      // The safety overlay is deliberately the final operation before
      // SetForce: no controller or motor-response model may change its sign.
      if (v13_override) {
        if (v11_torque_residual_) {
          abad_effort += v13_abad_overlay;
          hip_effort -= v13_hip_overlay;
          knee_effort -= v13_knee_overlay;
        } else {
          abad_effort = v13_abad_overlay;
          hip_effort = -v13_hip_overlay;
          knee_effort = -v13_knee_overlay;
        }
      }
      joint_map_[joint_names_[kleg_map[i]*3]]->SetForce(index, abad_effort);
      joint_map_[joint_names_[kleg_map[i]*3+1]]->SetForce(index, hip_effort);
      joint_map_[joint_names_[kleg_map[i]*3+2]]->SetForce(index, knee_effort);    
    }
    if (++v13_teacher_command_counter_ % 25 == 0) {
      cyberdog_msg::msg::YamlParam message;
      message.name = "v13_teacher_joint_command";
      message.kind = cyberdog_msg::msg::YamlParam::VEC_X_DOUBLE;
      for (size_t joint = 0; joint < teacher_effort.size(); ++joint)
        message.vecxd_value[joint] = teacher_effort[joint];
      v13_teacher_command_pub_->publish(message);
      message.name = "v13_physical_foot_force";
      for (size_t axis = 0; axis < 12; ++axis)
        message.vecxd_value[axis] = lcm_sim_handler_.f_foot[axis];
      v13_foot_force_pub_->publish(message);
    }

  }

  void LeggedPlugin::V11TorqueHandler(const cyberdog_msg::msg::YamlParam::SharedPtr msg)
  {
    if (msg->name != "v11_joint_torque" || msg->kind != cyberdog_msg::msg::YamlParam::VEC_X_DOUBLE)
      return;
    std::lock_guard<std::mutex> guard(v13_torque_mutex_);
    for (size_t i = 0; i < v11_torque_.size(); ++i)
      v11_torque_[i] = msg->vecxd_value[i];
    const uint16_t flags = static_cast<uint16_t>(msg->s64_value);
    const uint16_t requested_mask = flags & 0x0fff;
    const int64_t requested_episode = msg->is_user;
    const bool new_episode = requested_episode != v13_episode_id_;
    if (new_episode && requested_mask) {
      for (int logical = 0; logical < 12; ++logical) {
        const int leg = logical / 3;
        v13_action_start_q_[logical] =
            q_ctrl_[kleg_map[leg] * 3 + logical % 3];
      }
    }
    v13_episode_id_ = requested_episode;
    v13_max_delta_rad_ = std::max(0.0, msg->double_value);
    v11_torque_mask_ =
        (v13_recovery_mask_ || requested_episode == v13_blocked_episode_id_)
        ? 0 : requested_mask;
    v11_torque_residual_ = (flags & (1u << 12)) != 0;
    v11_torque_damping_ = (flags & (1u << 13)) != 0;
    if (!v11_torque_damping_) {
      v13_recovery_mask_ = 0;
      v13_recovery_source_mask_ = 0;
      v13_blocked_episode_id_ = 0;
      v13_settled_steps_ = 0;
    }
    v11_torque_seen_ = std::chrono::steady_clock::now();
  }
  void LeggedPlugin::GetContactForce4()
  {
    _contact_force contact_force_fl_;
    _contact_force contact_force_fr_;
    _contact_force contact_force_hl_;
    _contact_force contact_force_hr_;

    contact_force_fl_= GetContactForce(contact_sensor_fl_->Contacts());
    contact_force_fr_= GetContactForce(contact_sensor_fr_->Contacts());
    contact_force_hl_= GetContactForce(contact_sensor_hl_->Contacts());
    contact_force_hr_= GetContactForce(contact_sensor_hr_->Contacts());

    // Transfer contact forces to body coordnate
    for(unsigned int i=0; i<3; i++) {
      lcm_sim_handler_.f_foot[i] = LeggedPlugin::forceToBody(contact_force_fl_,model_)[i];
      lcm_sim_handler_.f_foot[i+3] = LeggedPlugin::forceToBody(contact_force_fr_,model_)[i];
      lcm_sim_handler_.f_foot[i+6] = LeggedPlugin::forceToBody(contact_force_hl_,model_)[i];
      lcm_sim_handler_.f_foot[i+9] = LeggedPlugin::forceToBody(contact_force_hr_,model_)[i];
      }

  }

  Eigen::Vector3d LeggedPlugin::forceToBody(_contact_force &_contact_force, physics::ModelPtr model_)
  {
    // Transfer contact forces to body coordnate
    Eigen::Vector3d force;
    if(foot_counter_ >3)
    foot_counter_ =0;
      if(_contact_force.parent_name=="") {
        force << 0,0,0;
      }
      else{
        auto parent_link = model_->GetLink(_contact_force.parent_name);
        ignition::math::Pose3d parent_pose;
        parent_pose = parent_link->WorldPose();
        Eigen::Quaterniond q(
                           parent_pose.Rot().W(),                                                 
                           parent_pose.Rot().X(),
                           parent_pose.Rot().Y(),
                           parent_pose.Rot().Z()                      
                           );
        q.normalize();

        
        Eigen::Matrix3d rotationMatrix=q.toRotationMatrix();
        Eigen::Matrix3d rotationMatrixW=q_body_.toRotationMatrix();

        force = rotationMatrixW.transpose()* rotationMatrix* _contact_force.force;
      }

      foot_counter_ ++;
      return force;
  }

  void LeggedPlugin::ForceHandler(const cyberdog_msg::msg::ApplyForce::SharedPtr msg)
  {
    // Handle ApplyForce topic message 
    apply_force_.name = msg -> link_name;
    apply_force_.time = msg -> time;
    for(int i=0;i<3;i++) {
      apply_force_.force[i]=msg -> force[i];
      apply_force_.rel_pos[i]=msg -> rel_pos[i];
    }
  }

  void LeggedPlugin::ApplyForce()
  {
    // Apply force to the links
    if(apply_force_.time > 0) {
      apply_force_.time = apply_force_.time - 0.001;
      gazebo::physics::LinkPtr link=model_->GetLink(apply_force_.name);
      link->AddForceAtRelativePosition(apply_force_.force,apply_force_.rel_pos);
    }
  }

}
