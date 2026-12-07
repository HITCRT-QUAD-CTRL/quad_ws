#include "simulate/simulate_node.h"

#include <Eigen/Dense>
#include <chrono>
#include <vector>
/*
in global frame:
framepos
framequat
framelinvel
in local frame:
imu
 q
 ang_vel
 acc
*/

SimulateNode::SensorRef SimulateNode::find_sensor(const char* name) {
  if (!m_) return {};
  int id = mj_name2id(m_, mjOBJ_SENSOR, name);
  if (id < 0) {
    RCLCPP_WARN_ONCE(this->get_logger(), "sensor '%s' not found", name);
    return {};
  }
  return {m_->sensor_adr[id], m_->sensor_dim[id]};
}

void SimulateNode::build_mapping() {
  jnt_act_id_.fill(-1);
  if (!m_) return;

  const char* names[12] = {
      "FL_hip_joint",   "FL_thigh_joint", "FL_calf_joint",
      "FR_hip_joint",   "FR_thigh_joint", "FR_calf_joint",
      "RL_hip_joint",   "RL_thigh_joint", "RL_calf_joint",
      "RR_hip_joint",   "RR_thigh_joint", "RR_calf_joint"};

  for (int i = 0; i < 12; ++i) {
    const int jid = mj_name2id(m_, mjOBJ_JOINT, names[i]);
    if (jid < 0) {
      RCLCPP_ERROR(this->get_logger(), "joint '%s' not found", names[i]);
      continue;
    }
    for (int a = 0; a < m_->nu; ++a) {
      // 注意：C API 里 actuator_trnid 是 nu x 2 的扁平数组
      if (m_->actuator_trntype[a] == mjTRN_JOINT &&
          m_->actuator_trnid[2 * a] == jid) {
        jnt_act_id_[i] = a;
        break;
      }
    }
    if (jnt_act_id_[i] < 0)
      RCLCPP_WARN(this->get_logger(), "no actuator for joint '%s'", names[i]);
  }

  std::string map;
  for (int i = 0; i < 12; ++i) map += std::to_string(jnt_act_id_[i]) + " ";
  RCLCPP_INFO(this->get_logger(), "joint -> actuator map: %s", map.c_str());
}

void SimulateNode::update_data() {
  RCLCPP_INFO_ONCE(this->get_logger(), "updating sim data");

  if (!m_ || !d_ || !mutex_) return;

  // ========== ① 锁内拷一份完整快照，之后不再碰 d_ ==========
  std::vector<double> sd;
  double sim_time = 0.0;
  {
    std::lock_guard<std::recursive_mutex> lg(*mutex_);
    sd.assign(d_->sensordata, d_->sensordata + m_->nsensordata);
    sim_time = d_->time;
  }
  const double* sensordata = sd.data();

  // ========== ② 按名字查传感器 ==========
  const auto quat  = find_sensor("imu_quat");
  const auto gyro  = find_sensor("imu_gyro");
  const auto acc   = find_sensor("imu_acc");
  const auto ipos  = find_sensor("imu_pos");
  const auto ivel  = find_sensor("imu_linvel");

  // ========== ③ IMU 消息 ==========
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = this->get_clock()->now();
  imu.header.frame_id = "imu";

  if (quat && quat.dim == 4) {
    // MuJoCo framequat 的顺序是 w, x, y, z
    imu.orientation.w = sensordata[quat.adr + 0];
    imu.orientation.x = sensordata[quat.adr + 1];
    imu.orientation.y = sensordata[quat.adr + 2];
    imu.orientation.z = sensordata[quat.adr + 3];
  } else {
    imu.orientation.w = 1.0;
  }

  if (gyro && gyro.dim == 3) {
    imu.angular_velocity.x = sensordata[gyro.adr + 0];
    imu.angular_velocity.y = sensordata[gyro.adr + 1];
    imu.angular_velocity.z = sensordata[gyro.adr + 2];
  }

  if (acc && acc.dim == 3) {
    imu.linear_acceleration.x = sensordata[acc.adr + 0];
    imu.linear_acceleration.y = sensordata[acc.adr + 1];
    imu.linear_acceleration.z = sensordata[acc.adr + 2];
  }

  imu_msg_ = imu;

  // ========== ④ 编码器：按名字 ==========
  const char* joint_names[12] = {
      "FL_hip_joint",   "FL_thigh_joint", "FL_calf_joint",
      "FR_hip_joint",   "FR_thigh_joint", "FR_calf_joint",
      "RL_hip_joint",   "RL_thigh_joint", "RL_calf_joint",
      "RR_hip_joint",   "RR_thigh_joint", "RR_calf_joint"};

  robot_interfaces::msg::Encoder encoder;
  for (int i = 0; i < 12; ++i) {
    std::string pn = std::string("pos_") + joint_names[i];
    std::string vn = std::string("vel_") + joint_names[i];
    const auto p = find_sensor(pn.c_str());
    const auto v = find_sensor(vn.c_str());
    encoder.qpos[i] = p ? sensordata[p.adr] : 0.0;
    encoder.qvel[i] = v ? sensordata[v.adr] : 0.0;
  }
  encoder_msg_ = encoder;

  // ========== ⑤ cheat mode：真值状态 ==========
  if (is_use_cheat_mode) {
    state_msg_.encoder = encoder;
    state_msg_.time_stamp = sim_time;

    if (ipos && ipos.dim == 3) {
      for (int k = 0; k < 3; ++k)
        state_msg_.pos_world[k] = sensordata[ipos.adr + k];
    }
    if (ivel && ivel.dim == 3) {
      for (int k = 0; k < 3; ++k)
        state_msg_.lin_vel_world[k] = sensordata[ivel.adr + k];
    }
    if (quat) {
      state_msg_.imu_world.set__w(sensordata[quat.adr + 0]);
      state_msg_.imu_world.set__x(sensordata[quat.adr + 1]);
      state_msg_.imu_world.set__y(sensordata[quat.adr + 2]);
      state_msg_.imu_world.set__z(sensordata[quat.adr + 3]);
    }
    if (gyro) {
      for (int k = 0; k < 3; ++k)
        state_msg_.imu_world.ang_vel[k] = sensordata[gyro.adr + k];
    }

    const char* fp[4] = {"foot_pos_FL", "foot_pos_FR",
                         "foot_pos_RL", "foot_pos_RR"};
    const char* fv[4] = {"foot_vel_FL", "foot_vel_FR",
                         "foot_vel_RL", "foot_vel_RR"};
    for (int l = 0; l < 4; ++l) {
      const auto p = find_sensor(fp[l]);
      const auto v = find_sensor(fv[l]);
      for (int k = 0; k < 3; ++k) {
        state_msg_.foot_pos_world[3 * l + k] = p ? sensordata[p.adr + k] : 0.0;
        state_msg_.foot_vel_world[3 * l + k] = v ? sensordata[v.adr + k] : 0.0;
      }
    }
  }

  flag_data_init_ = true;
}
