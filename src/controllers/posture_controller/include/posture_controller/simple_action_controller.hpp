#ifndef SIMPLE_ACTION_CONTROLLER_HPP
#define SIMPLE_ACTION_CONTROLLER_HPP

#include <array>
#include <vector>

#include "robot_common/FSM.h"

// 简单动作控制器的输出命令
struct SimpleActionOutput {
    std::array<double, 12> pos_des{};
    std::array<double, 6> pd{};  // kp_hip, kp_thigh, kp_calf, kd_hip, kd_thigh, kd_calf
    int ctrl_mode = 0;
};

// 简单动作控制器：负责 STOP / PASSIVE / FIXED_DOWN / FIXED_STAND / FREE_STAND
class SimpleActionController {
   public:
    SimpleActionController();

    // 配置动作所需的位姿与默认 PD
    void configure(const std::vector<double>& pos_stand,
                   const std::vector<double>& pos_down,
                   const std::vector<double>& pos_creep,
                   const std::vector<double>& pos_kneel_crawl,
                   const std::array<double, 6>& default_pd,
                   double pos_change_duration);

    // 判断某个状态是否由简单动作控制器负责
    bool handles(State_e state) const;

    // 计算下一周期的输出命令
    SimpleActionOutput compute(State_e state,
                               Policy_e policy,
                               const std::array<double, 12>& pos_cur,
                               const std::array<double, 12>& pos_start,
                               const std::array<double, 12>& pos_des_prev,
                               const std::array<double, 6>& pd_prev,
                               double time_from_start) const;

    // 默认位姿（供节点声明参数时使用）
    static const std::vector<double> DEFAULT_POS_STAND;
    static const std::vector<double> DEFAULT_POS_DOWN;
    static const std::vector<double> DEFAULT_POS_CREEP;
    static const std::vector<double> DEFAULT_POS_KNEEL_CRAWL;

   private:
    std::array<double, 12> interpolate(const std::array<double, 12>& start,
                                       const std::vector<double>& target,
                                       double duration,
                                       double t) const;

    std::vector<double> pos_stand_;
    std::vector<double> pos_down_;
    std::vector<double> pos_creep_;
    std::vector<double> pos_kneel_crawl_;
    std::array<double, 6> default_pd_{};
    double pos_change_duration_ = 1.0;
};

#endif  // SIMPLE_ACTION_CONTROLLER_HPP
