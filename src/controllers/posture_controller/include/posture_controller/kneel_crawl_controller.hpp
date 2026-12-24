#ifndef KNEEL_CRAWL_CONTROLLER_HPP
#define KNEEL_CRAWL_CONTROLLER_HPP

#include <array>
#include <vector>

struct KneelCrawlConfig {
    std::vector<double> pos_kneel_prepare;
    double prepare_duration = 1.0;
    double gait_period = 1.5;
    double thigh_amp = 0.2;
    double trigger_vel_x = 0.05;
    double rear_thigh_amp_scale = 1.35;
    double rear_calf_lift_offset = -0.08;
    double stop_blend_duration = 1.0;
};

// 匍匐控制器：准备位姿 -> 速度触发正弦步态 -> 停止时混合回准备位姿
class KneelCrawlController {
   public:
    KneelCrawlController();

    void configure(const KneelCrawlConfig& cfg);

    // 计算下一周期的目标位置
    std::array<double, 12> compute(const std::array<double, 12>& pos_start,
                                   const std::array<double, 12>& pos_des_prev,
                                   double t_sec,
                                   double time_from_start,
                                   double vel_x);

    // 状态切换时复位
    void reset(double t_sec);

    // 默认准备位姿（供节点声明参数时使用）
    static const std::vector<double> DEFAULT_POS_KNEEL_PREPARE;

   private:
    KneelCrawlConfig cfg_;
    bool crawl_active_ = false;
    bool stop_blending_ = false;
    double gait_start_sec_ = 0.0;
    double stop_blend_start_sec_ = 0.0;
    std::array<double, 12> stop_blend_start_pos_{};
};

#endif  // KNEEL_CRAWL_CONTROLLER_HPP
