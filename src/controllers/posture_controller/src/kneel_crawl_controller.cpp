#include "kneel_crawl_controller.hpp"

#include <cmath>

#include "robot_common/InterPolate.hpp"

const std::vector<double> KneelCrawlController::DEFAULT_POS_KNEEL_PREPARE = {
    -0.1, -1.1, 0.7,
    -0.1, -1.1, 0.7,
    -0.1, -1.1, 0.7,
    -0.1, -1.1, 0.7,
};

KneelCrawlController::KneelCrawlController() {
    cfg_.pos_kneel_prepare = DEFAULT_POS_KNEEL_PREPARE;
}

void KneelCrawlController::configure(const KneelCrawlConfig& cfg) {
    cfg_ = cfg;
}

void KneelCrawlController::reset(double t_sec) {
    crawl_active_ = false;
    stop_blending_ = false;
    gait_start_sec_ = t_sec;
}

std::array<double, 12> KneelCrawlController::compute(
    const std::array<double, 12>& pos_start,
    const std::array<double, 12>& pos_des_prev,
    double t_sec,
    double time_from_start,
    double vel_x) {
    constexpr double kPi = 3.14159265358979323846;
    std::array<double, 12> pos_des_cur{};

    if (time_from_start < cfg_.prepare_duration) {
        for (int i = 0; i < 12; i++) {
            pos_des_cur[i] = cosineInterpolate(
                pos_start[i], cfg_.pos_kneel_prepare[i], cfg_.prepare_duration, time_from_start);
        }
        crawl_active_ = false;
        stop_blending_ = false;
        gait_start_sec_ = t_sec;
        return pos_des_cur;
    }

    const bool enable_crawl = vel_x > cfg_.trigger_vel_x;
    if (!enable_crawl) {
        if (crawl_active_ && !stop_blending_) {
            stop_blending_ = true;
            stop_blend_start_sec_ = t_sec;
            for (int i = 0; i < 12; i++) {
                stop_blend_start_pos_[i] = pos_des_prev[i];
            }
        }

        if (stop_blending_) {
            const double blend_t = t_sec - stop_blend_start_sec_;
            for (int i = 0; i < 12; i++) {
                pos_des_cur[i] = cosineInterpolate(
                    stop_blend_start_pos_[i],
                    cfg_.pos_kneel_prepare[i],
                    cfg_.stop_blend_duration,
                    blend_t);
            }
            if (blend_t >= cfg_.stop_blend_duration) {
                stop_blending_ = false;
            }
        } else {
            for (int i = 0; i < 12; i++) {
                pos_des_cur[i] = cfg_.pos_kneel_prepare[i];
            }
        }
        crawl_active_ = false;
        gait_start_sec_ = t_sec;
        return pos_des_cur;
    }

    stop_blending_ = false;
    if (!crawl_active_) {
        crawl_active_ = true;
        gait_start_sec_ = t_sec;
    }

    const double gait_t = t_sec - gait_start_sec_;
    const double phase = std::fmod(gait_t, cfg_.gait_period) / cfg_.gait_period;

    for (int l = 0; l < 4; ++l) {
        double leg_phase = phase;
        if (l == 1 || l == 2) {
            leg_phase = std::fmod(phase + 0.5, 1.0);
        }

        double target_roll = 0.0;
        const bool is_rear_leg = (l == 2 || l == 3);
        const double thigh_amp = is_rear_leg
            ? cfg_.thigh_amp * cfg_.rear_thigh_amp_scale
            : cfg_.thigh_amp;
        const double target_thigh = -1.1 + thigh_amp * std::cos(leg_phase * 2.0 * kPi);
        double target_calf = -0.4 - target_thigh;

        if (leg_phase < 0.5) {
            target_roll = 0.6 * std::sin(leg_phase * 2.0 * kPi) - 0.1;
            if (is_rear_leg) {
                target_calf += cfg_.rear_calf_lift_offset;
            }
        }

        pos_des_cur[3 * l + 0] = target_roll;
        pos_des_cur[3 * l + 1] = target_thigh;
        pos_des_cur[3 * l + 2] = target_calf;
    }

    return pos_des_cur;
}
