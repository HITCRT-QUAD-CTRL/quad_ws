#include "simple_action_controller.hpp"

#include "robot_common/InterPolate.hpp"

const std::vector<double> SimpleActionController::DEFAULT_POS_STAND = {
    0.0,  -1, 1.4,
    0.0,  -1, 1.4,
    0.0,  -0.8, 1.4,
    0.0,  -0.8, 1.4
};

const std::vector<double> SimpleActionController::DEFAULT_POS_DOWN = {
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
};

const std::vector<double> SimpleActionController::DEFAULT_POS_CREEP = {
    0.3, -0.4, 0.6,
    0.3, -0.4, 0.6,
    0.3, -0.4, 0.6,
    0.3, -0.4, 0.6,
};

const std::vector<double> SimpleActionController::DEFAULT_POS_KNEEL_CRAWL = {
    -0.0, -1.1, 0.8,
    -0.0, -1.1, 0.8,
    -0.0, -1.1, 0.8,
    -0.0, -1.1, 0.8,
};

SimpleActionController::SimpleActionController() {
    pos_stand_ = DEFAULT_POS_STAND;
    pos_down_ = DEFAULT_POS_DOWN;
    pos_creep_ = DEFAULT_POS_CREEP;
    pos_kneel_crawl_ = DEFAULT_POS_KNEEL_CRAWL;
}

void SimpleActionController::configure(const std::vector<double>& pos_stand,
                                       const std::vector<double>& pos_down,
                                       const std::vector<double>& pos_creep,
                                       const std::vector<double>& pos_kneel_crawl,
                                       const std::array<double, 6>& default_pd,
                                       double pos_change_duration) {
    pos_stand_ = pos_stand;
    pos_down_ = pos_down;
    pos_creep_ = pos_creep;
    pos_kneel_crawl_ = pos_kneel_crawl;
    default_pd_ = default_pd;
    pos_change_duration_ = pos_change_duration;
}

bool SimpleActionController::handles(State_e state) const {
    switch (state) {
        case STOP:
        case PASSIVE:
        case FIXED_DOWN:
        case FIXED_STAND:
        case FREE_STAND:
            return true;
        default:
            return false;
    }
}

std::array<double, 12> SimpleActionController::interpolate(
    const std::array<double, 12>& start,
    const std::vector<double>& target,
    double duration,
    double t) const {
    std::array<double, 12> pos_des{};
    for (int i = 0; i < 12; i++) {
        pos_des[i] = cosineInterpolate(start[i], target[i], duration, t);
    }
    return pos_des;
}

SimpleActionOutput SimpleActionController::compute(
    State_e state,
    Policy_e policy,
    const std::array<double, 12>& pos_cur,
    const std::array<double, 12>& pos_start,
    const std::array<double, 12>& pos_des_prev,
    const std::array<double, 6>& pd_prev,
    double time_from_start) const {
    SimpleActionOutput out;
    // 默认保持上一周期的位置与 PD（对应原本不修改 pos_des_cur_/pd 的分支）
    out.pos_des = pos_des_prev;
    out.pd = pd_prev;

    switch (state) {
        case STOP:
            out.ctrl_mode = DISABLE_MODE;
            break;
        case PASSIVE:
            out.ctrl_mode = DAMPING_MODE;
            out.pos_des = pos_cur;
            out.pd = default_pd_;
            break;
        case FIXED_DOWN:
            out.ctrl_mode = ENABLE_MODE;
            out.pd = default_pd_;
            out.pos_des = interpolate(pos_start, pos_down_, pos_change_duration_, time_from_start);
            break;
        case FIXED_STAND: {
            out.ctrl_mode = ENABLE_MODE;
            out.pd = default_pd_;
            const std::vector<double>* target = nullptr;
            if (policy == TROT) {
                target = &pos_stand_;
            } else if (policy == CREEP) {
                target = &pos_creep_;
            } else if (policy == UPSTAIR) {
                target = &pos_stand_;
            } else if (policy == KNEEL_CRAWL_POLICY) {
                target = &pos_kneel_crawl_;
            }
            if (target != nullptr) {
                out.pos_des = interpolate(pos_start, *target, pos_change_duration_, time_from_start);
            }
            break;
        }
        case FREE_STAND:
            out.ctrl_mode = ENABLE_MODE;
            out.pd = default_pd_;
            // 原本 FREE_STAND 不更新目标，pos_des_cur_ 维持切换时的位置
            out.pos_des = pos_start;
            break;
        default:
            out.ctrl_mode = ENABLE_MODE;
            break;
    }

    return out;
}
