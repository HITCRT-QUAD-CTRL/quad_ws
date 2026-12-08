#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rknn_api.h"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/float64.hpp"

namespace {
constexpr int kDefaultInputSize = 270;
constexpr int kDefaultOutputSize = 12;
}  // namespace

class InferenceRknnNode : public rclcpp::Node {
   public:
    InferenceRknnNode() : Node("inference_rknn_node") {
        model_path_ = this->declare_parameter<std::string>("model_path", "");
        input_dim_ = this->declare_parameter<int>("input_dim", kDefaultInputSize);
        output_dim_ =
            this->declare_parameter<int>("output_dim", kDefaultOutputSize);

        if (model_path_.empty()) {
            model_path_ = ament_index_cpp::get_package_share_directory(
                              "inference_rknn") +
                          "/models/policy.rknn";
        }

        if (input_dim_ <= 0 || output_dim_ <= 0) {
            throw std::runtime_error("input_dim/output_dim must be positive");
        }
        if (!init_rknn(model_path_)) {
            throw std::runtime_error("failed to initialize RKNN model: " +
                                     model_path_);
        }

        output_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/quad/quad_output", 10);
        inference_time_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/quad/inference_time", 10);

        observation_sub_ =
            this->create_subscription<std_msgs::msg::Float32MultiArray>(
                "/quad/obs_data", 10,
                std::bind(&InferenceRknnNode::observation_callback, this,
                          std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(),
                    "RKNN inference ready: model=%s, input=%d, output=%d",
                    model_path_.c_str(), input_dim_, output_dim_);
    }

    ~InferenceRknnNode() override {
        if (ctx_ > 0) {
            rknn_destroy(ctx_);
        }
    }

   private:
    bool init_rknn(const std::string& model_path) {
        FILE* fp = fopen(model_path.c_str(), "rb");
        if (fp == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "无法打开模型: %s",
                         model_path.c_str());
            return false;
        }

        fseek(fp, 0, SEEK_END);
        const long model_size = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        if (model_size <= 0) {
            fclose(fp);
            RCLCPP_ERROR(this->get_logger(), "模型文件为空: %s",
                         model_path.c_str());
            return false;
        }

        void* model_data = malloc(static_cast<size_t>(model_size));
        if (model_data == nullptr) {
            fclose(fp);
            RCLCPP_ERROR(this->get_logger(), "模型内存分配失败");
            return false;
        }
        const size_t read_size =
            fread(model_data, 1, static_cast<size_t>(model_size), fp);
        fclose(fp);
        if (read_size != static_cast<size_t>(model_size)) {
            free(model_data);
            RCLCPP_ERROR(this->get_logger(), "模型读取失败: %s",
                         model_path.c_str());
            return false;
        }

        int ret = rknn_init(&ctx_, model_data,
                            static_cast<uint32_t>(model_size), 0, nullptr);
        free(model_data);
        if (ret < 0) {
            RCLCPP_ERROR(this->get_logger(), "rknn_init 失败: %d", ret);
            return false;
        }

        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_,
                         sizeof(io_num_));
        if (ret < 0) {
            RCLCPP_ERROR(this->get_logger(), "rknn_query IO 数量失败: %d", ret);
            return false;
        }
        if (io_num_.n_input < 1 || io_num_.n_output < 1) {
            RCLCPP_ERROR(this->get_logger(),
                         "模型 IO 数量异常: input=%d, output=%d",
                         io_num_.n_input, io_num_.n_output);
            return false;
        }

        RCLCPP_INFO(this->get_logger(),
                    "Model loaded. Input Num: %d, Output Num: %d",
                    io_num_.n_input, io_num_.n_output);
        return true;
    }

    void observation_callback(
        const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (static_cast<int>(msg->data.size()) != input_dim_) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "观测维度错误! Expected: %d, Got: %zu", input_dim_,
                msg->data.size());
            return;
        }

        const auto start = std::chrono::high_resolution_clock::now();

        rknn_input inputs[1];
        memset(inputs, 0, sizeof(inputs));
        inputs[0].index = 0;
        inputs[0].type = RKNN_TENSOR_FLOAT32;
        inputs[0].size = msg->data.size() * sizeof(float);
        inputs[0].fmt = RKNN_TENSOR_NCHW;
        inputs[0].buf = const_cast<float*>(msg->data.data());

        int ret = rknn_inputs_set(ctx_, io_num_.n_input, inputs);
        if (ret < 0) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "rknn_inputs_set 失败: %d", ret);
            return;
        }

        ret = rknn_run(ctx_, nullptr);
        if (ret < 0) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "rknn_run 失败: %d", ret);
            return;
        }

        rknn_output outputs[1];
        memset(outputs, 0, sizeof(outputs));
        outputs[0].want_float = 1;
        ret = rknn_outputs_get(ctx_, io_num_.n_output, outputs, nullptr);
        if (ret < 0) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "rknn_outputs_get 失败: %d", ret);
            return;
        }

        const auto end = std::chrono::high_resolution_clock::now();

        const auto* output_ptr = static_cast<const float*>(outputs[0].buf);
        const size_t available =
            outputs[0].size / sizeof(float);  // want_float=1
        if (static_cast<int>(available) < output_dim_) {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "模型输出维度不足: Expected >= %d, Got: %zu", output_dim_,
                available);
            rknn_outputs_release(ctx_, io_num_.n_output, outputs);
            return;
        }

        std_msgs::msg::Float32MultiArray out_msg;
        out_msg.data.assign(output_ptr, output_ptr + output_dim_);
        output_pub_->publish(out_msg);

        if (first_frame_) {
            RCLCPP_INFO(this->get_logger(), "第一帧输出:");
            for (int i = 0; i < output_dim_; ++i) {
                RCLCPP_INFO(this->get_logger(), "  [%d] %.4f", i,
                            output_ptr[i]);
            }
            first_frame_ = false;
        }

        rknn_outputs_release(ctx_, io_num_.n_output, outputs);

        std_msgs::msg::Float64 time_msg;
        time_msg.data =
            std::chrono::duration<double, std::milli>(end - start).count();
        inference_time_pub_->publish(time_msg);
    }

    std::string model_path_;
    int input_dim_ = kDefaultInputSize;
    int output_dim_ = kDefaultOutputSize;

    rknn_context ctx_ = 0;
    rknn_input_output_num io_num_{};
    bool first_frame_ = true;

    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr output_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr inference_time_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
        observation_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<InferenceRknnNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("inference_rknn_node"), "%s",
                     e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
