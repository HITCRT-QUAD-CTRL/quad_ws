import os

import numpy as np
import onnxruntime as ort
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Float64

class PolicyRunnerPc(Node):
    def __init__(self):
        super().__init__("policy_runner_pc")   # 节点名，和板端 rknn_quad_node 区分

        # --- 参数 ---
        self.declare_parameter("model_path", "")     # 空 = 用包内默认
        self.declare_parameter("input_dim", 270)
        self.declare_parameter("output_dim", 12)
        self.declare_parameter("num_threads", 2)
        self.declare_parameter("clip_action", 0.0)   # 0 = 不裁剪

        self.input_dim_ = int(self.get_parameter("input_dim").value)
        self.clip_action_ = float(self.get_parameter("clip_action").value)

        model_path = self.get_parameter("model_path").value
        if not model_path:
            model_path = os.path.join(
                get_package_share_directory("inference_pc"),
                "models", "policy.onnx")
        self.model_path_ = model_path

        # --- 加载模型 ---
        if not os.path.isfile(self.model_path_):
            self.get_logger().fatal(f"模型不存在: {self.model_path_}")
            raise FileNotFoundError(self.model_path_)

        so = ort.SessionOptions()
        so.intra_op_num_threads = int(self.get_parameter("num_threads").value)
        so.inter_op_num_threads = 1
        self.session_ = ort.InferenceSession(
            self.model_path_, sess_options=so,
            providers=["CPUExecutionProvider"])

        inp = self.session_.get_inputs()[0]
        out = self.session_.get_outputs()[0]
        self.input_name_ = inp.name          # 不硬编码 "obs"
        self.get_logger().info(
            f"模型: {self.model_path_}\n"
            f"  输入 {inp.name} {inp.shape} {inp.type}\n"
            f"  输出 {out.name} {out.shape} {out.type}")

        # --- 话题 ---
        self.action_pub_ = self.create_publisher(
            Float32MultiArray, "/quad/quad_output", 10)
        self.time_pub_ = self.create_publisher(
            Float64, "/quad/inference_time", 10)
        self.obs_sub_ = self.create_subscription(
            Float32MultiArray, "/quad/obs_data", self.on_obs, 10)

        self.first_frame_ = True

    def on_obs(self, msg: Float32MultiArray):
        # 1. 校验维度
        if len(msg.data) != self.input_dim_:
            self.get_logger().warn(
                f"obs 维度错误: 期望 {self.input_dim_}, 实际 {len(msg.data)}",
                throttle_duration_sec=2.0)
            return

        # 2. 转 numpy，必须是 float32，必须 reshape 成 (1, N)
        obs = np.asarray(msg.data, dtype=np.float32).reshape(1, self.input_dim_)

        # 3. 推理并计时
        t0 = self.get_clock().now()
        action = self.session_.run(None, {self.input_name_: obs})[0]
        dt_ms = (self.get_clock().now() - t0).nanoseconds / 1e6

        # 4. 整理输出
        action = np.asarray(action, dtype=np.float32).reshape(-1)
        if self.clip_action_ > 0.0:
            action = np.clip(action, -self.clip_action_, self.clip_action_)

        if self.first_frame_:
            self.get_logger().info(
                f"第一帧输出: {np.array2string(action, precision=4)}")
            self.first_frame_ = False

        # 5. 发布
        self.action_pub_.publish(Float32MultiArray(data=action.tolist()))
        self.time_pub_.publish(Float64(data=dt_ms))

def main(args=None):
    rclpy.init(args=args)
    node = PolicyRunnerPc()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()