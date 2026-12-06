# Torch 推理 vs ONNX Runtime 推理：区别、写法与导出

> 面向：需要在 ROS 2 节点里跑强化学习策略的人
> 配套代码：`src/controllers/inference_pc`（ONNX 版，已实现）
> 最后更新：2026-12-04

---

## 0. 一句话结论

| | Torch（`.pt`） | ONNX Runtime（`.onnx`） |
|---|---|---|
| 本质 | **PyTorch 自己的序列化格式**，靠 libtorch 解释执行 | **跨框架的标准计算图**，靠 ONNX Runtime 执行 |
| 关系 | 训练的"原生产物" | 从 `.pt` **导出**出来的"部署产物" |
| 类比 | 工程的 `.psd` 源文件 | 导出的 `.png` 成品图 |

两者算的是**同一个函数**，只是换了执行引擎。

---

## 1. 两种格式到底是什么

### 1.1 `.pt`（TorchScript）

`torch.jit.script(model)` 会把 PyTorch 模型编译成一种**中间表示**（TorchScript IR），连同权重一起存成一个文件。

特点：

- 用 `torch.jit.load()` 打开，**不需要原始 Python 类定义**
- 仍然依赖 PyTorch 运行时（libtorch / torch 包）
- 支持控制流（if/for），因为它保存的是"代码 + 图"，不只是算子序列

本项目里，HIMLoco 的 `sim2sim.py` 就是这样导出的：

```python
scripted = torch.jit.script(PolicyExporter(ac).eval())
scripted.save("policy.pt")
```

### 1.2 `.onnx`

ONNX（Open Neural Network Exchange）是一个**框架中立**的计算图标准：

- 图结构用 protobuf 描述：节点、边、算子类型、属性
- 权重可以直接内嵌，也可以外置
- 任何支持 ONNX 的引擎都能跑：ONNX Runtime、TensorRT、OpenVINO、**RKNN**、TensorFlow 等

特点：

- 不依赖 PyTorch
- 图是"冻结"的：形状、算子都固定
- 跨语言（C++/Python/Go）、跨平台（x86/ARM/NPU）

---

## 2. 推理时到底发生了什么

### Torch 路径

```
obs (numpy)
  → torch.from_numpy()        # 转 tensor
  → policy(tensor)            # TorchScript 解释器逐算子执行
  → .numpy()                  # 转回 numpy
```

### ONNX 路径

```
obs (numpy, float32)
  → session.run(None, {输入名: array})
       └─ ONNX Runtime 内部：按图调度算子（CPU/GPU/NPU）
  → 返回 list[numpy]
```

差别只在中间那一步由谁执行。**输入输出的形状、含义完全一样。**

---

## 3. 同一个节点的两种写法

下面是**最小可运行**的对照。功能完全相同：订阅 `/quad/obs_data`（270），发布 `/quad/quad_output`（12）。

### 3.1 Torch 版

```python
import os
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class PolicyRunnerTorch(Node):
    def __init__(self):
        super().__init__("policy_runner_torch")

        self.declare_parameter("model_path", "policy.pt")
        path = self.get_parameter("model_path").value

        # 1. 加载：一次即可
        self.policy_ = torch.jit.load(path, map_location="cpu")
        self.policy_.eval()          # 必须！否则 Dropout/BN 行为不同

        # 2. 话题
        self.pub_ = self.create_publisher(
            Float32MultiArray, "/quad/quad_output", 10)
        self.create_subscription(
            Float32MultiArray, "/quad/obs_data", self.on_obs, 10)

    def on_obs(self, msg):
        if len(msg.data) != 270:
            return

        # 3. numpy → tensor，形状必须是 (1, 270)
        obs = np.asarray(msg.data, dtype=np.float32).reshape(1, 270)
        x = torch.from_numpy(obs)

        # 4. 推理
        with torch.no_grad():                     # 必须！否则会建计算图
            out = self.policy_(x)

        # 5. tensor → numpy，展平成一维 12
        action = out[0].detach().numpy()

        self.pub_.publish(Float32MultiArray(data=action.tolist()))


def main():
    rclpy.init()
    rclpy.spin(PolicyRunnerTorch())
    rclpy.shutdown()
```

**三个必须记住的点**

| 点 | 漏了会怎样 |
|---|---|
| `policy.eval()` | Dropout 随机、BN 用错统计量，输出不稳定 |
| `torch.no_grad()` | 每帧都建反向图，内存持续增长 |
| `reshape(1, -1)` | 模型要 `[batch, dim]`，一维会报 shape 错 |

### 3.2 ONNX Runtime 版

```python
import os
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class PolicyRunnerOnnx(Node):
    def __init__(self):
        super().__init__("policy_runner_pc")

        self.declare_parameter("model_path", "policy.onnx")
        path = self.get_parameter("model_path").value

        # 1. 创建 session（一次即可，比较耗时）
        so = ort.SessionOptions()
        so.intra_op_num_threads = 2
        self.session_ = ort.InferenceSession(
            path, sess_options=so,
            providers=["CPUExecutionProvider"])

        # 2. 读输入名（不要硬编码，导出时可能叫 input.1）
        self.input_name_ = self.session_.get_inputs()[0].name

        # 3. 话题
        self.pub_ = self.create_publisher(
            Float32MultiArray, "/quad/quad_output", 10)
        self.create_subscription(
            Float32MultiArray, "/quad/obs_data", self.on_obs, 10)

    def on_obs(self, msg):
        if len(msg.data) != 270:
            return

        # 4. numpy float32，形状 (1, 270)
        obs = np.asarray(msg.data, dtype=np.float32).reshape(1, 270)

        # 5. 推理：第一个参数是"要取的输出名列表"，None = 全部
        out = self.session_.run(None, {self.input_name_: obs})[0]

        action = np.asarray(out, dtype=np.float32).reshape(-1)
        self.pub_.publish(Float32MultiArray(data=action.tolist()))


def main():
    rclpy.init()
    rclpy.spin(PolicyRunnerOnnx())
    rclpy.shutdown()
```

**三个必须记住的点**

| 点 | 漏了会怎样 |
|---|---|
| `dtype=np.float32` | ONNX 报 `Unexpected input data type` |
| `reshape(1, -1)` | 报 `invalid shape` |
| `session.run` 返回的是 **list** | 直接当数组用会报类型错，要取 `[0]` |

### 3.3 对照表

| 步骤 | Torch | ONNX Runtime |
|---|---|---|
| 加载 | `torch.jit.load()` | `ort.InferenceSession()` |
| 输入名 | 不需要（直接调用） | 需要 `session.get_inputs()[0].name` |
| 推理 | `policy(tensor)` | `session.run(None, {name: array})` |
| 输入类型 | `torch.Tensor` | `np.ndarray[float32]` |
| 输出类型 | `torch.Tensor` | `list[np.ndarray]` |
| 是否要 `no_grad` | 要 | 不需要（无自动微分） |
| 是否要 `eval` | 要 | 不需要（图已冻结） |

---

## 4. `.pt → .onnx` 是怎么跑的

### 4.1 原理

`torch.onnx.export` 做的事：

```
1. 拿一个"假输入"（dummy input）跑一遍模型
2. 记录沿途的每一个算子（Linear / ELU / Normalize ...）
3. 把算子序列翻译成 ONNX 算子
4. 把权重作为常量写进图里
5. 存成 .onnx
```

所以**假输入的形状决定了导出后的输入形状**。给 `(1, 270)` 就得到静态 `[1, 270]` 的模型。

### 4.2 最小导出脚本

```python
import torch

model = torch.jit.load("policy.pt", map_location="cpu").eval()
dummy = torch.zeros(1, 270, dtype=torch.float32)

torch.onnx.export(
    model,
    dummy,
    "policy.onnx",
    input_names=["obs"],
    output_names=["action"],
    opset_version=11,       # ONNX 算子集版本
    dynamic_axes=None,      # 固定形状
)
```

就这 10 行。本项目的完整版只是加了参数解析和等价性校验。

### 4.3 四个概念（需要理解，不需要背）

| 概念 | 含义 | 为什么重要 |
|---|---|---|
| **dummy input** | 导出时喂的假数据 | 决定输入形状；形状错了后面全错 |
| **opset** | ONNX 算子集版本 | 版本太高，RKNN/TensorRT 可能不支持；本项目用 **11** 最稳 |
| **eval()** | 切推理模式 | 不切会导致 Dropout/BN 行为与训练不一致 |
| **dynamic_axes** | 是否允许动态 batch/长度 | NPU 通常只吃固定形状，所以设 `None` |

### 4.4 导出后必须做的验证

导出"成功"不等于导出"正确"。唯一可靠的验证是**数值对比**：

```python
import numpy as np, torch, onnxruntime as ort

x = np.random.randn(1, 270).astype(np.float32)

m = torch.jit.load("policy.pt").eval()
with torch.no_grad():
    y_torch = m(torch.from_numpy(x)).numpy()

s = ort.InferenceSession("policy.onnx")
y_onnx = s.run(None, {s.get_inputs()[0].name: x})[0]

print("max diff =", np.abs(y_torch - y_onnx).max())
# 必须 < 1e-5，否则说明导出有问题
```

本项目实测：`max |torch - onnx| = 3.34e-06`。

---

## 5. 两者的工程差异

| 维度 | Torch | ONNX Runtime |
|---|---|---|
| 安装体积 | ~800 MB（CPU wheel） | ~20 MB |
| 运行时依赖 | PyTorch | onnxruntime |
| 单次推理（本机 MLP） | 约 0.1–0.3 ms | 实测 0.15 ms |
| 换模型 | 直接替换 `.pt` | 需要重新导出 |
| 支持控制流 | 好 | 有限（导出时会被展开/特化） |
| 跨语言 | C++ 可以（libtorch） | C++/Python/Go 都成熟 |
| 上 NPU | 不行 | ONNX → RKNN / TensorRT / OpenVINO |
| 可调试性 | 可读计算图、可打印中间值 | 黑盒，靠工具（Netron）看结构 |

**对 50 Hz 的小 MLP 来说，性能不是选择依据**（两者都远低于 20 ms 的周期）。真正的决定因素是**部署目标**。

---

## 6. 你需不需要掌握"导出"的写法？

### 结论：不需要会"从零编写"，但必须会"验证"

把这件事拆成三层能力：

| 层级 | 内容 | 需不需要 |
|---|---|---|
| **A. 会写导出脚本** | 从零写 `torch.onnx.export` | ❌ 不需要，AI/模板给你即可 |
| **B. 会看懂并验证** | 知道输入形状、opset、跑一次数值对比 | ✅ **必须** |
| **C. 会排查"结果不对"** | 判断是导出问题还是观测/参数问题 | ✅ **必须** |

为什么 B/C 必须：

- 导出脚本一旦写错（shape、opset、漏 `eval`），**推理节点不会报错**，只会输出奇怪的数
- 机器人不会说"你导错了"，它只会摔倒
- 到时候你必须能回答："是模型问题，还是我给模型的输入问题"

### 一条实用原则

> **导出是一次性的，验证是每次的。**
>
> 你真正要长期维护的不是导出脚本，而是：
> 1. 观测的顺序与缩放（在 `rl_controller`）
> 2. 动作的后处理（`action_scale`、`hip_reduction`、默认角）
> 3. 一份"给定输入 → 期望输出"的对照数据

这份对照数据，就是第 4.4 节的验证脚本。**保留它，比保留导出脚本更重要。**

---

## 7. 什么时候用哪个

| 场景 | 选择 | 理由 |
|---|---|---|
| 训练、调参、看中间变量 | Torch | 原生、可调试 |
| PC 上跑 MuJoCo 仿真 | 都行；**本项目选 ONNX** | 与板端保持同一条路径，早暴露转换问题 |
| RK3588 / NPU 部署 | ONNX(RKNN) | NPU 只认转换后的模型 |
| 需要 C++ 且不想依赖 PyTorch | ONNX Runtime | 轻量、ABI 稳定 |
| 模型含复杂控制流/自定义算子 | Torch | ONNX 可能不支持 |

**本项目的决定**：统一用 ONNX。理由：

1. 板端最终必须走 `ONNX → RKNN`，PC 用同一份 `.onnx` 可以提前验证
2. 电脑上不用装 800 MB 的 torch
3. 数值一致性有明确的验证手段

---

## 8. 常见错误对照

| 现象 | 最可能原因 | 排查 |
|---|---|---|
| `Module onnx is not installed` | 导出环境缺 `onnx` 包 | 在**导出用的** Python 环境里 `pip install onnx` |
| `Unexpected input data type` | 输入不是 float32 | `np.asarray(..., dtype=np.float32)` |
| `invalid shape` | 少了一维 batch | `reshape(1, -1)` |
| 输出全是 0 / 全是 NaN | 观测没进来 / 观测顺序错 / 缩放错 | 打印输入前 10 个值，和训练时对比 |
| 输出"看起来对"但机器人行为错 | 默认角、`action_scale`、`hip_reduction` 配错 | 对照训练配置逐项检查 |
| `max diff` 很大 | 导出时没 `eval()` 或 shape 不对 | 重新导出并验证 |
| RKNN 转换失败 | opset 太高 / 有动态维度 | 用 opset 11 + 固定形状重导 |
| 节点启动报 `No module named rclpy` | 用了 conda 的 python | 编译时 `export PATH=/usr/bin:$PATH` |

---

## 9. 本项目的实测数据（可复现）

| 项 | 值 |
|---|---|
| 模型 | `policy.pt`（992 KB）→ `policy.onnx`（978 KB） |
| 输入 / 输出 | `[1, 270]` / `[1, 12]` |
| opset | 11 |
| torch vs onnx 最大误差 | **3.34e-06** |
| 单次推理（onnxruntime, 2 线程） | **0.152 ms** |
| 端到端频率 | 跟随观测频率（10 Hz 发就 10 Hz 出） |
| 对照输入 | `linspace(-1, 1, 270)` |
| 对照输出（前 6 个） | `-4.3837, -0.7326, -6.3747, -1.0163, 2.3051, -2.7208` |

复现命令：

```bash
# 导出
/home/miracle/miniconda3/envs/isaacgym/bin/python \
  ~/quad_ws/src/controllers/inference_pc/scripts/export_onnx.py \
  --policy /home/miracle/HIMLoco/legged_gym/logs/him_black_dog/exported/policies/policy.pt \
  --out ~/quad_ws/src/controllers/inference_pc/models/policy.onnx

# 运行
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
ros2 run inference_pc policy_runner_pc
```

---

## 10. 学习建议

按这个顺序练，每步只有一个变量：

1. **先跑通 ONNX 推理节点**（已完成）
2. **改一次模型**：换一个 `policy.pt`，重新导出，确认节点行为跟着变
3. **故意制造一次失败**：把 `input_dim` 改成 269，观察告警；把 `dtype` 改成 float64，观察报错
4. **写一次验证脚本**：给定固定输入，比较 torch 与 onnx 输出
5. **最后再读导出脚本**：此时你已经知道它在做什么

完成这 5 步，你就具备了"换模型不出事"的能力——这比会背 `torch.onnx.export` 的参数重要得多。
