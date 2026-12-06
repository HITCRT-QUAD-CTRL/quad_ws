#!/usr/bin/env python3
"""把 HIMLoco 导出的 TorchScript 策略转成 ONNX。

必须用装有 torch 的 conda 环境运行：
  /home/miracle/miniconda3/envs/isaacgym/bin/python export_onnx.py \
      --policy policy.pt --out policy.onnx
"""
import argparse
import os


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--policy", required=True, help="输入 .pt 路径")
    parser.add_argument("--out", required=True, help="输出 .onnx 路径")
    parser.add_argument("--input-dim", type=int, default=270)
    parser.add_argument("--opset", type=int, default=11)
    args = parser.parse_args()

    # torch 放在函数里 import：这样文件被别的 Python 读到时不会因为没装 torch 而报错
    import torch

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    # 1. 加载并切到推理模式（Dropout/BN 行为不同，必须 eval）
    policy = torch.jit.load(args.policy, map_location="cpu")
    policy.eval()

    # 2. 造一个和真实输入形状完全一致的假输入
    dummy = torch.zeros(1, args.input_dim, dtype=torch.float32)
    with torch.no_grad():
        torch_out = policy(dummy)

    # 3. 导出
    torch.onnx.export(
        policy,
        dummy,
        args.out,
        input_names=["obs"],       # 名字要记住，运行时要用
        output_names=["action"],
        opset_version=args.opset,  # 11 对 RKNN 最友好
        dynamic_axes=None,         # 固定 batch=1，NPU 转换更省事
        do_constant_folding=True,
    )

    print(f"[export] {args.policy}")
    print(f"[export]   -> {args.out}")
    print(f"[export] input  {tuple(dummy.shape)}")
    print(f"[export] output {tuple(torch_out.shape)}")

    # 4. 等价性校验（可选，但强烈建议）
    try:
        import numpy as np
        import onnxruntime as ort
    except ImportError:
        print("[verify] 未安装 onnxruntime,跳过校验")
        print("[verify] 需要时可 pip install onnxruntime")
        return

    sess = ort.InferenceSession(args.out, providers=["CPUExecutionProvider"])
    ort_out = sess.run(None, {"obs": dummy.numpy()})[0]
    diff = float(np.abs(torch_out.numpy() - ort_out).max())
    print(f"[verify] max |torch - onnx| = {diff:.3e}")
    if diff > 1e-5:
        raise SystemExit("[verify] 误差过大，导出有问题")
    print("[verify] OK")


if __name__ == "__main__":
    main()