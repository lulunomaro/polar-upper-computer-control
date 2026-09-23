"""onnxruntime.InferenceSession 的最小替身，用 OpenVINO 后端（复用设备输入张量）。

RL 自瞄的 sim2real 链是照 onnxruntime 写的，NUC 上没有 onnxruntime，
而 aa_cam 容器里本来就有 OpenVINO 2025.2 + iGPU。

⚠️ 关键：**输入张量必须复用**。每帧新建 ov.Tensor 会让 GPU 插件反复分配/上传
设备缓冲，实测把一次 640 推理从 ~10ms 拖到 47ms（和 C++ 侧同一个坑）。
"""
import numpy as np
import openvino as ov


class _IO:
    def __init__(self, name, shape):
        self.name = name
        self.shape = list(shape)


class InferenceSession:
    def __init__(self, path, providers=None, device=None, **kw):
        core = ov.Core()
        model = core.read_model(str(path))
        want = device or "GPU"
        try:
            self.cm = core.compile_model(model, want)
            self.device = want
        except Exception:
            self.cm = core.compile_model(model, "CPU")
            self.device = "CPU"
        self.req = self.cm.create_infer_request()
        self._in = [_IO(p.get_any_name(), p.get_partial_shape()) for p in self.cm.inputs]
        self._out = [_IO(p.get_any_name(), p.get_partial_shape()) for p in self.cm.outputs]
        self._tensors = {}

    def get_inputs(self):
        return self._in

    def get_outputs(self):
        return self._out

    def _tensor_for(self, name, value):
        # 策略 ONNX 的 batch 维是动态的，get_shape() 会抛
        # "to_shape was called on a dynamic shape"，所以按**实际输入形状**
        # 建设备张量并缓存（输入形状变了就另开一个）。
        key = (name, tuple(value.shape))
        t = self._tensors.get(key)
        if t is None:
            port = self.cm.input(name)
            t = ov.Tensor(port.get_element_type(), ov.Shape(list(value.shape)))
            self._tensors[key] = t
        return t

    def run(self, output_names, feed):
        for name, value in feed.items():
            value = np.ascontiguousarray(value)
            t = self._tensor_for(name, value)
            src = np.ascontiguousarray(value, dtype=t.data.dtype)
            t.data[...] = src.reshape(t.data.shape)
            self.req.set_tensor(name, t)
        self.req.infer()
        return [self.req.get_output_tensor(i).data.copy() for i in range(len(self.cm.outputs))]
