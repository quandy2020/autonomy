# Copyright 2026 The Openbot Authors (duyongquan)
"""SRU VAE + LSTM-SRU actor (ONNX Runtime). Port of SRU-Odin LearningModel."""

from __future__ import annotations

import numpy as np
import onnxruntime as ort

from autosim.sru.utils import subtract_frame_transforms, transform_points

STATE_DIM = 16
DEPTH_EMBEDDING_DIM = 2560
POLICY_INPUT_DIM = STATE_DIM + DEPTH_EMBEDDING_DIM
LSTM_HIDDEN_DIM = 512
POLICY_SCALE = np.array([0.6, 0.3, 0.6], dtype=np.float32)


def _resize_hw(img: np.ndarray, out_h: int, out_w: int) -> np.ndarray:
    """Bilinear resize without OpenCV (cv2 + NumPy 2.x ABI mismatch)."""
    src = np.asarray(img, dtype=np.float32)
    if src.ndim != 2:
        raise ValueError(f"depth image must be HxW, got {src.shape}")
    in_h, in_w = src.shape
    if in_h == out_h and in_w == out_w:
        return src
    ys = np.linspace(0.0, in_h - 1.0, out_h, dtype=np.float32)
    xs = np.linspace(0.0, in_w - 1.0, out_w, dtype=np.float32)
    y0 = np.floor(ys).astype(np.int32)
    x0 = np.floor(xs).astype(np.int32)
    y1 = np.clip(y0 + 1, 0, in_h - 1)
    x1 = np.clip(x0 + 1, 0, in_w - 1)
    wy = ys - y0.astype(np.float32)
    wx = xs - x0.astype(np.float32)
    top = src[y0][:, x0] * (1.0 - wx) + src[y0][:, x1] * wx
    bot = src[y1][:, x0] * (1.0 - wx) + src[y1][:, x1] * wx
    return top * (1.0 - wy)[:, None] + bot * wy[:, None]


class LearningModel:
    """VAE encoder + LSTM-SRU actor.

    VAE: depth [1,1,40,64] → mu [1,64,5,8] → 2560
    Policy: obs [1,2576] + h/c [1,1,512] → action [1,3], h_out, c_out
    cmd_vel = tanh(raw) * policy_scale
    """

    def __init__(
        self,
        preprocess_model_path: str,
        policy_model_path: str,
        policy_scale: np.ndarray | None = None,
        intra_op_num_threads: int = 4,
    ) -> None:
        available = ort.get_available_providers()
        if "CUDAExecutionProvider" in available:
            providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        else:
            providers = ["CPUExecutionProvider"]
        opts = ort.SessionOptions()
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        opts.intra_op_num_threads = int(intra_op_num_threads)
        self.preprocess_session = ort.InferenceSession(
            preprocess_model_path, sess_options=opts, providers=providers
        )
        self.policy_session = ort.InferenceSession(
            policy_model_path, sess_options=opts, providers=providers
        )
        self.preprocess_input_name = self.preprocess_session.get_inputs()[0].name
        self.preprocess_output_name = self.preprocess_session.get_outputs()[0].name
        self._h_state = np.zeros((1, 1, LSTM_HIDDEN_DIM), dtype=np.float32)
        self._c_state = np.zeros((1, 1, LSTM_HIDDEN_DIM), dtype=np.float32)
        self._policy_scale = (
            POLICY_SCALE.copy()
            if policy_scale is None
            else np.asarray(policy_scale, dtype=np.float32)
        )
        self.reset_hidden_state()

    def reset_hidden_state(self) -> None:
        self._h_state = np.zeros((1, 1, LSTM_HIDDEN_DIM), dtype=np.float32)
        self._c_state = np.zeros((1, 1, LSTM_HIDDEN_DIM), dtype=np.float32)

    def depth_preprocess(self, img: np.ndarray) -> np.ndarray:
        resized = _resize_hw(img, 40, 64)
        tensor = resized.astype(np.float32)[np.newaxis, np.newaxis, :, :]
        vae = self.preprocess_session.run(
            [self.preprocess_output_name],
            {self.preprocess_input_name: tensor},
        )[0]
        return vae.flatten()

    def normalize_target_position(
        self,
        target_pos_w,
        robot_pos_w,
        robot_orientation_w,
    ):
        target_pos_w = np.array(target_pos_w, dtype=np.float32)[np.newaxis]
        robot_pos_w = np.array(robot_pos_w, dtype=np.float32)[np.newaxis]
        robot_orientation_w = np.array(robot_orientation_w, dtype=np.float32)[
            np.newaxis
        ]
        inv_pos, inv_rot = subtract_frame_transforms(
            robot_pos_w, robot_orientation_w
        )
        target_vec_b = transform_points(target_pos_w, inv_pos, inv_rot)
        dist = np.linalg.norm(target_vec_b, axis=-1, keepdims=True) + 1e-6
        target_pos = target_vec_b / dist
        dist_log = np.log(dist + 1.0)
        target_pos = np.concatenate((target_pos, dist_log), axis=-1).reshape(-1)
        return target_pos, target_vec_b

    def predict(
        self,
        linear_vel,
        angular_vel,
        gravity_vector,
        last_action,
        target_pos_w,
        robot_pos_w,
        robot_orientation_w,
        depth_image,
        is_reset: bool = False,
    ):
        if is_reset:
            self.reset_hidden_state()
        depth_embedding = self.depth_preprocess(depth_image)
        target_pos_log, target_vec_b = self.normalize_target_position(
            target_pos_w, robot_pos_w, robot_orientation_w
        )
        state_input = np.array(
            list(linear_vel)
            + list(angular_vel)
            + list(gravity_vector)
            + list(last_action)
            + target_pos_log.tolist(),
            dtype=np.float32,
        )
        obs = np.concatenate([state_input, depth_embedding])[np.newaxis].astype(
            np.float32
        )
        outputs = self.policy_session.run(
            None,
            {"obs": obs, "h_in": self._h_state, "c_in": self._c_state},
        )
        raw_action, h_out, c_out = outputs
        self._h_state = h_out
        self._c_state = c_out
        cmd_vel = np.tanh(raw_action) * self._policy_scale
        return cmd_vel.squeeze(0), raw_action.squeeze(0), target_vec_b
