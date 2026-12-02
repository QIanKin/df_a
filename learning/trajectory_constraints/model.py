"""Base encoder for trajectory-conditioned obstacle-constraint networks.

Inputs are an initial trajectory and causal short-term point-cloud history.
Outputs are separating-plane constraints tied to that trajectory, not a
pointwise clearance field and not replacement trajectories. The schema-3
multi-plane head is defined in :mod:`model_v3` and served to ROS/MINCO by
:mod:`inference_server`; its outputs are optimizer hints, not safety proofs.
"""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F


class TrajectoryConstraintNet(nn.Module):
    """Cross-attend trajectory samples to time-tagged point-cloud history.

    Tensors use trajectory [B,T,10], history points [B,K,N,3], point mask
    [B,K,N], history age [B,K] (seconds before planning), and history mask
    [B,K]. History is newest-first and all geometry is in the same local
    yaw-aligned frame. The default K=5 and window=1 s are a v2 data contract.
    """
    def __init__(self, hidden: int = 128, heads: int = 4, layers: int = 2,
                 history_frames: int = 5, history_window_s: float = 1.0,
                 max_anchor_offset: float = 2.0,
                 min_margin: float = 0.05, max_margin: float = 0.8):
        super().__init__()
        if (hidden <= 0 or heads <= 0 or hidden % heads or layers <= 0 or
                history_frames <= 0 or history_window_s <= 0):
            raise ValueError("invalid transformer/history dimensions")
        if not (0.0 <= min_margin < max_margin) or max_anchor_offset <= 0.0:
            raise ValueError("invalid constraint bounds")
        self.max_anchor_offset = float(max_anchor_offset)
        self.min_margin = float(min_margin)
        self.max_margin = float(max_margin)
        self.history_frames = int(history_frames)
        self.history_window_s = float(history_window_s)
        self.position_scale = 6.0
        self.velocity_scale = 2.0
        self.acceleration_scale = 6.0
        self.cloud_encoder = nn.Sequential(
            nn.Linear(3, hidden), nn.GELU(), nn.Linear(hidden, hidden), nn.GELU())
        self.frame_embedding = nn.Embedding(self.history_frames, hidden)
        # A valid scan with zero returns is an observation event, not padding.
        # Its learned token keeps attention finite without pretending the frame
        # contains free-space evidence.
        self.empty_frame_token = nn.Parameter(torch.zeros(hidden))
        self.age_encoder = nn.Sequential(nn.Linear(1, hidden), nn.GELU(), nn.Linear(hidden, hidden))
        self.traj_encoder = nn.Sequential(
            nn.Linear(10, hidden), nn.GELU(), nn.Linear(hidden, hidden))
        layer = nn.TransformerEncoderLayer(
            d_model=hidden, nhead=heads, dim_feedforward=4 * hidden,
            dropout=0.0, batch_first=True, norm_first=True, activation="gelu")
        self.traj_context = nn.TransformerEncoder(layer, num_layers=layers)
        self.cross_attention = nn.MultiheadAttention(hidden, heads, dropout=0.0, batch_first=True)
        self.fuse = nn.Sequential(
            nn.LayerNorm(2 * hidden), nn.Linear(2 * hidden, hidden), nn.GELU(),
            nn.Linear(hidden, hidden), nn.GELU())
        self.constraint_head = nn.Linear(hidden, 8)

    def encode(self, trajectory: torch.Tensor, points: torch.Tensor,
               point_mask: torch.Tensor, history_age: torch.Tensor,
               history_mask: torch.Tensor, trajectory_mask: torch.Tensor | None = None) -> torch.Tensor:
        if trajectory.ndim != 3 or trajectory.shape[-1] != 10:
            raise ValueError("trajectory must have shape [B,T,10]")
        if (points.ndim != 4 or points.shape[0] != trajectory.shape[0] or
                points.shape[-1] != 3 or points.shape[1] != self.history_frames or points.shape[2] < 1):
            raise ValueError(f"points must have shape [B,{self.history_frames},N,3]")
        batch, frames, count, _ = points.shape
        if trajectory.shape[1] < 2:
            raise ValueError("at least two trajectory samples are required")
        if point_mask.shape != (batch, frames, count) or point_mask.dtype != torch.bool:
            raise ValueError("point_mask must be bool [B,K,N]")
        if history_mask.shape != (batch, frames) or history_mask.dtype != torch.bool:
            raise ValueError("history_mask must be bool [B,K]")
        if history_age.shape != (batch, frames):
            raise ValueError("history_age must have shape [B,K]")
        if not bool(history_mask[:, 0].all()):
            raise ValueError("the newest history frame must be present")
        if bool((point_mask & ~history_mask.unsqueeze(-1)).any()):
            raise ValueError("padded history frames cannot contain valid points")
        if bool((~history_mask[:, :-1] & history_mask[:, 1:]).any()):
            raise ValueError("valid history frames must form a newest-first prefix")
        if not bool(torch.isfinite(trajectory).all() and torch.isfinite(points).all() and torch.isfinite(history_age).all()):
            raise ValueError("nonfinite trajectory, point cloud, or history age")
        if bool((history_age < 0.0).any() or (history_age > self.history_window_s + 1e-6).any()):
            raise ValueError("history age is outside the configured past-time window")
        age_diff = history_age[:, 1:] - history_age[:, :-1]
        adjacent = history_mask[:, 1:] & history_mask[:, :-1]
        if bool(((age_diff < -1e-6) & adjacent).any()):
            raise ValueError("history must be ordered newest to oldest")

        if trajectory_mask is not None:
            if trajectory_mask.shape != trajectory.shape[:2] or trajectory_mask.dtype != torch.bool:
                raise ValueError("trajectory_mask must be bool [B,T]")
            if not bool(trajectory_mask.any(dim=1).all()):
                raise ValueError("every trajectory requires at least one valid query")

        age_features = self.age_encoder((history_age / self.history_window_s).clamp(0.0, 1.0).unsqueeze(-1))
        frame_ids = torch.arange(frames, device=points.device)
        frame_features = self.frame_embedding(frame_ids).unsqueeze(0) + age_features
        cloud = self.cloud_encoder(points / self.position_scale) + frame_features.unsqueeze(2)
        cloud = cloud.reshape(batch, frames * count, -1)
        token_mask = (point_mask & history_mask.unsqueeze(-1)).reshape(batch, frames * count)
        empty_frame = history_mask & ~point_mask.any(dim=2)
        empty_tokens = (self.empty_frame_token.view(1, 1, -1) + frame_features)
        cloud = torch.cat((cloud, empty_tokens), dim=1)
        token_mask = torch.cat((token_mask, empty_frame), dim=1)
        if not bool(token_mask.any(dim=1).all()):
            raise ValueError("each sample needs at least one observed history frame")

        scaled_trajectory = torch.cat((
            trajectory[..., 0:3] / self.position_scale,
            trajectory[..., 3:6] / self.velocity_scale,
            trajectory[..., 6:9] / self.acceleration_scale,
            trajectory[..., 9:10],
        ), dim=-1)
        query = self.traj_context(self.traj_encoder(scaled_trajectory),
                                  src_key_padding_mask=None if trajectory_mask is None else ~trajectory_mask)
        attended, _ = self.cross_attention(
            query, cloud, cloud, key_padding_mask=~token_mask, need_weights=False)
        return self.fuse(torch.cat((query, attended), dim=-1))

    def forward(self, trajectory: torch.Tensor, points: torch.Tensor,
                point_mask: torch.Tensor, history_age: torch.Tensor,
                history_mask: torch.Tensor) -> dict[str, torch.Tensor]:
        raw = self.constraint_head(self.encode(trajectory, points, point_mask, history_age, history_mask))
        normal = F.normalize(raw[..., 0:3], dim=-1, eps=1e-6)
        anchor_offset = self.max_anchor_offset * torch.tanh(raw[..., 3:6])
        anchor = trajectory[..., 0:3] + anchor_offset
        margin = self.min_margin + (self.max_margin - self.min_margin) * torch.sigmoid(raw[..., 6])
        active_probability = torch.sigmoid(raw[..., 7])
        return {"normal": normal, "anchor": anchor, "margin": margin,
                "active_probability": active_probability}


def constraint_penalty(position: torch.Tensor, normal: torch.Tensor,
                       anchor: torch.Tensor, margin: torch.Tensor,
                       active_probability: torch.Tensor, weight: float = 1.0,
                       temperature: float = 0.05) -> torch.Tensor:
    """Smooth differentiable penalty for violating predicted half-spaces.

    Returns a per-sample cost. During one L-BFGS inner solve, freeze normal,
    anchor, margin and weight; the derivative with respect to position then
    remains well-defined and can be chained through MINCO.
    """
    if temperature <= 0:
        raise ValueError("temperature must be positive")
    residual = ((position - anchor) * normal).sum(dim=-1) - margin
    violation = F.softplus(-residual / temperature) * temperature
    return float(weight) * active_probability * violation.square()


def supervised_constraint_loss(prediction: dict[str, torch.Tensor],
                                initial_position: torch.Tensor,
                                teacher_position: torch.Tensor,
                                target_normal: torch.Tensor,
                                target_anchor: torch.Tensor,
                                target_margin: torch.Tensor,
                                active: torch.Tensor,
                                temperature: float = 0.05,
                                initial_violation_target: float = 0.05,
                                teacher_safe_slack: float = 0.02) -> tuple[torch.Tensor, dict[str, torch.Tensor]]:
    """Supervise safe-side constraints from validated teacher trajectories.

    `active` masks trajectory samples for which an obstacle constraint is
    required. This is not a clearance-regression loss.
    """
    if active.dtype != torch.bool or active.shape != initial_position.shape[:2]:
        raise ValueError("active must be bool [B,T]")
    if temperature <= 0.0 or initial_violation_target < 0.0 or teacher_safe_slack < 0.0:
        raise ValueError("temperature must be positive and residual targets nonnegative")
    if not bool(active.any()):
        raise ValueError("batch has no active teacher constraints")
    m = active.to(initial_position.dtype)
    denom = m.sum().clamp_min(1.0)
    pred_n = prediction["normal"]
    # target_normal points from the obstacle toward the teacher's safe side.
    # Predicted half-space is n·(p-b) >= margin, so align n with that target.
    normal_loss = (1.0 - (pred_n * target_normal).sum(dim=-1)).clamp_min(0.0)
    anchor_loss = F.smooth_l1_loss(prediction["anchor"], target_anchor, reduction="none").mean(dim=-1)
    margin_loss = F.smooth_l1_loss(prediction["margin"], target_margin, reduction="none")
    initial_residual = ((initial_position - prediction["anchor"]) * pred_n).sum(dim=-1) - prediction["margin"]
    teacher_residual = ((teacher_position - prediction["anchor"]) * pred_n).sum(dim=-1) - prediction["margin"]
    # Active labels mean the initial trajectory needs to be pushed across this
    # separating plane. Minimize a hinge that places it at least
    # initial_violation_target metres on the violating side. A positive
    # initial_cost here would have the opposite effect: it would teach the
    # network to make the colliding initial path satisfy the constraint.
    initial_push = (F.relu(initial_residual + initial_violation_target).square() * m).sum() / denom
    # The independently validated teacher must stay on the permitted side.
    teacher_violation = (F.relu(teacher_safe_slack - teacher_residual).square() * m).sum() / denom
    # Active constraints are sparse along a trajectory. Reweight positives so
    # the trivial all-inactive prediction cannot dominate the objective.
    active_probability = prediction["active_probability"].clamp(1e-6, 1.0 - 1e-6)
    positive_weight = ((1.0 - m).sum() / m.sum().clamp_min(1.0)).clamp(1.0, 10.0)
    active_weights = torch.where(active, positive_weight, torch.ones_like(m))
    active_loss = (F.binary_cross_entropy(active_probability, m, reduction="none") * active_weights).sum() / active_weights.sum().clamp_min(1.0)
    total = normal_loss.mul(m).sum() / denom + anchor_loss.mul(m).sum() / denom + \
            margin_loss.mul(m).sum() / denom + active_loss + initial_push + 5.0 * teacher_violation
    return total, {"normal": normal_loss.mul(m).sum() / denom,
                   "anchor": anchor_loss.mul(m).sum() / denom,
                   "margin": margin_loss.mul(m).sum() / denom,
                   "active": active_loss,
                   "initial_push": initial_push,
                   "teacher_violation": teacher_violation}
