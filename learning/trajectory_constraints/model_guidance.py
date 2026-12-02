"""Trajectory/point-cloud encoder with an optimizer-guidance-only plane head.

Output slots encode direction, signed plane offset at the source query, and
activation. No output class claims visibility or physical free space. This is
a new architecture contract and does not load schema-3/4 checkpoints.
"""
from __future__ import annotations

import math

import torch
from torch import nn
from torch.nn import functional as F

from .model import TrajectoryConstraintNet

MODEL_CONTRACT = "trajectory_pointcloud_guidance_planes_v1"


class GuidancePlaneNet(TrajectoryConstraintNet):
    def __init__(self, max_planes=8, local_neighbors=24, max_plane_offset_m=2., **kwargs):
        super().__init__(**kwargs)
        if max_planes < 1 or local_neighbors < 1:
            raise ValueError('plane slots and local neighbor count must be positive')
        if not math.isfinite(max_plane_offset_m) or max_plane_offset_m <= 0:
            raise ValueError('plane offset range must be finite and positive')
        hidden = self.constraint_head.in_features
        self.max_planes = int(max_planes)
        self.local_neighbors = int(local_neighbors)
        self.max_plane_offset_m = float(max_plane_offset_m)
        self.local_encoder = nn.Sequential(nn.Linear(4, hidden), nn.GELU(),
                                           nn.Linear(hidden, hidden), nn.GELU())
        self.local_fuse = nn.Sequential(nn.LayerNorm(2 * hidden),
                                       nn.Linear(2 * hidden, hidden), nn.GELU())
        self.constraint_head = nn.Linear(hidden, self.max_planes * 5)

    def forward(self, trajectory, points, point_mask, history_age, history_mask,
                trajectory_mask=None):
        fused = self.encode(trajectory, points, point_mask, history_age,
                            history_mask, trajectory_mask)
        batch, frames, count, _ = points.shape
        flat_points = points.reshape(batch, frames * count, 3)
        flat_valid = (point_mask & history_mask.unsqueeze(-1)).reshape(batch, frames * count)
        flat_age = history_age.unsqueeze(-1).expand(batch, frames, count).reshape(batch, frames * count)
        delta = flat_points[:, None, :, :] - trajectory[:, :, None, :3]
        distance = delta.square().sum(-1).masked_fill(~flat_valid[:, None, :], float('inf'))
        neighbors = min(self.local_neighbors, frames * count)
        indices = distance.topk(neighbors, dim=-1, largest=False, sorted=True).indices
        local_delta = torch.gather(delta, 2, indices.unsqueeze(-1).expand(-1, -1, -1, 3))
        age = torch.gather(flat_age[:, None, :].expand(-1, trajectory.shape[1], -1), 2, indices)
        valid = torch.gather(flat_valid[:, None, :].expand(-1, trajectory.shape[1], -1), 2, indices)
        local_input = torch.cat((local_delta / self.position_scale,
                                 (age / self.history_window_s).unsqueeze(-1)), dim=-1)
        local_encoded = self.local_encoder(local_input).masked_fill(
            ~valid.unsqueeze(-1), torch.finfo(local_input.dtype).min)
        context = local_encoded.max(dim=2).values
        context = torch.where(valid.any(dim=2, keepdim=True), context, torch.zeros_like(context))
        raw = self.constraint_head(self.local_fuse(torch.cat((fused, context), dim=-1)))
        raw = raw.reshape(*trajectory.shape[:2], self.max_planes, 5)
        direction = F.normalize(raw[..., :3], dim=-1, eps=1e-6)
        offset = self.max_plane_offset_m * torch.tanh(raw[..., 3])
        # All bases on this plane are equivalent. Choose its normal projection
        # from the source query instead of learning arbitrary tangential XYZ.
        # This offset excludes MOCHA's separately configured hard clearance.
        base = trajectory[..., None, :3] + direction * offset.unsqueeze(-1)
        return {'direction': direction, 'offset_at_query': offset,
                'base': base, 'logits': raw[..., 4]}
