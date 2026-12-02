"""One route with ordered links between its guide and source trajectory queries."""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

from .model_route_guidance import RouteGuidanceNet


ORDERED_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_ordered_route_planes_v2"
ORDERED_PROGRESS_CONTRACT = "native_astar_query_interval_progress_v1"


def ordered_guide_context(guide, guide_progress, query_position, query_progress, position_scale):
    """Read the segment at this source query's progress, preserving travel direction."""
    progress = query_progress[:, None, :].expand(-1, guide.shape[1], -1)
    clipped = torch.maximum(torch.minimum(progress, guide_progress[..., -1:]), guide_progress[..., :1])
    segment = (torch.searchsorted(guide_progress.contiguous(), clipped.contiguous(), right=True) - 1
               ).clamp(0, guide.shape[-2] - 2)
    left = torch.gather(guide_progress, -1, segment)
    right = torch.gather(guide_progress, -1, segment + 1)
    a = torch.gather(guide, -2, segment[..., None].expand(-1, -1, -1, 3))
    b = torch.gather(guide, -2, (segment + 1)[..., None].expand(-1, -1, -1, 3))
    fraction = ((clipped - left) / (right - left).clamp_min(1e-6))[..., None]
    offset = (torch.lerp(a, b, fraction) - query_position[:, None]) / position_scale
    tangent = F.normalize(b - a, dim=-1, eps=1e-6)
    return torch.cat((offset, tangent, (progress - clipped)[..., None]), dim=-1)


class OrderedRouteGuidanceNet(RouteGuidanceNet):
    def __init__(self, *, guide_points=8, num_routes=1, **kwargs):
        if num_routes != 1:
            raise ValueError("the ordered-route pilot supervises one teacher route")
        super().__init__(guide_points=guide_points, num_routes=num_routes, **kwargs)
        hidden = self.constraint_head.in_features
        self.guide_progress_head = nn.Linear(hidden, self.guide_points + 1)
        self.guide_context = nn.Sequential(nn.Linear(7, hidden), nn.GELU())

    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None):
        if trajectory_mask is None:
            trajectory_mask = torch.ones(trajectory.shape[:2], dtype=torch.bool, device=trajectory.device)
        features = self.encode_guidance(trajectory, points, point_mask, history_age, history_mask, trajectory_mask)
        batch, count, _ = features.shape
        queries = self.route_queries.unsqueeze(0).expand(batch, -1, -1)
        route, _ = self.route_attention(queries, features, features,
                                        key_padding_mask=~trajectory_mask, need_weights=False)
        route = self.route_norm(queries + route)

        # G + 1 positive gaps place G knots strictly between the boundaries.
        gaps = F.softplus(self.guide_progress_head(route)) + 1e-3
        progress = gaps.cumsum(-1)[..., :-1] / gaps.sum(-1, keepdim=True)
        indices = torch.arange(count, device=trajectory.device)
        last = indices.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(0)
        query_progress = (indices[None, :] / last[:, None].clamp_min(1)).clamp_max(1)
        reference = torch.lerp(trajectory[:, :1, :3][:, None],
                               trajectory[torch.arange(batch, device=trajectory.device), last, :3][:, None, None],
                               progress[..., None])
        guide = reference + self.position_scale * torch.tanh(
            self.guide_head(route).reshape(batch, 1, self.guide_points, 3))
        local = ordered_guide_context(guide, progress, trajectory[..., :3], query_progress, self.position_scale)
        fused = self.plane_norm(features[:, None] + route[:, :, None] + self.guide_context(local))
        raw = self.constraint_head(fused).reshape(batch, 1, count, self.max_planes, 5)
        direction = F.normalize(raw[..., :3], dim=-1, eps=1e-6)
        offset = self.max_plane_offset_m * torch.tanh(raw[..., 3])
        return {"guide": guide, "guide_progress": progress, "route_logits": self.route_score(route).squeeze(-1),
                "direction": direction, "offset_at_query": offset,
                "base": trajectory[:, None, :, None, :3] + direction * offset[..., None],
                "logits": raw[..., 4]}
