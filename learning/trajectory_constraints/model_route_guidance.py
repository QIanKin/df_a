"""Route-conditioned proposal head with the published V5 checkpoint source left intact."""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

from .model_guidance import GuidancePlaneNet


ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_route_conditioned_planes_v1"


class RouteGuidanceNet(GuidancePlaneNet):
    """Predict a route guide and its plane group using the V5 encoder.

    The pilot defaults to one route because the available audited labels
    identify one successful teacher route per state. A second route proposal
    must not be enabled until paired alternative-route labels are available.
    """

    def __init__(self, *, guide_points=8, num_routes=1, **kwargs):
        super().__init__(**kwargs)
        if guide_points < 2 or num_routes < 1:
            raise ValueError("at least two guide points and one route are required")
        self.guide_points = int(guide_points)
        self.num_routes = int(num_routes)
        hidden = self.constraint_head.in_features
        heads = self.cross_attention.num_heads
        self.route_queries = nn.Parameter(torch.empty(self.num_routes, hidden))
        nn.init.normal_(self.route_queries, std=hidden ** -0.5)
        self.route_attention = nn.MultiheadAttention(hidden, heads, batch_first=True)
        self.route_norm = nn.LayerNorm(hidden)
        self.guide_head = nn.Linear(hidden, self.guide_points * 3)
        self.guide_context = nn.Sequential(nn.Linear(3, hidden), nn.GELU())
        self.plane_norm = nn.LayerNorm(hidden)
        self.route_score = nn.Linear(hidden, 1)

    # Keep the inherited V5 neighborhood computation under the new model contract.
    def encode_guidance(self, trajectory, points, point_mask, history_age, history_mask,
                        trajectory_mask, *, return_neighbors=False):
        fused = self.encode(trajectory, points, point_mask, history_age,
                            history_mask, trajectory_mask)
        batch, frames, count, _ = points.shape
        flat_points = points.reshape(batch, frames * count, 3)
        flat_valid = (point_mask & history_mask.unsqueeze(-1)).reshape(batch, frames * count)
        flat_age = history_age.unsqueeze(-1).expand(batch, frames, count).reshape(batch, frames * count)
        delta = flat_points[:, None, :, :] - trajectory[:, :, None, :3]
        distance = delta.square().sum(-1).masked_fill(~flat_valid[:, None, :], float('inf'))
        neighbors = min(self.local_neighbors, frames * count)
        nearest_distances, indices = distance.topk(neighbors, dim=-1, largest=False, sorted=True)
        local_delta = torch.gather(delta, 2, indices.unsqueeze(-1).expand(-1, -1, -1, 3))
        age = torch.gather(flat_age[:, None, :].expand(-1, trajectory.shape[1], -1), 2, indices)
        valid = torch.gather(flat_valid[:, None, :].expand(-1, trajectory.shape[1], -1), 2, indices)
        local_input = torch.cat((local_delta / self.position_scale,
                                 (age / self.history_window_s).unsqueeze(-1)), dim=-1)
        local_encoded = self.local_encoder(local_input).masked_fill(
            ~valid.unsqueeze(-1), torch.finfo(local_input.dtype).min)
        context = local_encoded.max(dim=2).values
        context = torch.where(valid.any(dim=2, keepdim=True), context, torch.zeros_like(context))
        features = self.local_fuse(torch.cat((fused, context), dim=-1))
        if return_neighbors:
            return features, (local_delta, nearest_distances)
        return features

    def forward(self, trajectory, points, point_mask, history_age, history_mask,
                trajectory_mask=None):
        if trajectory_mask is None:
            trajectory_mask = torch.ones(trajectory.shape[:2], dtype=torch.bool, device=trajectory.device)
        features = self.encode_guidance(trajectory, points, point_mask, history_age,
                                        history_mask, trajectory_mask)
        batch, count, _ = features.shape
        route_queries = self.route_queries.unsqueeze(0).expand(batch, -1, -1)
        route_context, _ = self.route_attention(route_queries, features, features,
                                                key_padding_mask=~trajectory_mask, need_weights=False)
        route_context = self.route_norm(route_queries + route_context)
        # Ordered waypoints describe one route in the same frame as the query
        # positions. The plane decoder reads their local displacement.
        indices = torch.arange(count, device=trajectory.device)
        end_indices = indices.masked_fill(~trajectory_mask, -1).amax(-1)
        start = trajectory[:, :1, :3]
        end = trajectory[torch.arange(batch, device=trajectory.device), end_indices, :3].unsqueeze(1)
        fractions = torch.linspace(0., 1., self.guide_points, dtype=trajectory.dtype,
                                   device=trajectory.device).reshape(1, -1, 1)
        reference = torch.lerp(start, end, fractions)
        guide = reference[:, None] + self.position_scale * torch.tanh(
            self.guide_head(route_context).reshape(batch, self.num_routes, self.guide_points, 3))
        delta = guide[:, :, None, :, :] - trajectory[:, None, :, None, :3]
        weights = (-delta.square().sum(-1)).softmax(dim=-1)
        guide_offset = (weights.unsqueeze(-1) * delta).sum(dim=-2)
        conditioned = self.plane_norm(features[:, None] + route_context[:, :, None] +
                                      self.guide_context(guide_offset / self.position_scale))
        raw = self.constraint_head(conditioned).reshape(batch, self.num_routes, count, self.max_planes, 5)
        direction = F.normalize(raw[..., :3], dim=-1, eps=1e-6)
        offset = self.max_plane_offset_m * torch.tanh(raw[..., 3])
        base = trajectory[:, None, :, None, :3] + direction * offset.unsqueeze(-1)
        return {'guide': guide, 'route_logits': self.route_score(route_context).squeeze(-1),
                'direction': direction, 'offset_at_query': offset, 'base': base,
                'logits': raw[..., 4]}
