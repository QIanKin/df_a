"""One-route plane choice with separately supervised source-query bounds."""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

from .model_route_guidance_choice import ChoiceRouteGuidanceNet, select_plane_logits
from .model_route_guidance_ordered import ordered_guide_context


BOUNDS_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_ordered_plane_choice_bounds_v1"
ROUTE_BOUNDS_CONTRACT = "native_astar_entry_exit_queries_v1"


class BoundsRouteGuidanceNet(ChoiceRouteGuidanceNet):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.route_bounds_head = nn.Linear(self.constraint_head.in_features, 2)

    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None,
                *, return_neighbors=False, guide_proposer=None):
        batch, count, _ = trajectory.shape
        if trajectory_mask is None:
            trajectory_mask = torch.ones((batch, count), dtype=torch.bool, device=trajectory.device)
        encoded = self.encode_guidance(trajectory, points, point_mask, history_age, history_mask,
                                       trajectory_mask, return_neighbors=return_neighbors)
        features = encoded[0] if return_neighbors else encoded
        queries = self.route_queries.unsqueeze(0).expand(batch, -1, -1)
        route, _ = self.route_attention(queries, features, features,
                                        key_padding_mask=~trajectory_mask, need_weights=False)
        route = self.route_norm(queries + route)

        # Entry/exit describe the archived source-query interval. The eight
        # waypoint progress values separately align the spatial guide.
        entry, remaining = self.route_bounds_head(route).sigmoid().unbind(-1)
        bounds = torch.stack((entry, entry + (1. - entry) * remaining), dim=-1)
        gaps = F.softplus(self.guide_progress_head(route)) + 1e-3
        progress = gaps.cumsum(-1)[..., :-1] / gaps.sum(-1, keepdim=True)
        indices = torch.arange(count, device=trajectory.device)
        last = indices.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(1)
        query_progress = (indices[None, :] / last[:, None]).clamp_max(1)
        reference = torch.lerp(trajectory[:, None, :1, :3],
                               trajectory[torch.arange(batch, device=trajectory.device), last, :3][:, None, None],
                               progress[..., None])
        residual = self.guide_head(route) if guide_proposer is None else guide_proposer(route)
        proposals = residual.shape[1]
        bounds = bounds.expand(-1, proposals, -1)
        progress = progress.expand(-1, proposals, -1)
        guide = reference + self.position_scale * torch.tanh(
            residual.reshape(batch, proposals, self.guide_points, 3))
        local = ordered_guide_context(guide, progress, trajectory[..., :3], query_progress, self.position_scale)
        fused = self.plane_norm(features[:, None] + route[:, :, None] + self.guide_context(local))
        raw = self.constraint_head(fused).reshape(batch, proposals, count, self.max_planes, 5)
        direction = F.normalize(raw[..., :3], dim=-1, eps=1e-6)
        offset = self.max_plane_offset_m * torch.tanh(raw[..., 3])

        # Direct supervision trains the bounds head, independently of plane
        # classification. Keep the existing one-query soft tolerance.
        interval = bounds.detach() * last[:, None, None]
        distance = torch.maximum(interval[..., :1] - indices, indices - interval[..., 1:])
        choice = raw[..., 4] - (distance - 1.).clamp_min(0.)[..., None]
        route_logits = self.route_score(route).squeeze(-1).expand(-1, proposals)
        route_feature = route_logits[..., None, None].expand_as(choice[..., :1])
        no_plane = self.no_plane_head(torch.cat((offset / self.max_plane_offset_m, route_feature),
                                                dim=-1)).squeeze(-1)
        prediction = {"guide": guide, "guide_progress": progress, "route_bounds": bounds,
                      "route_logits": route_logits, "direction": direction, "offset_at_query": offset,
                      "base": trajectory[:, None, :, None, :3] + direction * offset[..., None],
                      "choice_plane_logits": choice, "no_plane_logit": no_plane}
        if return_neighbors:
            prediction["local_neighbors"] = encoded[1]
        else:
            prediction["logits"] = select_plane_logits(choice, no_plane)
        return prediction
