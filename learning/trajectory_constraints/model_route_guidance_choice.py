"""One-route pilot with a learned choice between no plane and one plane."""
from __future__ import annotations

import torch
from torch import nn

from .model_route_guidance_span import SpanRouteGuidanceNet


CHOICE_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_ordered_plane_choice_v4"


def select_plane_logits(plane_logits, no_plane_logit):
    """Map one categorical choice to the existing per-plane wire format."""
    best, index = plane_logits.max(dim=-1, keepdim=True)
    margin = best - no_plane_logit.unsqueeze(-1)
    chosen = (torch.arange(plane_logits.shape[-1], device=plane_logits.device) == index) & (margin > 0)
    return torch.where(chosen, margin, -50.)


class ChoiceRouteGuidanceNet(SpanRouteGuidanceNet):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.no_plane_head = nn.Linear(self.max_planes + 1, 1)
        nn.init.zeros_(self.no_plane_head.weight)
        nn.init.zeros_(self.no_plane_head.bias)

    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None):
        prediction = super().forward(trajectory, points, point_mask, history_age, history_mask, trajectory_mask)
        route = prediction["route_logits"][..., None, None].expand_as(prediction["logits"][..., :1])
        inputs = torch.cat((prediction["offset_at_query"] / self.max_plane_offset_m, route), dim=-1)
        no_plane = self.no_plane_head(inputs).squeeze(-1)
        prediction["choice_plane_logits"] = prediction["logits"]
        prediction["no_plane_logit"] = no_plane
        prediction["logits"] = select_plane_logits(prediction["choice_plane_logits"], no_plane)
        return prediction
