"""Use the learned guide span to localize one route's plane predictions."""
from __future__ import annotations

import torch

from .model_route_guidance_ordered import OrderedRouteGuidanceNet


SPAN_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_ordered_plane_span_v3"


class SpanRouteGuidanceNet(OrderedRouteGuidanceNet):
    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None):
        prediction = super().forward(trajectory, points, point_mask, history_age, history_mask, trajectory_mask)
        index = torch.arange(trajectory.shape[1], device=trajectory.device)
        last = (index[-1] if trajectory_mask is None else
                index.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(1)[:, None, None])
        # The ordered network predicts its own source-trajectory interval.
        # Leave one query of tolerance at each end for approximate guide
        # alignment. Outside the interval, progressively lower slot scores.
        # Supervise the bounds directly rather than letting slot classification
        # train the route head to expand the interval to all queries.
        bounds = prediction["guide_progress"][..., [0, -1]].detach() * last
        distance = torch.maximum(bounds[..., :1] - index, index - bounds[..., 1:])
        prediction["logits"] = prediction["logits"] - (distance - 1.).clamp_min(0.)[..., None]
        return prediction
