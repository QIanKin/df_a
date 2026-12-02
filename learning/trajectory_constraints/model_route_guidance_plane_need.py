"""Decide whether to emit a plane separately from ranking the plane slots."""
from __future__ import annotations

import torch

from .model_route_guidance_local import LocalRouteGuidanceNet


INDEPENDENT_PLANE_NEED_MODEL_CONTRACT = "trajectory_pointcloud_independent_plane_need_v1"


class IndependentPlaneNeedNet(LocalRouteGuidanceNet):
    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None,
                *, guide_proposer=None):
        inputs = (trajectory, points, point_mask, history_age, history_mask, trajectory_mask)
        prediction = (super().forward(*inputs) if guide_proposer is None else
                      super().forward(*inputs, guide_proposer=guide_proposer))
        scores = prediction["choice_plane_logits"]
        need = -prediction.pop("no_plane_logit")
        winner = scores.argmax(-1, keepdim=True)
        chosen = torch.arange(scores.shape[-1], device=scores.device) == winner
        prediction["plane_need_logit"] = need
        prediction["logits"] = torch.where(chosen & (need[..., None] > 0), need[..., None], -50.)
        return prediction
