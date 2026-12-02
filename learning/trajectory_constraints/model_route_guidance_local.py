"""Score one-route MOCHA planes using observations near each query."""
from __future__ import annotations

import torch
from torch import nn

from .model_route_guidance_bounds import BoundsRouteGuidanceNet
from .model_route_guidance_choice import select_plane_logits


LOCAL_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_local_plane_choice_v1"


class LocalRouteGuidanceNet(BoundsRouteGuidanceNet):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.local_plane_score = nn.Sequential(nn.Linear(11, 16), nn.GELU(), nn.Linear(16, 1))
        self.local_no_plane_score = nn.Sequential(nn.Linear(8, 16), nn.GELU(), nn.Linear(16, 1))
        self.share_local_neighbors = False

    def forward(self, trajectory, points, point_mask, history_age, history_mask, trajectory_mask=None,
                *, guide_proposer=None):
        inputs = (trajectory, points, point_mask, history_age, history_mask, trajectory_mask)
        if guide_proposer is not None:
            prediction = super().forward(*inputs, return_neighbors=self.share_local_neighbors,
                                         guide_proposer=guide_proposer)
        elif self.share_local_neighbors:
            prediction = super().forward(*inputs, return_neighbors=True)
        else:
            prediction = super().forward(*inputs)

        batch = len(points)
        if self.share_local_neighbors:
            neighbors, distances_sq = prediction.pop("local_neighbors")
        else:
            cloud = points.flatten(1, 2)
            valid = (point_mask & history_mask[..., None]).flatten(1, 2)
            relative = cloud[:, None, :, :] - trajectory[:, :, None, :3]
            distances_sq = relative.square().sum(-1).masked_fill(~valid[:, None, :], float("inf"))
            distances_sq, indices = distances_sq.topk(min(self.local_neighbors, cloud.shape[1]), dim=-1,
                                                     largest=False)
            neighbors = relative.gather(2, indices[..., None].expand(-1, -1, -1, 3))
        observed = distances_sq.isfinite()
        neighbors = neighbors.masked_fill(~observed[..., None], 0.)
        weights = torch.reciprocal(1. + distances_sq)
        weights = weights / weights.sum(-1, keepdim=True).clamp_min(1e-6)
        mean_delta = (weights[..., None] * neighbors).sum(-2)
        nearest_delta = neighbors[:, :, 0]
        distance = nearest_delta.norm(dim=-1, keepdim=True)
        context = torch.cat((nearest_delta, mean_delta, distance,
                             observed.any(-1, keepdim=True).to(distance.dtype)), dim=-1)
        # Bound meter-valued inputs smoothly, while keeping the sign of the
        # nearest return and of its distance relative to the candidate plane.
        context = context / (1. + context.abs())

        signed = (neighbors[:, None] @ prediction["direction"].transpose(-1, -2)
                  - prediction["offset_at_query"].unsqueeze(-2))
        signed = signed / (1. + signed.abs())
        signed_mean = (weights[:, None, :, :, None] * signed).sum(-2)
        signed_spread = (weights[:, None, :, :, None] *
                         (signed - signed_mean.unsqueeze(-2)).square()).sum(-2)
        signed_nearest = signed[..., 0, :].masked_fill(~observed[:, None, :, :1], 0.)
        plane_context = torch.stack((signed_nearest, signed_mean, signed_spread), dim=-1)
        query_context = context.reshape(batch, 1, trajectory.shape[1], 1, -1)
        query_context = query_context.expand(*plane_context.shape[:-1], -1)
        evidence = torch.cat((query_context, plane_context), dim=-1)
        prediction["choice_plane_logits"] = (
            prediction["choice_plane_logits"] + self.local_plane_score(evidence).squeeze(-1))
        prediction["no_plane_logit"] = (
            prediction["no_plane_logit"] + self.local_no_plane_score(context).transpose(1, 2))
        prediction["logits"] = select_plane_logits(prediction["choice_plane_logits"],
                                                   prediction["no_plane_logit"])
        return prediction
