"""Conditional Flow Matching for route proposals and proposal ranking."""
from __future__ import annotations

import torch
from torch import nn

from .model_route_guidance_plane_need import IndependentPlaneNeedNet


FLOW_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_flow_route_plane_need_v1"
FLOW_ROUTE_LOSS_CONTRACT = "masked_linear_flow_and_independent_plane_need_v1"
FLOW_RANKED_ROUTE_MODEL_CONTRACT = "trajectory_pointcloud_flow_ranked_routes_v1"
FLOW_RANKED_ROUTE_LOSS_CONTRACT = "masked_linear_flow_independent_plane_need_and_route_ranking_v1"


class FlowGuideHead(nn.Module):
    """Generate the eight pre-tanh guide residuals in four Euler steps."""

    def __init__(self, hidden: int, guide_points: int, steps: int):
        super().__init__()
        if not isinstance(steps, int) or not 1 <= steps <= 16:
            raise ValueError("flow_steps must be an integer from 1 to 16")
        self.steps = steps
        self.guide_points = guide_points
        width = 2 * hidden
        self.field = nn.Sequential(
            nn.Linear(hidden + 4 * guide_points + 1, width), nn.SiLU(),
            nn.Linear(width, width), nn.SiLU(), nn.Linear(width, 3 * guide_points),
        )
        # Use the same fixed noise for the jointly trained proposal and for
        # repeated online solves. The auxiliary flow loss still uses random noise.
        generator = torch.Generator().manual_seed(3520)
        self.register_buffer("proposal_noise", torch.randn(guide_points, 3, generator=generator))

    def velocity(self, context, positions, time, known):
        inputs = torch.cat((context, positions.flatten(-2), time, known.to(context.dtype)), dim=-1)
        return self.field(inputs).reshape_as(positions)

    def forward(self, context, initial_noise=None):
        noise = self.proposal_noise if initial_noise is None else initial_noise
        positions = noise.to(context).expand(*context.shape[:-1], -1, -1)
        known = torch.ones_like(positions[..., 0], dtype=torch.bool)
        for step in range(self.steps):
            time = context.new_full((*context.shape[:-1], 1), step / self.steps)
            positions = positions + self.velocity(context, positions, time, known) / self.steps
        return positions.flatten(-2)

    def matching_loss(self, context, target, known):
        # Missing waypoints follow a constant noise path and have zero loss.
        # The velocity field also sees which targets were observed.
        noise = torch.randn_like(target)
        time = torch.rand_like(context[..., :1])
        velocity = torch.where(known[..., None], target - noise, 0.)
        interpolated = noise + time[..., None] * velocity
        error = (self.velocity(context, interpolated, time, known) - velocity).square()
        return (error * known[..., None]).sum() / (3 * known.sum()).clamp_min(1)


class FlowMatchingRouteNet(IndependentPlaneNeedNet):
    """Reuse the complete route-to-plane path with a generative guide head."""

    def __init__(self, *, flow_steps: int = 4, candidate_quality: bool = False, **kwargs):
        super().__init__(**kwargs)
        self.guide_head = FlowGuideHead(self.guide_head.in_features, self.guide_points, flow_steps)
        self.candidate_quality_enabled = bool(candidate_quality)
        if self.candidate_quality_enabled:
            hidden = self.guide_head.field[0].in_features - 4 * self.guide_points - 1
            self.candidate_quality_head = nn.Sequential(
                nn.Linear(hidden + 3 * self.guide_points, hidden), nn.SiLU(),
                nn.Linear(hidden, 1),
            )
        # Match the online proposal bank: the familiar proposal first, then
        # three repeatable alternatives. This buffer is derived, not checkpoint state.
        generator = torch.Generator().manual_seed(741)
        alternatives = torch.randn(2, self.guide_points, 3, generator=generator)
        bank = torch.cat((self.guide_head.proposal_noise[None], alternatives), dim=0)
        self.register_buffer("candidate_noise_bank", bank, persistent=False)

    def _quality_logits(self, route_context, guides, progress, trajectory, trajectory_mask):
        batch = len(trajectory)
        indices = torch.arange(trajectory.shape[1], device=trajectory.device)
        last = indices.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(1)
        end = trajectory[torch.arange(batch, device=trajectory.device), last, :3]
        reference = torch.lerp(trajectory[:, None, :1, :3], end[:, None, None, :],
                               progress[..., None])
        normalized_deviation = ((guides - reference) / self.position_scale).clamp(-1., 1.)
        context = route_context.expand(-1, guides.shape[1], -1)
        features = torch.cat((context, normalized_deviation.flatten(-2)), dim=-1)
        return self.candidate_quality_head(features).squeeze(-1)

    def _candidate_guides(self, route_context, progress, trajectory, trajectory_mask, noises):
        batch = len(trajectory)
        count = len(noises)
        residual = self.guide_head(route_context.expand(-1, count, -1), noises)
        indices = torch.arange(trajectory.shape[1], device=trajectory.device)
        last = indices.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(1)
        end = trajectory[torch.arange(batch, device=trajectory.device), last, :3]
        reference = torch.lerp(trajectory[:, None, :1, :3], end[:, None, None, :],
                               progress[..., None])
        return reference + self.position_scale * torch.tanh(
            residual.reshape(batch, count, self.guide_points, 3))

    def _candidate_quality_loss(self, route_context, prediction, trajectory, trajectory_mask,
                                teacher_guide, teacher_guide_mask):
        # Rank only the small output head. The pretrained Flow field and plane
        # network are detached so adding ranking does not disturb their behavior.
        noises = self.candidate_noise_bank.to(route_context)
        with torch.no_grad():
            guides = self._candidate_guides(route_context.detach(),
                                             prediction["guide_progress"].detach()[:, :1].expand(
                                                 -1, len(noises), -1),
                                             trajectory, trajectory_mask, noises)
        scores = self._quality_logits(route_context.detach(), guides.detach(),
                                      prediction["guide_progress"].detach()[:, :1].expand(
                                          -1, len(noises), -1), trajectory, trajectory_mask)
        visible = teacher_guide_mask[:, 0]
        count = visible.sum(-1)
        eligible = count >= 2
        distances = (guides - teacher_guide[:, 0, None]).norm(dim=-1)
        errors = (distances * visible[:, None].to(distances.dtype)).sum(-1) / count[:, None].clamp_min(1)
        # Soft targets avoid pretending tiny differences between teacher-fit
        # candidates are meaningful route-quality distinctions.
        target = torch.softmax(-errors / 0.20, dim=-1)
        per_sample = -(target * torch.log_softmax(scores, dim=-1)).sum(-1)
        loss = (per_sample * eligible.to(per_sample.dtype)).sum() / eligible.sum().clamp_min(1)
        return scores, loss

    def propose_routes(self, trajectory, points, point_mask, history_age, history_mask,
                       trajectory_mask, *, initial_noises):
        """Encode one observation and decode separate planes for each fixed noise draw."""
        if (initial_noises.ndim != 3 or initial_noises.shape[1:] != (self.guide_points, 3)
                or not 1 <= initial_noises.shape[0] <= 3):
            raise ValueError("expected 1 to 3 Flow noises with one 3D vector per guide point")

        route_context = []

        def propose(context):
            route_context.append(context)
            return self.guide_head(context.expand(-1, len(initial_noises), -1), initial_noises)

        prediction = super().forward(trajectory, points, point_mask, history_age, history_mask,
                                     trajectory_mask, guide_proposer=propose)
        if self.candidate_quality_enabled:
            prediction["candidate_quality_logits"] = self._quality_logits(
                route_context[0], prediction["guide"], prediction["guide_progress"],
                trajectory, trajectory_mask)
        return prediction

    def forward(self, trajectory, points, point_mask, history_age, history_mask,
                trajectory_mask=None, *, teacher_guide=None, teacher_guide_mask=None):
        if teacher_guide is None and teacher_guide_mask is None:
            return super().forward(trajectory, points, point_mask, history_age, history_mask,
                                   trajectory_mask)
        if teacher_guide is None or teacher_guide_mask is None or trajectory_mask is None:
            raise ValueError("flow supervision requires waypoints, their mask and the trajectory mask")

        # Read the route token from the same pass that produces the proposal.
        # Teacher labels only enter the auxiliary loss, after all outputs used
        # by the plane decoder have already been computed.
        route_context = []

        def capture_route(_head, args):
            route_context.append(args[0])

        handle = self.guide_head.register_forward_pre_hook(capture_route)
        try:
            prediction = super().forward(trajectory, points, point_mask, history_age, history_mask,
                                         trajectory_mask)
        finally:
            handle.remove()
        if (teacher_guide.shape != prediction["guide"].shape or
                teacher_guide_mask.shape != teacher_guide.shape[:-1] or
                teacher_guide_mask.dtype != torch.bool):
            raise ValueError("invalid masked teacher guide shape")

        with torch.no_grad():
            indices = torch.arange(trajectory.shape[1], device=trajectory.device)
            last = indices.masked_fill(~trajectory_mask, -1).amax(-1).clamp_min(1)
            end = trajectory[torch.arange(len(trajectory), device=trajectory.device), last, :3]
            reference = torch.lerp(trajectory[:, None, :1, :3], end[:, None, None, :],
                                   prediction["guide_progress"][..., None])
            residual = torch.where(teacher_guide_mask[..., None], teacher_guide - reference, 0.)
            # Invert the unchanged bounded guide parameterization. Clipping
            # keeps the target finite for teacher offsets beyond its range.
            target = (residual / self.position_scale).clamp(-0.98, 0.98).atanh()
        prediction["flow_loss"] = self.guide_head.matching_loss(
            route_context[0], target, teacher_guide_mask)
        if self.candidate_quality_enabled:
            scores, ranking_loss = self._candidate_quality_loss(
                route_context[0], prediction, trajectory, trajectory_mask,
                teacher_guide, teacher_guide_mask)
            prediction["candidate_quality_logits"] = scores
            prediction["candidate_quality_loss"] = ranking_loss
            prediction["candidate_quality_eligible"] = teacher_guide_mask[:, 0].sum(-1) >= 2
        return prediction
