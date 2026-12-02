"""Optimizer-plane supervision, with no learned UNKNOWN/free-space class.

Labels are requests for optimizer guidance. Their completeness and availability
are separate from sensor visibility and physical collision acceptance. This
new loss is deliberately independent of the schema-3/4 three-state losses.
"""
from __future__ import annotations

import math

import torch
from torch.nn import functional as F

LOSS_CONTRACT = "masked_balanced_optimizer_guidance_planes_v1"
FIXED_DENOMINATOR_LOSS_CONTRACT = "masked_balanced_optimizer_guidance_planes_fixed_denominator_v2"
PLANE_NORMAL_TOLERANCE_DEG = 30
PLANE_OFFSET_TOLERANCE_M = .20
PLANE_NORMAL_COSINE = math.cos(math.radians(PLANE_NORMAL_TOLERANCE_DEG))


def no_plane_choice_loss(plane_logits, no_plane_logit):
    return F.softplus(plane_logits.logsumexp(dim=-1) - no_plane_logit).mean()


def guidance_supervision_loss(prediction, position, target_direction, target_base,
                              plane_label_mask, query_mask,
                              guidance_needed_target, guidance_label_mask,
                              guidance_set_complete, *, offset_scale_m=1.,
                              positive_weight=1., mocha_push_margin_m=None,
                              compatible_plane_choice=False,
                              fixed_denominator=False):
    """Match reliable planes; supervise negatives only for complete sets.

    Unlabelled queries have zero output gradient. A partial positive teaches
    its matched slots without penalizing unmatched slots. Negative queries
    mean 'no extra plane for this teacher input', never 'verified free space'.
    Extra legacy ``state_logits`` outputs, if supplied in a diagnostic, are
    intentionally ignored and must not be used as visibility supervision.
    """
    logits = prediction["logits"]
    no_plane_logit = prediction.get("no_plane_logit")
    plane_need_logit = prediction.get("plane_need_logit")
    shape = logits.shape[:2]
    if (logits.ndim != 3 or position.shape != shape + (3,) or
            any(t.shape != shape for t in (query_mask, guidance_needed_target,
                                          guidance_label_mask, guidance_set_complete)) or
            any(t.dtype != torch.bool for t in (query_mask, plane_label_mask,
                                               guidance_label_mask, guidance_set_complete)) or
            plane_label_mask.shape != logits.shape):
        raise ValueError("invalid guidance tensors or masks")
    if guidance_needed_target.dtype not in (torch.int8, torch.int16, torch.int32, torch.int64):
        raise ValueError("guidance target must be an integer annotation")
    if bool(((guidance_needed_target != 0) & (guidance_needed_target != 1)).any()):
        raise ValueError("guidance targets are only 0/1; missing labels use a mask")
    if bool((guidance_label_mask & ~query_mask).any()):
        raise ValueError("padded query contains guidance supervision")
    if bool((plane_label_mask & ~guidance_label_mask.unsqueeze(-1)).any()):
        raise ValueError("a labelled plane requires a supervised guidance query")
    if bool((guidance_set_complete & ~guidance_label_mask).any()):
        raise ValueError("completeness requires a supervised guidance query")
    has_plane = plane_label_mask.any(-1)
    positive = guidance_label_mask & (guidance_needed_target == 1)
    negative = guidance_label_mask & (guidance_needed_target == 0)
    if bool((positive & ~has_plane).any()) or bool((negative & has_plane).any()):
        raise ValueError("guidance target contradicts its positive plane labels")
    if bool((negative & ~guidance_set_complete).any()):
        raise ValueError("a no-constraint negative requires an explicit complete set")
    direction, base = prediction['direction'], prediction['base']
    if (direction.shape != logits.shape + (3,) or base.shape != direction.shape or
            target_direction.shape != direction.shape or target_base.shape != base.shape):
        raise ValueError('invalid guidance plane geometry shapes')
    if (not math.isfinite(offset_scale_m) or offset_scale_m <= 0 or
            not math.isfinite(positive_weight) or positive_weight <= 0):
        raise ValueError('loss scales must be finite and positive')
    if mocha_push_margin_m is not None and (
            not math.isfinite(mocha_push_margin_m) or mocha_push_margin_m < 0):
        raise ValueError('MOCHA cost margin must be finite and nonnegative')
    if not all(bool(torch.isfinite(x).all()) for x in
               (logits, direction, base, position, target_direction, target_base)):
        raise ValueError('nonfinite guidance geometry')
    decision_logit = plane_need_logit if plane_need_logit is not None else no_plane_logit
    if decision_logit is not None and (decision_logit.shape != shape or
            not bool(torch.isfinite(decision_logit).all()) or bool((plane_label_mask.sum(-1) > 1).any())):
        raise ValueError("plane-choice supervision requires finite scores and at most one teacher plane per query")
    if compatible_plane_choice and decision_logit is None:
        raise ValueError("compatible plane choice requires a categorical plane head")
    if bool((torch.abs(direction.norm(dim=-1) - 1.) > 1e-4).any()):
        raise ValueError('predicted directions must be unit vectors')
    if bool(plane_label_mask.any()) and bool((torch.abs(
            target_direction[plane_label_mask].norm(dim=-1) - 1.) > 1e-4).any()):
        raise ValueError('labelled directions must be unit vectors')

    matched = torch.zeros_like(plane_label_mask)
    acceptable = torch.zeros_like(matched) if compatible_plane_choice else matched
    geometry = []
    for b, q in positive.nonzero(as_tuple=False).tolist():
        gt_n = target_direction[b, q][plane_label_mask[b, q]]
        gt_b = target_base[b, q][plane_label_mask[b, q]]
        pn, pb = direction[b, q], base[b, q]
        cosine = pn @ gt_n.T
        angular = (1. - cosine).clamp_min(0.)
        po = ((pb - position[b, q]) * pn).sum(-1)
        go = ((gt_b - position[b, q]) * gt_n).sum(-1)
        offset_error = (po[:, None] - go[None, :]).abs()
        cost = angular + offset_error / offset_scale_m
        if len(gt_n) == 1:
            if compatible_plane_choice:
                # Match the validation decision in both dimensions. If no
                # slot meets both tolerances, regress the closest one.
                joint_error = torch.maximum(angular[:, 0] / (1. - PLANE_NORMAL_COSINE),
                                            offset_error[:, 0] / PLANE_OFFSET_TOLERANCE_M)
                rows = joint_error.argmin().reshape(1)
                acceptable[b, q] = ((cosine[:, 0] >= PLANE_NORMAL_COSINE) &
                                    (offset_error[:, 0] <= PLANE_OFFSET_TOLERANCE_M))
                if plane_need_logit is None:
                    acceptable[b, q, rows] = True
            else:
                rows = cost[:, 0].argmin().reshape(1)
            cols = torch.zeros(1, dtype=torch.long, device=logits.device)
        else:
            from scipy.optimize import linear_sum_assignment
            r, c = linear_sum_assignment(cost.detach().cpu().numpy())
            rows = torch.as_tensor(r, dtype=torch.long, device=logits.device)
            cols = torch.as_tensor(c, dtype=torch.long, device=logits.device)
        matched[b, q, rows] = True
        matched_cost = cost[rows, cols].mean()
        if mocha_push_margin_m is not None:
            # MOCHA's hard obstacle gradient points against the normal and has
            # magnitude proportional to squared positive penetration. Use its
            # square-root magnitude to keep large offsets in metres and retain
            # the sign of the descent direction. Keep the offset loss above so a
            # still-inactive prediction also gets a gradient.
            pred_push = (po[rows] + mocha_push_margin_m).clamp_min(0.)[:, None] * pn[rows]
            goal_push = (go[cols] + mocha_push_margin_m).clamp_min(0.)[:, None] * gt_n[cols]
            matched_cost = matched_cost + F.smooth_l1_loss(
                pred_push, goal_push, beta=.1, reduction="none").sum(-1).mean()
        geometry.append(matched_cost)
    unmatched_negative = guidance_set_complete.unsqueeze(-1).expand_as(matched) & ~matched
    zero = logits.sum() * 0.
    if plane_need_logit is not None:
        # Both classes get a separate mean so long verified no-plane spans
        # cannot overwhelm the scarce positive queries.
        positive_bce = F.softplus(-plane_need_logit[positive]).mean() if bool(positive.any()) else zero
        negative_bce = F.softplus(plane_need_logit[negative]).mean() if bool(negative.any()) else zero
        # Only rank when the query has a complete label and at least one
        # compatible and one incompatible candidate. Geometry still learns
        # from the nearest slot at queries with no compatible candidate.
        rank_queries = positive & guidance_set_complete & acceptable.any(-1) & (~acceptable).any(-1)
        slots = logits[rank_queries]
        allowed = acceptable[rank_queries]
        preferred = slots.masked_fill(~allowed, float("-inf")).amax(-1)
        competitors = slots.masked_fill(allowed, float("-inf")).logsumexp(-1)
        ranking = F.softplus(competitors - preferred)
        ranking_loss = ranking.mean() if ranking.numel() else zero
        plane = torch.stack(geometry).mean() if geometry else zero
        classification = (positive_weight * positive_bce + negative_bce) / (positive_weight + 1.)
        return classification + ranking_loss + plane, {
            "classification": classification, "plane": plane, "ranking": ranking_loss,
            "positive_queries": int(positive.sum()), "negative_queries": int(negative.sum()),
            "ranked_queries": int(rank_queries.sum()),
        }
    if no_plane_logit is None:
        positive_bce = F.softplus(-logits[matched]).mean() if bool(matched.any()) else zero
        negative_bce = F.softplus(logits[unmatched_negative]).mean() if bool(unmatched_negative.any()) else zero
        negative_count = int(unmatched_negative.any())
    else:
        no_plane = no_plane_logit[positive]
        slots = logits[positive]
        if compatible_plane_choice:
            # Deployment selects the highest single slot. Reward the best
            # compatible score; other compatible slots do not compete with it.
            allowed = acceptable[positive]
            selected = slots.masked_fill(~allowed, float("-inf")).amax(-1)
            competitors = torch.cat((no_plane[:, None], slots.masked_fill(allowed, float("-inf"))), dim=-1)
            complete_loss = F.softplus(competitors.logsumexp(-1) - selected)
        else:
            selected = logits[matched]
            complete_loss = torch.cat((no_plane[:, None], slots), dim=-1).logsumexp(-1) - selected
        complete_positive = guidance_set_complete[positive]
        # An incomplete positive teaches that the matched plane outranks
        # "none", without assigning the other candidates negative labels.
        known = torch.where(complete_positive, complete_loss, F.softplus(no_plane - selected))
        positive_bce = known.mean() if known.numel() else zero
        negative_bce = no_plane_choice_loss(logits[negative], no_plane_logit[negative]) if bool(negative.any()) else zero
        negative_count = int(negative.any())
    # Keep the much more numerous negative slots from drowning sparse useful
    # proposals. This changes only the new loss, not either legacy trainer.
    groups = int(matched.any()) + negative_count
    if fixed_denominator:
        # A batch-independent denominator: each positive query contributes its
        # own supervised terms and each complete negative query one term, so a
        # deterministic validation pass yields a comparable number every epoch.
        # The legacy per-group mean remains the default for the V5 trainer.
        positive_terms = int(positive.sum())
        negative_terms = int(negative.sum()) if no_plane_logit is not None else int(unmatched_negative.any(-1).sum())
        positive_sum = known.sum() if no_plane_logit is not None else (
            F.softplus(-logits[matched]).sum() if bool(matched.any()) else zero)
        negative_sum = (F.softplus(logits[negative].logsumexp(-1) - no_plane_logit[negative]).sum()
                        if no_plane_logit is not None and bool(negative.any()) else
                        F.softplus(logits[unmatched_negative]).sum() if bool(unmatched_negative.any()) else zero)
        denominator = max(positive_terms + negative_terms, 1)
        classification = (positive_weight * positive_sum + negative_sum) / denominator
        plane = torch.stack(geometry).sum() / denominator if geometry else zero
    else:
        classification = (positive_weight * positive_bce + negative_bce) / max(groups, 1)
        plane = torch.stack(geometry).mean() if geometry else zero
    return classification + plane, {"classification": classification, "plane": plane,
                  "positive_classification": positive_bce,
                  "negative_classification": negative_bce,
                  "matched_positives": int(matched.sum().item()),
                  "negative_slots": int(unmatched_negative.sum().item()),
                  "supervised_slots": int((matched | unmatched_negative).sum().item()),
                  "plane_supervised_queries": len(geometry),
                  "guidance_supervised_queries": int(guidance_label_mask.sum().item()),
                  "positive_queries": int(positive.sum().item()),
                  "negative_queries": int(negative.sum().item()),
                  "unlabelled_queries": int((query_mask & ~guidance_label_mask).sum().item())}
