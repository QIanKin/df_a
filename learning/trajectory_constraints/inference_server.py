"""Serve learned optimizer plane proposals to the ROS planner.

The request uses DFN3. DFO6 adds one route score and eight guide points to
the plane response. Run this on
the host reachable from the ROS container, binding only the Docker bridge IP.
This process proposes optimizer planes; it does not certify trajectory safety.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import socket
import struct
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import torch

from .model_guidance import MODEL_CONTRACT, GuidancePlaneNet
from .model_route_guidance import ROUTE_MODEL_CONTRACT, RouteGuidanceNet
from .model_route_guidance_ordered import (ORDERED_PROGRESS_CONTRACT, ORDERED_ROUTE_MODEL_CONTRACT,
                                           OrderedRouteGuidanceNet)
from .model_route_guidance_span import SPAN_ROUTE_MODEL_CONTRACT, SpanRouteGuidanceNet
from .model_route_guidance_choice import CHOICE_ROUTE_MODEL_CONTRACT, ChoiceRouteGuidanceNet
from .model_route_guidance_bounds import BOUNDS_ROUTE_MODEL_CONTRACT, ROUTE_BOUNDS_CONTRACT, BoundsRouteGuidanceNet
from .model_route_guidance_local import LOCAL_ROUTE_MODEL_CONTRACT, LocalRouteGuidanceNet
from .model_route_guidance_plane_need import INDEPENDENT_PLANE_NEED_MODEL_CONTRACT, IndependentPlaneNeedNet
from .model_route_guidance_flow import (FLOW_RANKED_ROUTE_LOSS_CONTRACT,
                                        FLOW_RANKED_ROUTE_MODEL_CONTRACT,
                                        FLOW_ROUTE_LOSS_CONTRACT, FLOW_ROUTE_MODEL_CONTRACT,
                                        FlowMatchingRouteNet)
from .guidance_dataset import DATA_CONTRACT
from .guidance_loss import LOSS_CONTRACT


TRAJ_SHAPE = (64, 10)
POINT_SHAPE = (5, 512, 3)
PLANES = 8
GUIDE_POINTS = 8
ROUTE_DATA_CONTRACT = "route_guide_one_group_pilot_v1"
QUERIES = TRAJ_SHAPE[0]
RESPONSE_SHAPES = ((QUERIES, 3), (QUERIES, PLANES, 3), (QUERIES, PLANES, 3), (QUERIES, PLANES))
ROUTE_RESPONSE_SHAPES = RESPONSE_SHAPES + ((1,), (GUIDE_POINTS, 3))
# Audited source pairs for the optional shared neighborhood implementation.
# Both the checkpoint source and installed source must match a known pair.
SHARED_NEIGHBOR_SOURCE_PAIRS = {
    'model_route_guidance.py': (
        'c37e4f2276af9eca442e3fcec9e47def3b61b8b3ba063adbed6d4299b1c5e6f8',
        'c48abf06ba97a84622ebd9aef83173925e79d58285fd9a81010be0f0de5b7819'),
    'model_route_guidance_bounds.py': (
        'a13613cc1117d599639025bce64a2df753a3eeae18b2eb0630816c4188a0c218',
        '56d3d2706b574ec662a9af46c0575e759b2c34565912755785218efe12e687ee'),
    'model_route_guidance_local.py': (
        '738e859d5fa09d285200d6b5e600deeaed9aa82145bc04f36c286b4d18a2ef19',
        '16edc9d1b6f6c7f50bef42e0de4291b95d9f3605071c6ed949d9e88172546b92'),
}


# These exact revisions preserve the single-route parameter and inference contract.
FLOW_CANDIDATE_SOURCE_PAIRS = {
    'model_route_guidance_bounds.py': (
        'a146f9fb2f3ea25c120410a257fa606ab639c8264fa314f50cf85f52522cfcd1',
        {'a13613cc1117d599639025bce64a2df753a3eeae18b2eb0630816c4188a0c218',
         '56d3d2706b574ec662a9af46c0575e759b2c34565912755785218efe12e687ee'}),
    'model_route_guidance_local.py': (
        'f97e2fe268f1ef9b1a4be5426589b3b88cee3b637600320a51dad099b9aa4173',
        {'738e859d5fa09d285200d6b5e600deeaed9aa82145bc04f36c286b4d18a2ef19',
         '0de5ea4a8d87ec3e9268e594958c52c041bb76b55896d4733559925f107efc27',
         '16edc9d1b6f6c7f50bef42e0de4291b95d9f3605071c6ed949d9e88172546b92'}),
    'model_route_guidance_plane_need.py': (
        '08cfb8ddcf191aeeb7fcb3a84fe572190d8b4ae333a3f57bdda2d433e6410924',
        {'7767b2c750560de1e438bab28c3e61dc9aa35adc0a6a4434c862c6ff1f753b96'}),
    'model_route_guidance_flow.py': (
        '44c1bf6e2639a573e7dd99fc026bbf58edeb73fe4f135d6ab4983888a0ecabbd',
        {'8d3f4084fb743cea87f2a60cd861516486a4b4e5dd06bc2050a3ca26482f6915',
         '140b1c357bc46b81ec89909fd2903282a794ed6fa77d654f8f26300f0f4dfe51',
         'd03188781b3e0b455686681764c48d8c6525a29031fd76de5f6e0a963681f96a'}),
}


def _recv_exact(conn: socket.socket, size: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < size:
        part = conn.recv(size - len(chunks))
        if not part:
            raise ConnectionError("client closed before sending a complete DFN3 request")
        chunks.extend(part)
    return bytes(chunks)


def _send_error(conn: socket.socket, status: int = 1) -> None:
    conn.sendall(struct.pack("<4sI", b"DFO3", status))


def _encode_response(magic, arrays):
    expected_shapes = ROUTE_RESPONSE_SHAPES if magic == b'DFO6' else RESPONSE_SHAPES
    if tuple(array.shape for array in arrays) != expected_shapes:
        raise ValueError("model output shape does not match the response wire contract")
    if any(not np.isfinite(array).all() for array in arrays):
        raise ValueError("model returned non-finite output")
    return (struct.pack("<4sI", magic, 0) +
            b"".join(np.ascontiguousarray(array).tobytes() for array in arrays))


class ConstraintInference:
    def __init__(self, checkpoint: Path, device_name: str,
                 capture_dir: Path | None = None, capture_limit: int = 100,
                 allow_guidance_v5_simulation: bool = False,
                 guidance_admission: str | None = None, guidance_clearance_m: float = .1,
                 allow_route_guidance_pilot: bool = False, *,
                 cpu_threads: int = 1, compact_route_queries: bool = False,
                 share_local_neighbors: bool = False, route_points_per_frame: int = POINT_SHAPE[1],
                 flow_route_candidates: int = 1):
        if guidance_admission not in (None, 'raw', 'consistent'):
            raise ValueError('unknown guidance admission policy')
        if not np.isfinite(guidance_clearance_m) or guidance_clearance_m < 0:
            raise ValueError('guidance clearance must be finite and nonnegative')
        if cpu_threads < 1:
            raise ValueError('cpu_threads must be positive')
        if not 24 <= route_points_per_frame <= POINT_SHAPE[1]:
            raise ValueError('route_points_per_frame must be in 24..512')
        self.compact_route_queries = compact_route_queries
        self.route_points_per_frame = route_points_per_frame
        self.guidance_clearance_m = float(guidance_clearance_m)
        checkpoint = checkpoint.expanduser().resolve()
        if not checkpoint.is_file():
            raise FileNotFoundError(f"checkpoint not found: {checkpoint}")
        if device_name == "auto":
            device_name = "cuda" if torch.cuda.is_available() else "cpu"
        if device_name == "cuda" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but PyTorch cannot see a CUDA device")
        self.device = torch.device(device_name)
        state = torch.load(checkpoint, map_location="cpu", weights_only=False)
        self.is_guidance_v5 = (state.get('checkpoint_schema') == 5 and state.get('dataset_schema') == 5 and
            state.get('model_contract') == MODEL_CONTRACT and state.get('data_contract') == DATA_CONTRACT and
            state.get('loss_contract') == LOSS_CONTRACT and state.get('simulation_only') is True and
            state.get('online_compatible') is True)
        flow_matching = state.get('model_contract') in {
            FLOW_ROUTE_MODEL_CONTRACT, FLOW_RANKED_ROUTE_MODEL_CONTRACT}
        flow_candidate_ranking = state.get('model_contract') == FLOW_RANKED_ROUTE_MODEL_CONTRACT
        if flow_route_candidates not in (1, 2, 3) or (flow_route_candidates > 1 and not flow_matching):
            raise ValueError('multiple route candidates require a Flow Matching checkpoint')
        self.flow_route_candidates = flow_route_candidates
        independent_plane_need = flow_matching or state.get('model_contract') == INDEPENDENT_PLANE_NEED_MODEL_CONTRACT
        local_plane_evidence = independent_plane_need or state.get('model_contract') == LOCAL_ROUTE_MODEL_CONTRACT
        independent_bounds = local_plane_evidence or state.get('model_contract') == BOUNDS_ROUTE_MODEL_CONTRACT
        chooses_plane = independent_bounds or state.get('model_contract') == CHOICE_ROUTE_MODEL_CONTRACT
        spans = chooses_plane or state.get('model_contract') == SPAN_ROUTE_MODEL_CONTRACT
        ordered = spans or state.get('model_contract') == ORDERED_ROUTE_MODEL_CONTRACT
        self.is_route_guidance = ((ordered or state.get('model_contract') == ROUTE_MODEL_CONTRACT) and
                                  state.get('data_contract') == ROUTE_DATA_CONTRACT and
                                  state.get('pilot_only') is True)
        self.guidance_admission = guidance_admission or ('raw' if self.is_route_guidance else 'consistent')
        model_sources = ('model.py', 'model_guidance.py')
        if self.is_route_guidance:
            if not allow_route_guidance_pilot:
                raise ValueError("one-route pilot weights require --allow-route-guidance-pilot")
            model_sources += ('model_route_guidance.py',)
            if ordered:
                if state.get('guide_progress_contract') != ORDERED_PROGRESS_CONTRACT:
                    raise ValueError('ordered-route checkpoint has no compatible guide-progress contract')
                model_sources += ('model_route_guidance_ordered.py',)
            if spans:
                model_sources += ('model_route_guidance_span.py',)
            if chooses_plane:
                model_sources += ('model_route_guidance_choice.py',)
            if independent_bounds:
                if state.get('route_bounds_contract') != ROUTE_BOUNDS_CONTRACT:
                    raise ValueError('bounds-route checkpoint has no compatible A* interval contract')
                model_sources += ('model_route_guidance_bounds.py',)
            if local_plane_evidence:
                model_sources += ('model_route_guidance_local.py',)
            if independent_plane_need:
                model_sources += ('model_route_guidance_plane_need.py',)
            if flow_matching:
                expected_flow_loss = (FLOW_RANKED_ROUTE_LOSS_CONTRACT if flow_candidate_ranking
                                      else FLOW_ROUTE_LOSS_CONTRACT)
                if state.get('loss_contract') != expected_flow_loss:
                    raise ValueError('Flow Matching checkpoint has no compatible loss contract')
                model_sources += ('model_route_guidance_flow.py',)
        else:
            if not allow_guidance_v5_simulation:
                raise ValueError("guidance-v5 weights require --allow-guidance-v5-simulation")
            if not self.is_guidance_v5:
                raise ValueError("checkpoint is not compatible with the current guidance-v5 model/data/loss contract")
        for filename in model_sources:
            stored_hash = state.get('source_hashes', {}).get(filename)
            installed_hash = self._sha256(Path(__file__).with_name(filename))
            candidate_hash, predecessors = FLOW_CANDIDATE_SOURCE_PAIRS.get(filename, (None, ()))
            known_neighbor_pair = SHARED_NEIGHBOR_SOURCE_PAIRS.get(filename) == (stored_hash, installed_hash)
            known_candidate_pair = installed_hash == candidate_hash and stored_hash in predecessors
            if stored_hash != installed_hash and not known_neighbor_pair and not known_candidate_pair:
                raise ValueError('checkpoint model source differs: ' + filename)
        self.pilot_simulation_only = True
        self.served_contract = ('flow matching route pilot' if flow_matching else
                                'independent plane need pilot' if independent_plane_need else
                                'local-evidence choice pilot' if local_plane_evidence else
                                'independent-bounds choice pilot' if independent_bounds else
                                'one-plane choice pilot' if chooses_plane else
                                'span-aware one-route pilot' if spans else
                                'ordered one-route pilot' if ordered else
                                'one-route pilot' if self.is_route_guidance else 'guidance-v5')
        print(f'Loading {self.served_contract} optimizer proposals for guarded simulation', flush=True)
        config = state.get("model_config")
        if not isinstance(config, dict) or config.get("history_frames") != 5 or config.get("max_planes") != PLANES:
            raise ValueError("checkpoint wire contract must use 5 history frames and 8 planes")
        if self.is_route_guidance and (config.get('num_routes') != 1 or config.get('guide_points') != GUIDE_POINTS):
            raise ValueError('DFO6 requires exactly one route with eight guide points')
        weights = state.get("model")
        if not isinstance(weights, dict):
            raise ValueError("checkpoint contains no model state")
        model_class = RouteGuidanceNet if self.is_route_guidance else GuidancePlaneNet
        if ordered:
            model_class = OrderedRouteGuidanceNet
        if spans:
            model_class = SpanRouteGuidanceNet
        if chooses_plane:
            model_class = ChoiceRouteGuidanceNet
        if independent_bounds:
            model_class = BoundsRouteGuidanceNet
        if local_plane_evidence:
            model_class = LocalRouteGuidanceNet
        if independent_plane_need:
            model_class = IndependentPlaneNeedNet
        if flow_matching:
            model_class = FlowMatchingRouteNet
        torch.set_num_threads(cpu_threads)
        self.model = model_class(**config).to(self.device)
        self.model.load_state_dict(weights, strict=True)
        self.flow_candidate_ranking_trained = flow_candidate_ranking
        if self.flow_route_candidates > 1:
            # Keep proposal identities stable across adjacent replans and
            # identical to the noise bank used to train the quality head.
            self.flow_initial_noises = self.model.candidate_noise_bank[:self.flow_route_candidates].to(self.device)
        if share_local_neighbors:
            if not isinstance(self.model, LocalRouteGuidanceNet):
                raise ValueError('shared local neighbors require a local-evidence route model')
            self.model.share_local_neighbors = True
        self.model.eval()
        if self.is_guidance_v5 or self.is_route_guidance:
            # Initialize CPU solver and tensor kernels before accepting ROS
            # requests, so import/warmup latency is not charged to a replan.
            if self.guidance_admission == 'consistent':
                from .guidance_admission import admit_planes
                n=np.zeros((2,8,3),np.float32);n[:,:,0]=1.
                logits=np.full((2,8),-30.,np.float32);logits[1,0]=1.
                admit_planes(np.zeros((2,3)),n,np.zeros_like(n),logits,np.ones(2,bool))
            with torch.inference_mode():
                self.model(torch.zeros(1,64,10,device=self.device),
                    torch.zeros(1,5,512,3,device=self.device),
                    torch.zeros(1,5,512,dtype=torch.bool,device=self.device),
                    torch.zeros(1,5,device=self.device),
                    torch.ones(1,5,dtype=torch.bool,device=self.device),
                    torch.ones(1,64,dtype=torch.bool,device=self.device))
        self.lock = threading.Lock()
        self.checkpoint_sha256 = self._sha256(checkpoint)
        self.capture_dir = None
        self.capture_limit = 0
        self.capture_count = 0
        self.capture_lock = threading.Lock()
        if capture_dir is not None:
            if capture_limit < 1:
                raise ValueError("capture_limit must be positive when request capture is enabled")
            capture_root = capture_dir.expanduser().resolve()
            capture_root.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            session_dir = capture_root / f"requests_{stamp}_{os.getpid()}"
            session_dir.mkdir(exist_ok=False)
            self.capture_dir = session_dir
            self.capture_limit = int(capture_limit)
            print(f"request capture enabled: dir={session_dir} limit={self.capture_limit} "
                  f"checkpoint_sha256={self.checkpoint_sha256}", flush=True)

    @staticmethod
    def _sha256(path: Path) -> str:
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
        return digest.hexdigest()

    def _capture(self, payload: bytes, response: bytes, inference_ms: float) -> None:
        """Save exact wire tensors only when explicitly enabled for diagnosis."""
        # A number of focused tests construct this object with ``__new__`` and
        # populate only the inference fields they need.  Treat an absent
        # capture setting exactly like the production default (capture off).
        capture_dir = getattr(self, "capture_dir", None)
        if capture_dir is None:
            return
        with self.capture_lock:
            if self.capture_count >= self.capture_limit:
                return
            self.capture_count += 1
            sequence = self.capture_count
        response_magic = response[:4].decode('ascii')
        metadata = {
            "schema": f"DFN3_{response_magic}_exact_wire_capture_v1",
            "state_fields_semantics": "legacy three-state head" if response_magic == 'DFO3' else "proposal availability only; CLEAR is zero",
            "sequence": sequence,
            "captured_unix_ns": time.time_ns(),
            "checkpoint_sha256": self.checkpoint_sha256,
            "device": str(self.device),
            "guidance_admission": getattr(self, 'guidance_admission', 'consistent'),
            "guidance_clearance_m": getattr(self, 'guidance_clearance_m', .1),
            "inference_ms_excludes_capture_write": float(inference_ms),
            "request_bytes": len(payload),
            "response_bytes": len(response),
            "request_shapes": {"trajectory": [64, 10], "trajectory_mask": [64],
                               "points": [5, 512, 3], "point_mask": [5, 512],
                               "history_age": [5], "history_mask": [5]},
            "response_shapes": {"state_probability": [64, 3], "direction": [64, 8, 3],
                                "base": [64, 8, 3], "logits": [64, 8]},
            "payload_layout": "little-endian float32 arrays and uint8 masks in DFN3 order",
        }
        if response_magic in ('DFO6', 'DFO7'):
            metadata['response_shapes'].update(route_probability=[1], guide=[GUIDE_POINTS, 3])
        if response_magic == 'DFO7':
            metadata['response_route_count'] = struct.unpack_from('<I', response, 8)[0]
            metadata['response_layout'] = 'uint32 route_count followed by that many DFO6 payloads'
        target = self.capture_dir / f"request_{sequence:06d}.npz"
        temporary = target.with_suffix(".npz.tmp")
        encoded_metadata = json.dumps(metadata, sort_keys=True).encode("utf-8")
        try:
            with temporary.open("wb") as stream:
                np.savez(stream,
                         request_bytes=np.frombuffer(payload, dtype=np.uint8),
                         response_bytes=np.frombuffer(response, dtype=np.uint8),
                         metadata_json=np.frombuffer(encoded_metadata, dtype=np.uint8))
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, target)
        except Exception as error:
            try:
                temporary.unlink()
            except OSError:
                pass
            # Capture is diagnostic-only. Disk or permission failures must
            # never turn an otherwise valid inference into a planner error.
            print(f"request capture write failed: {error}", flush=True)

    def predict(self, payload: bytes) -> bytes:
        sizes = (
            int(np.prod(TRAJ_SHAPE)) * 4,
            TRAJ_SHAPE[0],
            int(np.prod(POINT_SHAPE)) * 4,
            POINT_SHAPE[0] * POINT_SHAPE[1],
            POINT_SHAPE[0] * 4,
            POINT_SHAPE[0],
        )
        if len(payload) != sum(sizes):
            raise ValueError("DFN3 payload length mismatch")
        cursor = 0

        def floats(shape):
            nonlocal cursor
            count = int(np.prod(shape))
            value = np.frombuffer(payload, dtype="<f4", count=count, offset=cursor).copy().reshape(shape)
            cursor += count * 4
            return value

        def masks(shape):
            nonlocal cursor
            count = int(np.prod(shape))
            value = np.frombuffer(payload, dtype=np.uint8, count=count, offset=cursor).copy().reshape(shape)
            cursor += count
            if np.any(value > 1):
                raise ValueError("mask bytes must be 0 or 1")
            return value.astype(np.bool_)

        trajectory = floats(TRAJ_SHAPE)
        trajectory_mask = masks((TRAJ_SHAPE[0],))
        points = floats(POINT_SHAPE)
        point_mask = masks((POINT_SHAPE[0], POINT_SHAPE[1]))
        history_age = floats((POINT_SHAPE[0],))
        history_mask = masks((POINT_SHAPE[0],))
        valid_queries = int(trajectory_mask.sum())
        if (valid_queries < 2 or
                not np.all(trajectory_mask[:valid_queries]) or
                np.any(trajectory_mask[valid_queries:]) or
                not np.isfinite(trajectory).all() or not np.isfinite(points).all() or
                not np.isfinite(history_age).all() or not history_mask[0] or
                np.any(point_mask & ~history_mask[:, None]) or
                np.any(np.diff(history_age[history_mask]) < -1e-6)):
            raise ValueError("invalid or non-causal DFN3 tensors")
        is_route = getattr(self, 'is_route_guidance', False)
        if is_route and not point_mask.any():
            inference_start = time.perf_counter()
            # A valid scan frame can contain zero returns. With no points in
            # the whole history this model has no evidence for any plane.
            # Return UNKNOWN and let the independent ray checks handle travel.
            fields = [np.zeros(shape, dtype="<f4") for shape in ROUTE_RESPONSE_SHAPES]
            fields[0][:, 0] = 1.
            fields[3].fill(-50.)
            response = _encode_response(b'DFO6', fields)
            self._capture(payload, response, (time.perf_counter() - inference_start) * 1000.)
            return response
        model_queries = valid_queries if is_route and getattr(self, 'compact_route_queries', False) else QUERIES
        model_trajectory = trajectory[:model_queries]
        model_query_mask = trajectory_mask[:model_queries]
        model_points, model_point_mask = points, point_mask
        point_budget = getattr(self, 'route_points_per_frame', POINT_SHAPE[1])
        if is_route and point_budget < POINT_SHAPE[1]:
            model_points = np.zeros((POINT_SHAPE[0], point_budget, 3), dtype=points.dtype)
            model_point_mask = np.zeros(model_points.shape[:2], dtype=bool)
            for frame, observed_mask in enumerate(point_mask):
                observed = np.flatnonzero(observed_mask)
                if len(observed) > point_budget:
                    observed = observed[np.linspace(0, len(observed) - 1, point_budget).round().astype(int)]
                count = len(observed)
                model_points[frame, :count] = points[frame, observed]
                model_point_mask[frame, :count] = True
        tensors = [
            torch.from_numpy(model_trajectory).unsqueeze(0).to(self.device),
            torch.from_numpy(model_query_mask).unsqueeze(0).to(self.device),
            torch.from_numpy(model_points).unsqueeze(0).to(self.device),
            torch.from_numpy(model_point_mask).unsqueeze(0).to(self.device),
            torch.from_numpy(history_age).unsqueeze(0).to(self.device),
            torch.from_numpy(history_mask).unsqueeze(0).to(self.device),
        ]
        inference_start = time.perf_counter()
        multi_route = getattr(self, 'flow_route_candidates', 1) > 1
        with self.lock, torch.inference_mode():
            inputs = (tensors[0], tensors[2], tensors[3], tensors[4], tensors[5], tensors[1])
            observed = points[point_mask & history_mask[:, None]]
            if multi_route:
                prediction = self.model.propose_routes(*inputs, initial_noises=self.flow_initial_noises)
                scores = (prediction['candidate_quality_logits'][0]
                          if self.flow_candidate_ranking_trained else None)
                selected = self._distinct_flow_routes(prediction['guide'][0], scores)
                routes = [self._encode_prediction(dict(prediction), model_trajectory, model_query_mask,
                                                  observed, True, index)[8:] for index in selected]
                response = struct.pack('<4sII', b'DFO7', 0, len(routes)) + b''.join(routes)
            else:
                prediction = self.model(*inputs[:-1], trajectory_mask=inputs[-1])
                response = self._encode_prediction(prediction, model_trajectory, model_query_mask,
                                                   observed, is_route)
        inference_ms = (time.perf_counter() - inference_start) * 1000.0
        self._capture(payload, response, inference_ms)
        return response

    @staticmethod
    def _distinct_flow_routes(guides, scores=None):
        # A change at one knot alone does not justify another MOCHA solve.
        # This compares suggestions only. The planner checks execution separately.
        order = list(range(len(guides)))
        if scores is not None:
            order.sort(key=lambda index: float(scores[index]), reverse=True)
        selected = []
        for index in order:
            if not selected:
                selected.append(index)
                continue
            distance = (guides[index] - guides[selected]).norm(dim=-1)
            if bool(((distance >= 0.30).sum(dim=-1) >= 2).all()):
                selected.append(index)
        return selected

    def _encode_prediction(self, prediction, model_trajectory, model_query_mask,
                           observed_points, is_route, route_index=0):
        model_queries = len(model_trajectory)
        route_arrays = []
        if is_route:
            route_arrays = [
                torch.sigmoid(prediction['route_logits'])[0, route_index:route_index + 1].float().cpu().numpy().astype('<f4', copy=False),
                prediction['guide'][0, route_index].float().cpu().numpy().astype('<f4', copy=False),
            ]
            for key in ('direction', 'base', 'logits'):
                prediction[key] = prediction[key][:, route_index]
        is_guidance = is_route or getattr(self, 'is_guidance_v5', False)
        if is_guidance:
            if getattr(self,'guidance_admission','consistent')=='consistent':
                from .guidance_admission import admit_planes, POLICY
                filtered,admission=admit_planes(model_trajectory[:,:3],
                    prediction['direction'][0].float().cpu().numpy(),
                    prediction['base'][0].float().cpu().numpy(),
                    prediction['logits'][0].float().cpu().numpy(),model_query_mask,
                    clearance_m=getattr(self,'guidance_clearance_m',.1),
                    observed_points=observed_points,
                    trust_region_m=self.model.max_plane_offset_m if hasattr(self.model,'max_plane_offset_m') else 2.)
                prediction['logits']=torch.from_numpy(filtered).unsqueeze(0).to(self.device)
                print(json.dumps({'event':'guidance_admission','policy':POLICY,**admission}),flush=True)
            # Compatibility with the existing planner wire only: these
            # fields now describe proposal availability, never clear space.
            # CLEAR is identically zero. Independent sensor gates remain
            # responsible for executable-trajectory admission.
            proposed=torch.sigmoid(prediction['logits']).amax(-1)
            prediction['state_probability']=torch.stack((1.-proposed,
                torch.zeros_like(proposed),proposed),dim=-1)
        arrays = [
            prediction["state_probability"][0].float().cpu().numpy().astype("<f4", copy=False),
            prediction["direction"][0].float().cpu().numpy().astype("<f4", copy=False),
            prediction["base"][0].float().cpu().numpy().astype("<f4", copy=False),
            prediction["logits"][0].float().cpu().numpy().astype("<f4", copy=False),
        ]
        if model_queries < QUERIES:
            # The planner still expects 64 rows. Mark unused rows UNKNOWN
            # with no plane so only the valid prefix carries a prediction.
            padded = [np.zeros(shape, dtype="<f4") for shape in RESPONSE_SHAPES]
            padded[0][model_queries:, 0] = 1.
            padded[3][model_queries:] = -50.
            for target, actual in zip(padded, arrays):
                if actual.shape != (model_queries, *target.shape[1:]):
                    raise ValueError("model output shape does not match the compact query prefix")
                target[:model_queries] = actual
            arrays = padded
        magic = b'DFO3'
        if is_route:
            magic = b'DFO6'
        elif getattr(self, 'is_guidance_v5', False):
            magic = b'DFO5'
        return _encode_response(magic, arrays + route_arrays)


def _serve_client(conn: socket.socket, inference: ConstraintInference) -> None:
    with conn:
        conn.settimeout(2.0)
        try:
            magic, n_query, n_frame, n_points = struct.unpack("<4s3I", _recv_exact(conn, 16))
            if (magic != b"DFN3" or (n_query, n_frame, n_points) != (64, 5, 512)):
                raise ValueError("unsupported DFN3 header")
            payload_size = 64 * 10 * 4 + 64 + 5 * 512 * 3 * 4 + 5 * 512 + 5 * 4 + 5
            response = inference.predict(_recv_exact(conn, payload_size))
            conn.sendall(response)
        except Exception as error:  # one bad request must not terminate the server
            print(f"rejected inference request: {error}", flush=True)
            try:
                _send_error(conn)
            except OSError:
                pass


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True,
                        help="best.pt from the guidance-v5 or one-route pilot trainer")
    parser.add_argument("--host", default="172.17.0.1",
                        help="listen address; bind to the Docker bridge IP, not all interfaces")
    parser.add_argument("--port", type=int, default=18377)
    parser.add_argument("--device", choices=("auto", "cpu", "cuda"), default="auto")
    parser.add_argument("--cpu-threads", type=int, default=1,
                        help="number of CPU threads for model inference (default: 1)")
    parser.add_argument("--compact-route-queries", action="store_true",
                        help="skip padded route queries and preserve the fixed response size")
    parser.add_argument("--share-local-neighbors", action="store_true",
                        help="share the observed neighborhood between route and plane scoring")
    parser.add_argument("--route-points-per-frame", type=int, choices=range(24, POINT_SHAPE[1]+1),
                        default=POINT_SHAPE[1], metavar="24..512",
                        help="point budget for the route model, independent of planner sensing")
    parser.add_argument("--flow-route-candidates", type=int, choices=(1, 2, 3), default=1,
                        help="number of Flow noise draws (2 or 3 use the DFO7 planner response)")
    parser.add_argument("--capture-dir", type=Path, default=None,
                        help="opt-in directory for exact request/response captures; each run gets a new subdirectory")
    parser.add_argument("--capture-limit", type=int, default=100,
                        help="maximum requests saved when --capture-dir is set (default: 100)")
    parser.add_argument('--allow-guidance-v5-simulation',action='store_true',
                        help='load the distinct v5 proposal-only checkpoint for guarded simulation')
    parser.add_argument('--allow-route-guidance-pilot', action='store_true',
                        help='load the one-route pilot checkpoint for guarded simulation')
    parser.add_argument('--guidance-admission', choices=('raw', 'consistent'),
                        help='plane proposal policy (default: raw for the route pilot, consistent for V5)')
    parser.add_argument('--guidance-clearance-m',type=float,default=.1,
                        help='halfspace feasibility margin; match MOCHA obstacle_clearance')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if args.cpu_threads < 1:
        parser.error("--cpu-threads must be positive")
    if args.capture_dir is not None and args.capture_limit < 1:
        parser.error("--capture-limit must be positive when --capture-dir is set")
    inference = ConstraintInference(args.checkpoint, args.device,
                                    capture_dir=args.capture_dir,
                                    capture_limit=args.capture_limit,
                                    allow_guidance_v5_simulation=args.allow_guidance_v5_simulation,
                                    allow_route_guidance_pilot=args.allow_route_guidance_pilot,
                                    guidance_admission=args.guidance_admission,
                                    guidance_clearance_m=args.guidance_clearance_m,
                                    cpu_threads=args.cpu_threads,
                                    compact_route_queries=args.compact_route_queries,
                                    share_local_neighbors=args.share_local_neighbors,
                                    route_points_per_frame=args.route_points_per_frame,
                                    flow_route_candidates=args.flow_route_candidates)
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.host, args.port))
        server.listen(8)
        print(f"{inference.served_contract} simulation-only constraint inference listening on {args.host}:{args.port} "
              f"device={inference.device} cpu_threads={args.cpu_threads} "
              f"compact_route_queries={args.compact_route_queries} "
              f"share_local_neighbors={args.share_local_neighbors} points={args.route_points_per_frame} "
              f"flow_route_candidates={args.flow_route_candidates} checkpoint={args.checkpoint.expanduser().resolve()}", flush=True)
        while True:
            conn, address = server.accept()
            thread = threading.Thread(target=_serve_client, args=(conn, inference), daemon=True)
            thread.start()


if __name__ == "__main__":
    main()
