"""Admit a consistent subset of neural planes, never certify free space.

High slot scores are not calibrated safety probabilities. Distinct proposals
are retained only if their halfspaces have a common point within a bounded
neighborhood of their source query. Rejected slots remain absent guidance.
"""
from __future__ import annotations
import math
import numpy as np

POLICY = 'invariant_observed_support_bounded_halfspace_subset_v3'


def admit_planes(position, normals, bases, logits, query_mask, *, threshold=.5,
                 clearance_m=.1, trust_region_m=2., observed_points=None):
    from scipy.optimize import linprog
    position=np.asarray(position,dtype=float);normals=np.asarray(normals,dtype=float)
    bases=np.asarray(bases,dtype=float);logits=np.asarray(logits,dtype=float)
    query_mask=np.asarray(query_mask,dtype=bool)
    if (position.shape!=(len(query_mask),3) or normals.shape!=bases.shape or
        normals.shape!=logits.shape+(3,) or logits.shape[0]!=len(query_mask) or
        not 0<threshold<1 or not np.isfinite([clearance_m,trust_region_m]).all() or
        clearance_m<0 or trust_region_m<=0 or
        not all(np.isfinite(x).all() for x in (position,normals,bases,logits))):
        raise ValueError('invalid neural plane admission input')
    result=logits.copy();result[:]=-30.
    cloud=None if observed_points is None else np.asarray(observed_points,dtype=float)
    if cloud is not None and (cloud.ndim!=2 or cloud.shape[1]!=3 or not np.isfinite(cloud).all()):
        raise ValueError('invalid observed support cloud')
    counts={'raw_active':0,'accepted':0,'invalid':0,'unsupported':0,'duplicate':0,'inconsistent_or_outside_trust':0}
    cutoff=math.log(threshold/(1.-threshold))
    for q in np.flatnonzero(query_mask):
        if q==0:continue  # fixed start has no MOCHA obstacle term
        active=np.flatnonzero(logits[q]>=cutoff)
        counts['raw_active']+=len(active)
        order=sorted(active,key=lambda j:(-logits[q,j],int(j)))
        kept=[];rhs=[]
        for j in order:
            norm=np.linalg.norm(normals[q,j])
            if abs(norm-1.)>1e-4:
                counts['invalid']+=1;continue
            n=normals[q,j];offset=float(n @ (bases[q,j]-position[q]))
            # Planes are invariant under tangential anchor shifts. The model
            # emits the normal projection of the query, whereas teacher bases
            # may lie near an obstacle far along this same plane. A Euclidean
            # anchor-neighbor test would reject equivalent predicted planes.
            # Use signed plane distance plus a bounded QUERY neighborhood.
            # This is still proposal support, not visibility/collision proof.
            if cloud is not None:
                relative=cloud-bases[q,j]
                distance=relative@n
                if not np.any((distance>=-.75)&(distance<=.15)&
                              (np.linalg.norm(cloud-position[q],axis=1)<=3.)):
                    counts['unsupported']+=1;continue
            if any(n@normals[q,k]>=math.cos(math.radians(5.)) and
                abs(offset-float(normals[q,k]@(bases[q,k]-position[q])))<=.05 for k in kept):
                counts['duplicate']+=1;continue
            test=kept+[j];test_rhs=rhs+[offset+clearance_m]
            # Variables are displacement from the source query; bounds avoid
            # accepting nearly opposed planes whose only intersection is far
            # outside the region represented by the offset head.
            feasible=linprog(np.zeros(3),A_ub=-normals[q,test],b_ub=-np.asarray(test_rhs),
                bounds=[(-trust_region_m,trust_region_m)]*3,method='highs')
            if not feasible.success:
                counts['inconsistent_or_outside_trust']+=1;continue
            kept.append(j);rhs.append(test_rhs[-1]);result[q,j]=logits[q,j]
        counts['accepted']+=len(kept)
    return result.astype(np.float32),counts
