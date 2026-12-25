"""Render-only V2 filtering. Indices always refer to the original, unchanged grid."""
import json
from pathlib import Path

import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


def classify(grid, steps):
    p = np.asarray(grid, dtype=float)
    route = np.asarray([s[1:3] for s in steps], dtype=float)
    spine = np.vstack([np.linspace(a,b,max(2,int(np.ceil(np.linalg.norm(a-b)/.04))+1))
                       for a,b in zip(route,route[1:])])
    distance = cKDTree(spine).query(p)[0]
    tree = cKDTree(p)
    graph = tree.sparse_distance_matrix(tree, .17, output_type="coo_matrix")
    n, labels = connected_components(graph, directed=False)
    lower = np.full((n,2),np.inf)
    upper = -lower
    np.minimum.at(lower,labels,p)
    np.maximum.at(upper,labels,p)
    size = np.linalg.norm(upper-lower,axis=1)
    far = np.zeros(n)
    near = np.full(n,np.inf)
    np.maximum.at(far,labels,distance)
    np.minimum.at(near,labels,distance)
    # Protect the surveyed obstacle, slope and observation locations as whole clusters.
    landmarks = [s[1:3] for s in steps if s[0] in
                 ("R1","BIKE","ROAD","PASS","BIN1","BIN2","FIRE","GREEN")]
    protected = np.zeros(n,bool)
    if landmarks:
        protected[labels[cKDTree(landmarks).query(p)[0]<.75]] = True
    compact = ((near<=1.45) & (far<=2.0) & (size<=1.55) & ~protected)
    isolated = (np.bincount(labels)<=3) & (size<=.26) & ~protected & ~compact
    return dict(corridor=np.flatnonzero(compact[labels]).tolist(),
                speckle=np.flatnonzero(isolated[labels]).tolist(),
                clusters=int(compact.sum()), protected=int(protected.sum()))


def archive(cfg, path):
    from line_review import enc, sha
    from line_fit import MAP
    layers = cfg["layers"]
    masked = set(layers["corridor"]+layers["speckle"])
    cells = [xy for i,xy in enumerate(cfg["grid"]) if i not in masked]
    out = dict(map=cfg["map"], navigation=False, display_only=True, resolution_m=.05,
               axes="V2 trial XY, metres", original_sha256=sha(MAP/"grid.png"),
               route=cfg["steps"], source_cells=len(cfg["grid"]), visible_cells=cells,
               hidden_indices=layers, note="仅用于显示。隐藏的单元格仍是未知区域，不能据此判断通行。")
    data = enc(out)
    if not path.exists():
        with path.open("xb") as f:
            f.write(data)
    elif path.read_bytes()!=data:
        raise ValueError("已有其他版本，请另存")
    print(len(cfg["grid"]), len(layers["corridor"]), len(layers["speckle"]),
          len(cells), layers["clusters"], "sha",out["original_sha256"][:10])
