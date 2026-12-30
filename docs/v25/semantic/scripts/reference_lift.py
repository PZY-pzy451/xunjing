#!/usr/bin/env python3
# Host reference implementation of the v25 3D semantic lift (for validating the test bundle and
# giving expected numbers for the Android SemanticMapEngine). NOT the Android engine itself.
import os, sys, json, math, struct, glob
from collections import defaultdict, Counter
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
BUNDLE = os.path.join(ROOT, 'docs', 'v25', 'semantic', 'test_bundle')
MAPID = 'map_semfb1'
MAPDIR = os.path.join(BUNDLE, MAPID)
DENSEDIR = os.path.join(BUNDLE, 'ondevice_' + MAPID)
MASKDIR = os.path.join(ROOT, 'docs', 'v25', 'semantic', 'host', 'masks')
OUT = os.path.join(ROOT, 'docs', 'v25', 'semantic', 'host', 'reference_map.json')
LABELS = json.load(open(os.path.join(ROOT, 'xunjing', 'android', 'app', 'src', 'main', 'assets', 'warehouse_semantic', 'warehouse_unet_small_labels.json'), encoding='utf-8'))['classes']
NC = 7
STUFF = {0, 1, 2}
MODEL_ID = 'warehouse7_unet'
MIN_CONF = 0.35
MIN_VOTES = 2
MIN_SHARE = 0.55
MIN_OBJ = 8
REL_TOL = 0.12
GRID_W, GRID_H = 320, 240

def read_ply_xyz(path):
    with open(path, 'rb') as f:
        hdr = b''
        while True:
            line = f.readline(); hdr += line
            if line.strip() == b'end_header': break
        hs = hdr.decode('ascii', 'replace').splitlines()
        n = int([l for l in hs if l.startswith('element vertex')][0].split()[-1])
        props = [l for l in hs if l.startswith('property')]
        rec = sum(4 if 'float' in l else 1 for l in props)
        body = f.read(n * rec)
        arr = np.frombuffer(body, dtype=np.uint8).reshape(n, rec)
        xyz = np.frombuffer(arr[:, :12].tobytes(), dtype='<f4').reshape(n, 3).astype(np.float64)
    return xyz

def main():
    P = read_ply_xyz(os.path.join(DENSEDIR, 'dense_points.ply'))
    N = len(P)
    diag = float(np.linalg.norm(P.max(0) - P.min(0)))
    kfs = json.load(open(os.path.join(MAPDIR, 'dense_keyframes.json'), encoding='utf-8'))['frames']
    votes = np.zeros((N, NC), dtype=np.float64)
    support = np.zeros(N, dtype=np.int32)
    bgcnt = np.zeros(N, dtype=np.int32)
    seen = np.zeros(N, dtype=np.int32)
    mask = np.zeros(N, dtype=np.uint64)
    ot = int(max(0.06, 0.015 * diag) * 1000) / 1000.0
    abstol = 0.02 * diag
    frame_stats = []
    for fi, kf in enumerate(kfs[:40]):
        stem = os.path.splitext(os.path.basename(kf['image_rel']))[0]
        sf = os.path.join(MASKDIR, stem + '.seg')
        raw = open(sf, 'rb').read()
        ids = np.frombuffer(raw[:76800], dtype=np.uint8).reshape(240, 320)
        conf = np.frombuffer(raw[76800:76800 + 76800 * 4], dtype='<f4').reshape(240, 320)
        R = np.array(kf['Rwc'], dtype=np.float64).reshape(3, 3)
        t = np.array(kf['twc'], dtype=np.float64)
        K = np.array(kf['K'], dtype=np.float64)
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        W, H = int(kf['width']), int(kf['height'])
        pc = (P - t) @ R
        z = pc[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = fx * pc[:, 0] / z + cx
            v = fy * pc[:, 1] / z + cy
        proj = (z > 0.05) & (u >= 0) & (u < W - 1e-6) & (v >= 0) & (v < H - 1e-6)
        ix = np.clip((u * GRID_W / W).astype(np.int32), 0, GRID_W - 1)
        iy = np.clip((v * GRID_H / H).astype(np.int32), 0, GRID_H - 1)
        # z-buffer per seg cell, then 3x3 min (coarse occlusion test)
        zmin = np.full((GRID_H, GRID_W), np.inf)
        idxp = np.where(proj)[0]
        np.minimum.at(zmin, (iy[idxp], ix[idxp]), z[idxp])
        pad = np.pad(zmin, 1, constant_values=np.inf)
        mn = zmin.copy()
        for dy in range(3):
            for dx in range(3):
                mn = np.minimum(mn, pad[dy:dy + GRID_H, dx:dx + GRID_W])
        near = mn[iy, ix]
        visible = proj & (z <= near * (1.0 + REL_TOL) + abstol)
        vis = np.where(visible)[0]
        c = conf[iy[vis], ix[vis]]
        cls = ids[iy[vis], ix[vis]]
        seen[vis] += 1
        keep = c >= MIN_CONF
        visk = vis[keep]; ck = c[keep]; clk = cls[keep]
        fg = clk < NC
        for k in range(NC):
            sel = visk[(clk == k)]
            votes[sel, k] += ck[clk == k]
        # home model would treat class>=24 as background; warehouse7 has 7 classes no bg
        bgcnt[visk[clk >= NC]] += 1
        sup_pts = visk[fg]
        support[sup_pts] += 1
        mask[sup_pts] |= np.uint64(1) << np.uint64(fi)
        frame_stats.append({'frame': kf.get('frame', fi), 'seg': stem, 'visible_pts': int(vis.size),
                            'scored_pts': int(visk.size), 'fg_votes': int(fg.sum()), 'mean_conf': float(c.mean())})
    tot = votes.sum(axis=1)
    top = votes.argmax(axis=1)
    topw = votes[np.arange(N), top]
    share = np.divide(topw, tot, out=np.zeros(N), where=tot > 1e-9)
    avgp = np.divide(topw, support, out=np.zeros(N), where=support > 0)
    known = (support >= MIN_VOTES) & (share >= MIN_SHARE) & (top < NC)
    reasons = {'no_view': int((seen == 0).sum()), 'insufficient_votes': int(((support < MIN_VOTES) & (seen > 0)).sum()),
               'low_consistency': int(((support >= MIN_VOTES) & (share < MIN_SHARE)).sum())}
    # union-find clusters of known points, same class, 26-neighbour voxels
    parent = list(range(N))
    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]; a = parent[a]
        return a
    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb: parent[rb] = ra
    cells = defaultdict(list)
    known_idx = np.where(known)[0]
    for i in known_idx:
        p = P[i]
        k = (int(math.floor(p[0] / ot)), int(math.floor(p[1] / ot)), int(math.floor(p[2] / ot)), int(top[i]))
        cells[k].append(int(i))
    for i in known_idx:
        p = P[i]; c = int(top[i]); gx, gy, gz = int(math.floor(p[0] / ot)), int(math.floor(p[1] / ot)), int(math.floor(p[2] / ot))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for j in cells.get((gx + dx, gy + dy, gz + dz, c), ()):
                        if j > i: union(int(i), j)
    comp = defaultdict(list)
    for i in known_idx: comp[find(int(i))].append(int(i))
    objs = []
    obj_of_point = np.zeros(N, dtype=np.int32)
    for root, idsl in comp.items():
        if len(idsl) < MIN_OBJ: continue
        c = int(top[idsl[0]])
        if c in STUFF: continue
        a = P[idsl]
        obj_of_point[idsl] = len(objs) + 1
        sm = int(np.bitwise_or.reduce(mask[idsl])) if True else 0
        sv = [int(j) for j in range(len(kfs)) if (sm >> j) & 1]
        objs.append({'instance_id': 'sem_%s_%03d' % (LABELS[c]['en'].replace(' ', '_'), len(objs) + 1), 'class_id': c,
                     'class_en': LABELS[c]['en'], 'class_zh': LABELS[c]['zh'], 'color': LABELS[c]['color'], 'kind': 'thing',
                     'centroid': [round(float(x), 4) for x in a.mean(0)], 'bbox_min': [round(float(x), 4) for x in a.min(0)],
                     'bbox_max': [round(float(x), 4) for x in a.max(0)], 'n_points': int(len(idsl)),
                     'confidence': round(float(avgp[idsl].mean()), 4), 'support_views': round(float(support[idsl].mean()), 2),
                     'votes': int(sum(int(support[i]) for i in idsl)), 'source_views': sv[:12],
                     'source_frame_ids': [int(kfs[j].get('frame', j)) for j in sv[:12]]})
    objs.sort(key=lambda o: -o['n_points'])
    # point indices in object refer to old ids; okay (centroid etc only)
    classes = []
    for k, L in enumerate(LABELS):
        cnt = int((known & (top == k)).sum())
        classes.append({'id': k, 'en': L['en'], 'zh': L['zh'], 'color': L['color'], 'kind': 'stuff' if k in STUFF else 'thing',
                        'count': cnt, 'pct': round(100.0 * cnt / max(1, N), 2), 'support_mean': round(float(support[known & (top == k)].mean()) if cnt else 0, 2)})
    out = {'schema': 'xunjing.v25.reference_map.v1', 'world_id': MAPID, 'map_id': MAPID,
           'source': 'Python host reference mirror of SemanticMapEngine algorithm; NOT the Android output',
           'model': {'id': MODEL_ID, 'domain': 'Isaac synthetic warehouse only', 'classes': NC, 'miou_target': 0.9385, 'quality': 'synthetic_domain_only'},
           'evidence': {'keyframes_used': len(frame_stats), 'keyframes_total': len(kfs), 'points_source': 'dense_points.ply',
                        'candidates': N, 'points_after_visibility_vote': int((tot > 0).sum()), 'views': len(frame_stats)},
           'params': {'min_conf': MIN_CONF, 'min_votes': MIN_VOTES, 'min_share': MIN_SHARE, 'z_buffer': [GRID_W, GRID_H], 'z_tolerance_rel': REL_TOL,
                      'z_tolerance_abs': round(abstol, 4), 'z_buffer_3x3': True, 'cluster_voxel': ot, 'min_object_points': MIN_OBJ,
                      'classes': NC, 'stuff_ids': sorted(STUFF), 'semantic_grid': [GRID_W, GRID_H], 'bbox_diag': round(diag, 3)},
           'coverage': {'candidates': N, 'known': int(known.sum()), 'known_pct': round(100.0 * known.sum() / N, 2),
                        'unknown': int(N - known.sum()), 'unknown_pct': round(100.0 * (N - known.sum()) / N, 2),
                        'unknown_reasons': reasons, 'obj_points': int(sum(o['n_points'] for o in objs))},
           'classes': classes, 'objects': [dict(o, object_index=i + 1) for i, o in enumerate(objs)],
           'frame_stats': frame_stats[:3] + frame_stats[-2:],
           'not_claimed': ['host reference only; synthetic Isaac warehouse; no 3D GT mIoU', 'not Android/A VD run', 'not navigation/safety']}
    json.dump(out, open(OUT, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(json.dumps({'N': N, 'diag': round(diag, 3), 'voxel': ot, 'known': int(known.sum()), 'known_pct': out['coverage']['known_pct'],
                      'unknown_pct': out['coverage']['unknown_pct'], 'unknown_reasons': reasons,
                      'classes': [(c['en'], c['count']) for c in classes],
                      'n_objects': len(objs), 'objects': [(o['class_en'], o['n_points'], o['centroid']) for o in objs[:12]]}, ensure_ascii=False, indent=1))

if __name__ == '__main__':
    main()
