#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""External evaluation for v24-C saved-map loop post-processing (GT is NOT used by algorithm).
- real40: EuRoC MH01 state_groundtruth_estimate0 (body position) at map timestamps that overlap GT;
  Umeyama Sim3 alignment is fitted separately for original/corrected (posthoc), ATE RMSE/median.
- synthetic revisit fixtures: compare corrected seg1 poses against GT = original forward poses
  (the fixture is synthetic; numbers are a sanity check, not a real-world loop/ATE claim).
"""
import argparse, json, os
import numpy as np


def umeyama(src, dst):
    mu1 = src.mean(0); mu2 = dst.mean(0)
    H = (src - mu1).T @ (dst - mu2)
    U, S, Vt = np.linalg.svd(H)
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    s = float((S * np.diag(D)).sum() / ((src - mu1) ** 2).sum())
    t = mu2 - s * R @ mu1
    return s, R, t


def ate(P, Q):
    s, R, t = umeyama(P, Q)
    e = np.linalg.norm(s * (R @ P.T).T + t - Q, axis=1)
    return {'rmse_mm': round(float(np.sqrt(np.mean(e ** 2)) * 1000), 3),
            'median_mm': round(float(np.median(e) * 1000), 3),
            'max_mm': round(float(np.max(e) * 1000), 3),
            'sim3_scale': round(float(s), 6)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--record', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--out-root', required=True)
    ap.add_argument('--out-json', required=True)
    a = ap.parse_args()
    m = json.load(open(os.path.join(a.record, 'map.json'), encoding='utf-8'))
    tr = m['trajectory']; ts = np.array([int(r['ts_ns']) for r in tr], dtype=np.int64)
    gt = []
    for line in open(a.gt, encoding='utf-8'):
        if line.startswith('#'): continue
        v = line.strip().split(',')
        gt.append((int(v[0]), np.array(list(map(float, v[1:4])))))
    gtt = np.array([x[0] for x in gt])
    # EuRoC GT starts ~1.075 s after cam0; only rows inside GT time span are evaluated.
    ok = (ts >= gtt[0] - 1e6) & (ts <= gtt[-1] + 1e6)
    idx = np.clip(np.searchsorted(gtt, ts), 1, len(gtt) - 1)
    ch = np.where(np.abs(gtt[idx - 1] - ts) < np.abs(gtt[idx] - ts), idx - 1, idx)
    Q = np.array([gt[i][1] for i in ch])
    Po = np.array([r['twc'] for r in tr])
    cor = np.array([[float(x) for x in l.split()] for l in open(os.path.join(a.out_root, 'real40', 'corrected_trajectory_tum.txt'))])
    Pc = cor[:, 1:4]
    real = {
        'method': 'posthoc evaluation only; GT never read by map-loop algorithm',
        'gt': 'EuRoC MH01 state_groundtruth_estimate0/data.csv (body position)',
        'rows_total': int(len(ts)), 'gt_overlap_rows': int(ok.sum()),
        'original': ate(Po[ok], Q[ok]), 'corrected': ate(Pc[ok], Q[ok]),
        'mean_correction_units': round(float(np.linalg.norm(Pc[ok] - Po[ok], axis=1).mean()), 6),
        'caveat': 'EuRoC GT body vs camera centre lever arm not modelled; posthoc Sim3 alignment per trajectory; '
                  'this is a small forward 120-frame EuRoC clip, not a real-world warehouse loop/ATE claim.'
    }
    syn = {}
    for name in ['revisit_same_scale', 'revisit_scale_1p10']:
        d = json.load(open(os.path.join(a.out_root, name, 'maploop_result.json'), encoding='utf-8'))
        kf = json.load(open(os.path.join(a.out_root, name, 'corrected_keyframes.json'), encoding='utf-8'))['keyframes']
        fwd = [x for x in kf if x['segment_id'] == 0]
        ret = [x for x in kf if x['segment_id'] == 1]
        e0, e1 = [], []
        for r, x in enumerate(ret):
            g = fwd[39 - r]
            e0.append(float(np.linalg.norm(np.array(x['orig_twc']) - np.array(g['orig_twc']))))
            e1.append(float(np.linalg.norm(np.array(x['corrected_twc']) - np.array(g['orig_twc']))))
        syn[name] = {
            'synthetic': True, 'true_scale_ratio_for_seg1_to_ref0': round(1.0 / (1.10 if '1p10' in name else 1.0), 6),
            'estimated_segment_scale_to_ref0': d['segment_scale_to_ref0'],
            'loops': d['accepted_loops'], 'cross_loops': sum(1 for x in d['loops'] if x['cross_seg']),
            'same_seg_loops': sum(1 for x in d['loops'] if not x['cross_seg']),
            'cost_before': d['cost_before'], 'cost_after': d['cost_after'],
            'return_center_err_original_mean': round(float(np.mean(e0)), 5),
            'return_center_err_original_max': round(float(np.max(e0)), 5),
            'return_center_err_corrected_mean': round(float(np.mean(e1)), 5),
            'return_center_err_corrected_max': round(float(np.max(e1)), 5),
            'forward_unchanged': all(float(np.linalg.norm(np.array(x['corrected_twc']) - np.array(x['orig_twc']))) < 1e-9 for x in fwd),
            'caveat': 'synthetic revisit fixture (reversed real image/pose); not a real loop/ATE claim. '
                      'scale error/PnP bias remain; correction is NOT claimed to improve all poses.'
        }
    json.dump({'schema': 'xunjing.v24.maploop.eval.v1', 'real40': real, 'synthetic_revisit': syn},
              open(a.out_json, 'w', encoding='utf-8'), ensure_ascii=False, indent=2)
    print(json.dumps({'real40': real['original'], 'real40_corrected': real['corrected'],
                      'synthetic': syn}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
