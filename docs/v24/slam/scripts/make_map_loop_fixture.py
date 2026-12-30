#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build v24-C host fixtures for the saved-map loop post-processor.

real40:
  The real v21 40-keyframe EuRoC record (map_20261229_110651) + app assets
  images frame_000..117 -> keyframes/frame_XXXX.jpg.  Forward-only; no revisit.

revisit_same_scale / revisit_scale_1p10:
  SYNTHETIC revisit fixture built from the same real 40 KFs:
    seg0 = forward 40 KFs (original poses)
    seg1 = reversed 40 KFs (images are the real images again; poses copied from
           the matching forward KF; for scale_1p10 seg1 translation is multiplied
           by 1.10 to simulate a monocular cross-segment scale drift).
  NOT a real-world loop / NOT a real ATE claim: this only exercises the
  cross-segment Sim3 + pose-graph math under known ground truth.
"""
import argparse, json, os, shutil, sys

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--record', required=True)
    ap.add_argument('--assets', required=True)
    ap.add_argument('--out-root', required=True)
    a = ap.parse_args()
    os.makedirs(a.out_root, exist_ok=True)
    mp = json.load(open(os.path.join(a.record, 'map.json'), encoding='utf-8'))
    dk = json.load(open(os.path.join(a.record, 'dense_keyframes.json'), encoding='utf-8'))

    def write_forward(dst):
        os.makedirs(os.path.join(dst, 'keyframes'), exist_ok=True)
        m = json.loads(json.dumps(mp)); d = json.loads(json.dumps(dk))
        for fr in d['frames']:
            rel = fr['image_rel']
            src = os.path.join(a.assets, 'frame_%03d.jpg' % int(fr['frame']))
            out = os.path.join(dst, rel)
            os.makedirs(os.path.dirname(out), exist_ok=True)
            shutil.copyfile(src, out)
        json.dump(m, open(os.path.join(dst, 'map.json'), 'w', encoding='utf-8'), ensure_ascii=False)
        json.dump(d, open(os.path.join(dst, 'dense_keyframes.json'), 'w', encoding='utf-8'), ensure_ascii=False)
        return m, d

    real = os.path.join(a.out_root, 'real40')
    write_forward(real)

    for name, scale in [('revisit_same_scale', 1.0), ('revisit_scale_1p10', 1.10)]:
        dst = os.path.join(a.out_root, name)
        m, d = write_forward(dst)
        fwd = list(d['frames'])
        fwd_sorted = sorted(fwd, key=lambda x: int(x['frame']))
        ret = []
        for r in range(len(fwd_sorted)):
            src = fwd_sorted[len(fwd_sorted) - 1 - r]
            fr = json.loads(json.dumps(src))
            fr['seq'] = len(fwd) + r
            fr['frame'] = 120 + 3 * r
            fr['ts_ns'] = int(src['ts_ns']) + (120 + 3 * r) * 1000000
            fr['segment_id'] = 1
            fr['twc'] = [float(v) * scale for v in src['twc']]
            fr['source'] = 'synthetic_revisit'
            fr['note'] = 'SYNTHETIC revisit fixture (reversed real image/pose); not a real loop'
            ret.append(fr)
        for fr in fwd_sorted:
            fr['segment_id'] = 0
        d['frames'] = fwd_sorted + ret
        d['keyframe_count'] = len(d['frames'])
        d['synthetic_revisit_fixture'] = True
        d['synthetic_revisit_scale'] = scale
        d['note'] = ('SYNTHETIC revisit fixture for v24-C post-processing tests: '
                     'seg0 forward KFs 0..117; seg1 reversed KFs frames 120..237, '
                     'same real images/poses; scale=%.3f applied to seg1 twc. '
                     'Not real-world loop/ATE evidence.' % scale)
        m['id'] = 'map_20261229_110651_' + name
        m['synthetic_revisit_fixture'] = True
        m['synthetic_revisit_scale'] = scale
        m['note'] = d['note']
        json.dump(m, open(os.path.join(dst, 'map.json'), 'w', encoding='utf-8'), ensure_ascii=False)
        json.dump(d, open(os.path.join(dst, 'dense_keyframes.json'), 'w', encoding='utf-8'), ensure_ascii=False)
        print(name, 'kfs', len(d['frames']), 'forward', len(fwd_sorted), 'return', len(ret), 'scale', scale)
    print('real40 done; kfs', len(dk['frames']))

if __name__ == '__main__':
    main()
