"""Re-score frozen outputs, without modifying previous evaluations."""
import sys, subprocess
from pathlib import Path
dst=Path(__file__).resolve().parent
r=dst.parents[1]/'xunjing/slam-research'
for name in ['euroc_600_noba_final','euroc_600_ba_w16_e4','euroc_600_norel_skip150_10','euroc_600_reloc_skip150_10','isaac_100_noba','isaac_100_ba']:
    folder=r/'mono_vo/results_slam'/name
    kind=name.split('_')[0]
    data=r/('datasets/Euroc/MH_01_easy/mav0' if kind=='euroc' else 'isaac_sim/out/warehouse_smoke_01')
    subprocess.run([sys.executable,r/'mono_vo/scripts/evaluate_mono_vo.py','--dataset',kind,'--data-root',data,
        '--traj',folder/'trajectory_tum.txt','--run',folder/'mono_vo_run.json','--frames',folder/'frames.csv',
        '--out',dst/(name+'.json')],check=True,stdout=subprocess.DEVNULL)
sys.path.insert(0,str(r/'dense_refine/scripts'))
import evaluate_refine_fast as ev
ev.res_dir=dst
ev.CASES=[case for case in ev.CASES if case[0] in ('gt_all','midas_invd_oracle_all','mv','mv_bilat_plane')]
ev.main()
