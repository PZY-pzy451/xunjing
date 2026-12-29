import json,numpy as np,re
from pathlib import Path
d=Path(__file__).resolve().parent
j=json.loads((d/'joint.json').read_text())
cfg=(d.parent/'bc19/estimated.yaml').read_text().replace('bc19_est_rt','bc20_est_rt')
T=np.eye(4)
T[:3,:3]=j['rotation_bc']
T[:3,3]=j['results']['all']['tbc']
cfg=re.sub(r'data: \[[^\]]+\]', 'data: '+json.dumps(T.ravel().tolist()),cfg,count=1)
(d/'estimated.yaml').write_bytes(cfg.encode())
