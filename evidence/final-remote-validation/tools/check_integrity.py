from pathlib import Path
import json,hashlib,subprocess
root=Path.cwd();ev=root/'evidence/final-remote-validation';frozen=json.loads((ev/'frozen-source.json').read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
git=lambda p,*a:subprocess.check_output(['git','-C',str(p),*a],text=True).strip()
models={p:{'current':sha(root/p),'original':sha(root.parent/'FALCON-original'/p),'base':hashlib.sha256(subprocess.check_output(['git','show','8b58a36:'+p])).hexdigest()} for p in ['sim2real/models/falcon/g1_29dof.onnx','sim2real/models/falcon/t1_29dof.onnx','sim2real/models/dec_loco/g1_29dof.onnx']}
from sim2real.admission import deployment_digest
r=dict(base='8b58a36',branch=git(root,'branch','--show-current'),production_diff=git(root,'diff','8b58a36','--','sim2real','native','requirements'),asset_diff=git(root,'diff','8b58a36','--','humanoidverse/data/robots/g1'),deployment_digest=deployment_digest(),expected_frozen_digest=frozen['deployment'],original_head=git(root.parent/'FALCON-original','rev-parse','HEAD'),original_dirty=git(root.parent/'FALCON-original','status','--porcelain'),baseline_branch=git(root,'rev-parse','verify/dds-physical-sim2sim'),models=models,frozen_adapter_matches=all(sha(root/p)==h for p,h in frozen['files'].items()),real_robot_authorized=False)
assert not r['production_diff'] and not r['original_dirty'] and r['frozen_adapter_matches'] and all(len(set(x.values()))==1 for x in models.values())
assert not r['asset_diff'] and r['deployment_digest']==r['expected_frozen_digest']
(ev/'final-integrity.json').write_text(json.dumps(r,indent=2)+'\n');print({k:v for k,v in r.items() if k!='models'})
