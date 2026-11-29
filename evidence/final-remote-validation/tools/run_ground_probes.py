import json,subprocess,time
from pathlib import Path
root=Path('/home/ivy/robotics/FALCON-deploy'); ev=root/'evidence/final-remote-validation'
cases=[('A-ground-contact-probe','A','10.4'),('M-ground-contact-short','M','11.0'),('A-ground-contact-short','A','11.0')]
results=[]
for name,variant,release in cases:
    cmd=['unshare','-Urn','bash','-lc','ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" "$@"','falcon','scripts/dds_sim2sim.py','--variant',variant,'--seconds','18','--remote-scenario','entry','--initial','perturbed','--grounded','--release-at',release,'--output',str(ev/name)]
    start=time.monotonic()
    with (ev/(name+'-console.log')).open('x') as f:r=subprocess.run(cmd,cwd=root,stdout=f,stderr=subprocess.STDOUT)
    result=dict(name=name,exitcode=r.returncode,wall_s=time.monotonic()-start,summary=json.loads((ev/name/'summary.json').read_text()));results.append(result)
    (ev/'ground-contact-summary.json').write_text(json.dumps(results,indent=2)+'\n')
    print(name,r.returncode,result['summary']['sim']['fall'],flush=True)
