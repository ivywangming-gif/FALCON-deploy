import subprocess,time,json
from pathlib import Path
root=Path('/home/ivy/robotics/FALCON-deploy');out=root/'evidence/final-remote-validation';results=[]
cases=[('M-grounded-default','M','default'),('A-grounded-default','A','default'),('M-grounded-perturbed','M','perturbed'),('M-grounded-upper','M','upper-perturbed')]
for name,variant,initial in cases:
    command=['unshare','-Urn','bash','-lc','ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" "$@"','falcon','scripts/dds_sim2sim.py','--variant',variant,'--grounded','--seconds','142','--remote-scenario','basic','--initial',initial,'--support','fixed','--release-at','11.0','--output',str(out/name)]
    started=time.monotonic()
    with (out/(name+'-console.log')).open('x') as log:r=subprocess.run(command,cwd=root,stdout=log,stderr=subprocess.STDOUT)
    summary=json.loads((out/name/'summary.json').read_text()) if (out/name/'summary.json').exists() else None
    result=dict(name=name,args=command,exitcode=r.returncode,wall_s=time.monotonic()-started,summary=summary);results.append(result)
    (out/'grounded-series-summary.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(dict(name=name,exitcode=r.returncode,wall_s=result['wall_s'],status=summary.get('experiment_status'),fall=summary['sim']['fall'],callbacks=summary['sim']['command_callbacks'])),flush=True)
