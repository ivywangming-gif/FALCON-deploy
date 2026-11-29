import subprocess,time,json
from pathlib import Path
root=Path('/home/ivy/robotics/FALCON-deploy');out=root/'evidence/final-remote-validation';results=[]
cases=[('M-basic-default',['--seconds','142','--remote-scenario','basic']),('A-basic-default',['--variant','A','--seconds','142','--remote-scenario','basic']),('M-basic-perturbed',['--initial','perturbed','--seconds','142','--remote-scenario','basic']),('M-basic-upper',['--initial','upper-perturbed','--seconds','142','--remote-scenario','basic']),('M-nonneutral',['--seconds','22','--remote-scenario','nonneutral','--release-at','13.5']),('M-held',['--seconds','26','--remote-scenario','held']),('M-pause',['--seconds','30','--remote-scenario','pause']),('A-pause',['--variant','A','--seconds','30','--remote-scenario','pause']),('M-dropout',['--seconds','25','--remote-scenario','dropout','--observe-after-s','6'])]
for name,args in cases:
 command=['unshare','-Urn','bash','-lc','ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" "$@"','falcon','scripts/dds_sim2sim.py','--grounded','--output',str(out/name),*args]
 started=time.monotonic()
 with (out/(name+'-console.log')).open('x') as log:r=subprocess.run(command,cwd=root,stdout=log,stderr=subprocess.STDOUT)
 summary=json.loads((out/name/'summary.json').read_text()) if (out/name/'summary.json').exists() else None
 result=dict(name=name,args=args,exitcode=r.returncode,wall_s=time.monotonic()-started,summary=summary);results.append(result)
 (out/'series-summary.json').write_text(json.dumps(results,indent=2))
 print(json.dumps(dict(name=name,exitcode=r.returncode,wall_s=result['wall_s'],controller=None if not summary else summary.get('controller',{}).get('result',{}).get('status'),reason=None if not summary else summary.get('controller',{}).get('result',{}).get('reason'),sim=None if not summary else {k:summary['sim'].get(k) for k in ['status','last_elapsed_s','fall','command_callbacks']})),flush=True)
