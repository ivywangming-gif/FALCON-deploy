import subprocess,json,time,hashlib
from pathlib import Path
root=Path('/home/ivy/robotics/FALCON-deploy');ev=root/'evidence/remote-disconnect-validation'
cases=[(f'M-{direction}', ['--remote-scenario','disconnect-'+direction]) for direction in ['static','forward','lateral','yaw','combo']]
cases += [('M-button-return',['--remote-scenario','button-return','--seconds','27']),
          ('M-state-and-remote',['--remote-scenario','disconnect-forward','--state-stop-at','19','--observe-after-s','4']),
          ('M-sdk-and-remote',['--remote-scenario','disconnect-forward','--command-disconnect-at','19','--observe-after-s','4']),
          ('M-state-after-pause',['--remote-scenario','disconnect-forward','--state-stop-at','21','--observe-after-s','4']),
          ('M-sdk-after-pause',['--remote-scenario','disconnect-forward','--command-disconnect-at','21','--observe-after-s','4'])]
frozen={p:hashlib.sha256((root/p).read_bytes()).hexdigest() for p in ['sim2real/minimal/engine.py','scripts/dds_sim2sim.py']}
(ev/'frozen-candidate.json').write_text(json.dumps(dict(base='7dcb8c6',files=frozen,real_robot_authorized=False),indent=2)+'\n')
results=[]
for name,args in cases:
    assert all(hashlib.sha256((root/p).read_bytes()).hexdigest()==h for p,h in frozen.items())
    command=['unshare','-Urn','bash','-lc','ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" "$@"','falcon','scripts/dds_sim2sim.py','--variant','M','--seconds','40','--grounded','--release-at','11.0','--output',str(ev/name),*args]
    started=time.monotonic()
    with (ev/(name+'-console.log')).open('x') as f:r=subprocess.run(command,cwd=root,stdout=f,stderr=subprocess.STDOUT)
    summary=json.loads((ev/name/'summary.json').read_text()) if (ev/name/'summary.json').exists() else None
    results.append(dict(name=name,command=command,exitcode=r.returncode,wall_s=time.monotonic()-started,summary=summary))
    (ev/'series-summary.json').write_text(json.dumps(results,indent=2)+'\n')
    print(name,r.returncode,summary.get('experiment_status') if summary else 'NORESULT',summary['sim']['fall'] if summary else '',flush=True)
