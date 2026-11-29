from pathlib import Path
import json,subprocess,sys
root=Path('/home/ivy/robotics/FALCON-deploy');ev=root/'evidence/final-remote-validation'
names=['M-grounded-default','A-grounded-default','M-grounded-perturbed','M-grounded-upper']
for n in names:
    assert json.loads((ev/n/'summary.json').read_text())['experiment_status']=='PASS',n
more=['M-ground-contact-probe','A-ground-contact-probe','M-ground-contact-short','A-ground-contact-short']
def run(args,log):
    print('start',args,flush=True)
    with (ev/log).open('x') as f:subprocess.run([sys.executable,*args],cwd=root,stdout=f,stderr=subprocess.STDOUT,check=True)
    print('done',log,flush=True)
run(['evidence/final-remote-validation/tools/contact_boundaries.py',*[str(ev/n) for n in names+more],'--out',str(ev/'ground-contact-boundaries.json')],'contact-boundaries-console.log')
contacts=json.loads((ev/'ground-contact-boundaries.json').read_text())
for n in names:
    assert next(x for x in contacts['runs'] if Path(x['run']).name==n)['pre_START_both_floor_geometry_all'],n
run(['evidence/final-remote-validation/tools/analyze.py',*[str(ev/n) for n in names+more],'--out',str(ev/'analysis-grounded')],'analysis-grounded-console.log')
old=ev/'videos';preserved=ev/'videos-release-11p1'
assert not preserved.exists()
old.rename(preserved)
(preserved/'relocation.json').write_text(json.dumps(dict(original_directory=str(old),preserved_directory=str(preserved),reason='Retain complete11.1s release videos. Required final paths now render verified bothfeet before START11.0s release trajectories. Original manifest absolute output paths describe the original location; bytes and source paths unchanged.'),indent=2)+'\n')
run(['evidence/final-remote-validation/tools/render.py','--modified',str(ev/'M-grounded-default'),'--original',str(ev/'A-grounded-default'),'--pause-modified',str(ev/'M-pause'),'--pause-original',str(ev/'A-pause'),'--out',str(ev/'videos')],'render-grounded-console.log')
