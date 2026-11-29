"""Offline contact geometry at startup boundaries; never integrate physics."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np
import mujoco

root=Path(__file__).resolve().parents[3]

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def inspect(path,model):
    rows=[json.loads(x) for x in (path/'physics.jsonl').open()]
    spec=json.loads((path/'spec.json').read_text())
    events=spec.get('remote_events',[])
    start=next((r['at'] for r in events if r['keys']==4),None)
    data=mujoco.MjData(model)
    feet={}
    for side in ['left','right']:
        ancestor=model.body(side+'_ankle_roll_link').id; geoms=set()
        for g,b in enumerate(model.geom_bodyid):
            while b and b!=ancestor:b=model.body_parentid[b]
            if b==ancestor:geoms.add(g)
        feet[side]=geoms
    # This scene's only plane is floor. Require a plane on world body.
    floor={g for g in range(model.ngeom) if model.geom_bodyid[g]==0 and model.geom_type[g]==mujoco.mjtGeom.mjGEOM_PLANE}
    assert floor
    def geometry(row):
        data.qpos[:]=row['qpos'];data.qvel[:]=0;mujoco.mj_forward(model,data)
        pairs={s:[] for s in feet}
        for c in data.contact[:data.ncon]:
            for side,geoms in feet.items():
                if (c.geom1 in floor and c.geom2 in geoms) or (c.geom2 in floor and c.geom1 in geoms):
                    pairs[side].append(dict(geom1=int(c.geom1),geom2=int(c.geom2),distance_m=float(c.dist)))
        return dict(elapsed=row['elapsed'],height=row['height'],rpy=row['rpy'],support=row['support'],
                    original_logged_contact_count=row['contact_count'],original_logged_contact_force=row['contact_force'],
                    applied_support_force=row['applied_support_force'],recomputed_floor_foot_pairs=pairs)
    fixed=[r for r in rows if r['support']]; free=[r for r in rows if not r['support']]
    before=[r for r in rows if start is not None and r['elapsed']<start]
    selected={}
    for label,r in [('last_fixture',fixed[-1] if fixed else None),('first_unsupported',free[0] if free else None),('last_before_START',before[-1] if before else None),('first_at_or_after_START',next((r for r in rows if start is not None and r['elapsed']>=start),None))]:
        if r:selected[label]=geometry(r)
    pre=[r for r in rows if start is not None and start-.06<=r['elapsed']<start]
    pre_geometry=[geometry(r) for r in pre]
    return dict(run=str(path),release_at=spec['release_at'],START_at=start,selected=selected,pre_START_last_60ms=pre_geometry,
                pre_START_both_floor_geometry_all=bool(pre_geometry) and all(all(x['recomputed_floor_foot_pairs'][s] for s in feet) for x in pre_geometry),
                initial_qpos=json.loads((path/'sim.json').read_text())['initial_qpos'],
                sources_sha256={f:sha(path/f) for f in ['spec.json','physics.jsonl','sim.json']})

def main():
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    scene=root/'humanoidverse/data/robots/g1/scene_g1_29dof_freebase.xml';model=mujoco.MjModel.from_xml_path(str(scene))
    result=dict(method='Saved post-step qpos + mj_forward only; no integration or inferred original contact loads. Floor-pair geometry may differ from original pre-integration contact state.',
                original_force_note='Logged per-foot contact-force sums are separate original bridge observations; fresh forward forces are deliberately not reported.',scene_sha256=sha(scene),runs=[inspect(r.resolve(),model) for r in a.runs])
    with a.out.open('x') as f:json.dump(result,f,indent=2)
if __name__=='__main__':main()
