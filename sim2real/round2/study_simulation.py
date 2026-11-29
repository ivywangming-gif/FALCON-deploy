"""Retained C-version contact measurement, without the historical study runner.

Only local MuJoCo data is read. Fixed child collision geoms belong to the same
ankle-roll subtree used by MujocoRobot; no policy or SDK is initialized here.
"""

import numpy as np


def foot_contacts(robot):
    counts = np.zeros(2, dtype=int)
    normal = np.zeros(2)
    for index in range(robot.data.ncon):
        contact = robot.data.contact[index]
        pair = [
            robot.model.geom_bodyid[contact.geom1],
            robot.model.geom_bodyid[contact.geom2],
        ]
        if 0 not in pair:
            continue
        geoms = {int(contact.geom1), int(contact.geom2)}
        for side, name in enumerate(("left", "right")):
            if geoms & robot.foot_geoms[name]:
                force = np.zeros(6)
                robot.mujoco.mj_contactForce(robot.model, robot.data, index, force)
                counts[side] += 1
                normal[side] += abs(force[0])
    return counts, normal
