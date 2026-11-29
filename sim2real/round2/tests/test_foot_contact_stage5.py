"""Independent foot-contact measurement tests; no policy, SDK or networking.

The original scene places left collision spheres in fixed dummy_lf_* child
bodies, unlike the right spheres. Name matching or direct-body equality misses
the left foot. Measurements must follow the complete ankle-roll subtree.
"""

from types import SimpleNamespace

import numpy as np

from sim2real.minimal.config import load_config
from sim2real.minimal.runner import LogicalClock, MujocoRobot


def descendant(model, body, ancestor):
    while body:
        if body == ancestor:
            return True
        body = int(model.body_parentid[body])
    return False


def independent_foot_geometry(robot):
    expected = {}
    for side in ("left", "right"):
        ancestor = robot.model.body(side + "_ankle_roll_link").id
        expected[side] = {
            geom
            for geom in range(robot.model.ngeom)
            if descendant(robot.model, int(robot.model.geom_bodyid[geom]), ancestor)
        }
    return expected


def independent_ground_contact_counts(robot, geometry):
    counts = {"left": 0, "right": 0}
    for contact in robot.data.contact[: robot.data.ncon]:
        first, second = int(contact.geom1), int(contact.geom2)
        if (
            int(robot.model.geom_bodyid[first]) != 0
            and int(robot.model.geom_bodyid[second]) != 0
        ):
            continue
        for side, ids in geometry.items():
            if first in ids or second in ids:
                counts[side] += 1
    return counts


def test_foot_geometry_includes_fixed_children_and_excludes_ankle_pitch_parent():
    robot = MujocoRobot(load_config(), LogicalClock())
    try:
        expected = independent_foot_geometry(robot)
        assert robot.foot_geoms == expected
        assert not (expected["left"] & expected["right"])
        left_child = {
            geom
            for geom in expected["left"]
            if robot.model.body(int(robot.model.geom_bodyid[geom])).name.startswith(
                "dummy_lf_"
            )
        }
        assert len(left_child) == 4
        assert left_child <= robot.foot_geoms["left"]
        for side in ("left", "right"):
            parent = robot.model.body(side + "_ankle_pitch_link").id
            assert all(
                int(robot.model.geom_bodyid[geom]) != parent
                for geom in robot.foot_geoms[side]
            )
    finally:
        robot.close()


def test_actual_mujoco_left_child_ground_contacts_are_counted():
    robot = MujocoRobot(load_config(), LogicalClock())
    try:
        robot.support = False
        geometry = independent_foot_geometry(robot)
        child = {
            geom
            for geom in geometry["left"]
            if robot.model.body(int(robot.model.geom_bodyid[geom])).name.startswith(
                "dummy_lf_"
            )
        }
        # A geometry diagnosis only: lowering a MuJoCo free base creates real
        # contacts, not a commanded robot maneuver or a physical safety test.
        for height in (0.77, 0.74, 0.70, 0.65):
            robot.data.qpos[2] = height
            robot.mujoco.mj_forward(robot.model, robot.data)
            expected = independent_ground_contact_counts(robot, geometry)
            if expected["left"] > 0 and expected["right"] > 0:
                break
        assert expected["left"] > 0 and expected["right"] > 0
        assert any(
            (int(c.geom1) in child and int(robot.model.geom_bodyid[int(c.geom2)]) == 0)
            or (
                int(c.geom2) in child
                and int(robot.model.geom_bodyid[int(c.geom1)]) == 0
            )
            for c in robot.data.contact[: robot.data.ncon]
        )
        assert robot.foot_contacts() == expected
        from sim2real.round2.study_simulation import foot_contacts

        counts, normal_force = foot_contacts(robot)
        np.testing.assert_array_equal(counts, [expected["left"], expected["right"]])
        assert np.isfinite(normal_force).all()
        assert (normal_force > 0).all()
    finally:
        robot.close()


def test_non_world_foot_collisions_are_not_ground_support_contacts():
    robot = MujocoRobot(load_config(), LogicalClock())
    try:
        geometry = independent_foot_geometry(robot)
        left = next(iter(geometry["left"]))
        right = next(iter(geometry["right"]))
        floor = next(
            g for g in range(robot.model.ngeom) if int(robot.model.geom_bodyid[g]) == 0
        )
        classification = SimpleNamespace(
            model=robot.model,
            foot_geoms=robot.foot_geoms,
            data=SimpleNamespace(
                ncon=2,
                contact=[
                    SimpleNamespace(geom1=left, geom2=right),
                    SimpleNamespace(geom1=floor, geom2=left),
                ],
            ),
        )
        # This unit case isolates classification; the previous test uses real
        # MuJoCo contacts to establish actual fixed-child sensor coverage.
        assert MujocoRobot.foot_contacts(classification) == {"left": 1, "right": 0}
    finally:
        robot.close()
