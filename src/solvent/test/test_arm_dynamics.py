"""arm_dynamics: 토크(RNEA)·시간 계획·균형 판정을 독립 계산과 비교한다."""

from pathlib import Path

import numpy as np
import pytest
from solvent.arm.arm_dynamics import (ArmDynamics, check_motion, combine_inertias, DynamicsLimits,
                                      GRAVITY_MPS2, LinkInertia, load_dynamics_config, point_mass,
                                      support_margin_m, time_parameterize)
from solvent.arm.m0609_kinematics import ArmModel, make_pose
import yaml

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
MOUNT_M = (0.3, 0.0, 0.7158)
HOME_RAD = [0.0, -0.785, -0.785, 0.0, -1.571, 0.0]
REACH_FORWARD_RAD = [0.0, 1.4, 0.4, 0.0, 1.2, 0.0]     # 팔을 앞으로 멀리 뻗은 자세
POSES = [np.zeros(6), np.array(HOME_RAD), np.array([0.3, 0.7, 1.2, -0.5, 0.9, 0.4]),
         np.array(REACH_FORWARD_RAD)]
STEP = 1e-6


def _dynamics(payload=None) -> ArmDynamics:
    return ArmDynamics(ArmModel(make_pose(MOUNT_M)), payload=payload)


def _com_and_rot(dyn: ArmDynamics, q) -> list:
    frames = dyn.model.link_frames(q)[1:7]
    return [(f[:3, :3] @ np.asarray(link.com_m) + f[:3, 3], f[:3, :3])
            for f, link in zip(frames, dyn.links)]


def _potential(dyn: ArmDynamics, q) -> float:
    pairs = zip(_com_and_rot(dyn, q), dyn.links)
    return sum(link.mass_kg * GRAVITY_MPS2 * com[2] for (com, _), link in pairs)


@pytest.mark.parametrize('q', POSES)
def test_gravity_torque_is_potential_gradient(q):
    dyn = _dynamics()
    numeric = np.array([(_potential(dyn, q + STEP * e) - _potential(dyn, q - STEP * e))
                        / (2 * STEP) for e in np.eye(6)])
    assert np.allclose(dyn.gravity_torques(q), numeric, atol=1e-4)


def test_no_gravity_no_motion_no_torque():
    torques, force, moment = _dynamics().joint_wrenches(POSES[2], gravity=False)
    assert np.allclose(torques, 0) and np.allclose(force, 0) and np.allclose(moment, 0)


def test_base_force_carries_whole_arm_weight():
    dyn = _dynamics(point_mass(2.0, (0, 0, 0.3)))
    _, force, _ = dyn.joint_wrenches(POSES[2])
    total = sum(link.mass_kg for link in dyn.links)
    assert force == pytest.approx([0.0, 0.0, total * GRAVITY_MPS2], abs=1e-6)


def _mass_matrix(dyn: ArmDynamics, q) -> np.ndarray:
    return np.column_stack([dyn.joint_wrenches(q, np.zeros(6), e, gravity=False)[0]
                            for e in np.eye(6)])


def _kinetic_energy(dyn: ArmDynamics, q, qd, dt=1e-6) -> float:
    """링크 무게중심 속도·각속도를 유한 차분으로 구해 운동 에너지 (RNEA 와 독립)."""
    now, later = _com_and_rot(dyn, q), _com_and_rot(dyn, q + qd * dt)
    energy = 0.0
    for (c0, r0), (c1, r1), link in zip(now, later, dyn.links):
        v = (c1 - c0) / dt
        skew = (r1 @ r0.T - np.eye(3)) / dt
        w = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
        energy += 0.5 * link.mass_kg * v @ v + 0.5 * w @ (r0 @ link.matrix() @ r0.T) @ w
    return energy


@pytest.mark.parametrize('q', POSES)
def test_mass_matrix_matches_kinetic_energy(q):
    dyn = _dynamics(point_mass(1.5, (0.0, 0.05, 0.3)))
    mass = _mass_matrix(dyn, q)
    assert np.allclose(mass, mass.T, atol=1e-8)
    assert np.all(np.linalg.eigvalsh(mass) > 0)
    qd = np.array([0.4, -0.3, 0.5, 0.8, -0.6, 1.0])
    assert 0.5 * qd @ mass @ qd == pytest.approx(_kinetic_energy(dyn, q, qd), rel=1e-4)


def test_power_equals_energy_rate_without_gravity():
    """τ·q̇ = dE/dt (중력 없이): 원심·코리올리 항까지 맞는지."""
    dyn = _dynamics()
    q = POSES[2]
    qd = np.array([0.5, -0.4, 0.6, 0.3, -0.7, 0.2])
    qdd = np.array([0.2, 0.1, -0.3, 0.4, 0.0, -0.2])
    torques = dyn.joint_wrenches(q, qd, qdd, gravity=False)[0]
    dt = 1e-5

    def energy(t):
        return _kinetic_energy(dyn, q + qd * t + 0.5 * qdd * t * t, qd + qdd * t)
    assert torques @ qd == pytest.approx((energy(dt) - energy(-dt)) / (2 * dt), rel=2e-3)


def test_combine_point_masses():
    total = combine_inertias([point_mass(1.0, (0.1, 0, 0)), point_mass(1.0, (-0.1, 0, 0))])
    assert total.mass_kg == pytest.approx(2.0)
    assert total.com_m == pytest.approx((0, 0, 0))
    assert total.matrix().diagonal() == pytest.approx([0.0, 0.02, 0.02])
    with pytest.raises(ValueError):
        combine_inertias([point_mass(0.0, (0, 0, 0))])


def test_time_parameterize_respects_limits_and_rests():
    limits = DynamicsLimits()
    path = [np.zeros(6), np.array(HOME_RAD), np.array(REACH_FORWARD_RAD)]
    samples = time_parameterize(path, limits)
    vel = np.radians(limits.joint_velocity_limits_dps) * limits.velocity_scale
    acc = np.radians(limits.joint_accel_limits_dps2) * limits.accel_scale
    assert np.allclose(samples[0][1], path[0]) and np.allclose(samples[-1][1], path[-1])
    assert np.allclose(samples[0][2], 0) and np.allclose(samples[-1][2], 0)
    times = [s[0] for s in samples]
    assert times == sorted(times)
    for _, _, qd, qdd in samples:
        assert np.all(np.abs(qd) <= vel + 1e-9) and np.all(np.abs(qdd) <= acc + 1e-9)
    with pytest.raises(ValueError):
        time_parameterize([np.zeros(6)], limits)


def test_home_to_look_passes_and_heavy_reach_fails():
    limits = DynamicsLimits()
    ok = check_motion(_dynamics(), [HOME_RAD, POSES[2]], limits)
    assert ok.ok and ok.duration_s > 0 and max(ok.peak_torque_ratio) < limits.max_torque_ratio
    heavy = check_motion(_dynamics(point_mass(8.0, (0, 0, 0.5))),
                         [HOME_RAD, REACH_FORWARD_RAD], limits)
    assert not heavy.ok and 'joint_2' in heavy.message


def test_support_point_static_is_combined_com():
    dyn = _dynamics()
    limits = DynamicsLimits()
    q = POSES[2]
    point = dyn.support_point(q, limits)
    weights = [(limits.base_mass_kg, np.asarray(limits.base_com_m))]
    weights += [(link.mass_kg, com) for (com, _), link in zip(_com_and_rot(dyn, q), dyn.links)]
    com = sum(m * c for m, c in weights) / sum(m for m, _ in weights)
    assert point == pytest.approx(com[:2], abs=1e-9)
    assert support_margin_m(point, limits.body_half_m) > limits.min_support_margin_m
    assert support_margin_m((0.6, 0.0), (0.466, 0.395)) < 0


def test_config_file_loads():
    data = yaml.safe_load((CONFIG_DIR / 'arm_dynamics.yaml').read_text())
    params = data['arm_dynamics']['ros__parameters']
    limits, payload = load_dynamics_config(params)
    assert limits.max_torque_ratio == params['max_torque_ratio']
    assert payload is None
    _, payload = load_dynamics_config(dict(params, payload_mass_kg=2.0))
    assert isinstance(payload, LinkInertia) and payload.mass_kg == 2.0


@pytest.mark.parametrize('bad', [{'velocity_scale': 0.0}, {'max_torque_ratio': 1.5},
                                 {'joint_effort_limits_nm': [1.0] * 5}, {'typo_key': 1}])
def test_bad_config_rejected(bad):
    with pytest.raises(ValueError):
        DynamicsLimits.from_dict(bad)
