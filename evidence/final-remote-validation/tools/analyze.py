#!/usr/bin/env python3
"""Offline analysis of the isolated raw-remote DDS experiment traces.

No simulator, deployment or SDK module is imported. Inputs are immutable traces;
the destination must be new. Numerical summaries describe observations and do
not introduce gait, vibration, safety or real-hardware acceptance thresholds.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import numpy as np


NAMES = [
    'left_hip_pitch', 'left_hip_roll', 'left_hip_yaw', 'left_knee',
    'left_ankle_pitch', 'left_ankle_roll', 'right_hip_pitch', 'right_hip_roll',
    'right_hip_yaw', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll',
    'waist_yaw', 'waist_roll', 'waist_pitch', 'left_shoulder_pitch',
    'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow', 'left_wrist_roll',
    'left_wrist_pitch', 'left_wrist_yaw', 'right_shoulder_pitch',
    'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow',
    'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw',
]
WRISTS = [19, 20, 21, 26, 27, 28]
WRIST_REF = [4, 5, 6, 11, 12, 13]
GROUPS = {
    'shoulder_elbow': [15, 16, 17, 18, 22, 23, 24, 25],
    'waist': [12, 13, 14], 'knee': [3, 9], 'ankle': [4, 5, 10, 11],
}
AXES = ['vx_m_s', 'vy_m_s', 'yaw_rad_s']


def json_file(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def records(path):
    if not path.exists():
        return
    with path.open() as source:
        for line_no, line in enumerate(source, 1):
            if line.strip():
                try:
                    yield json.loads(line)
                except (ValueError, TypeError) as exc:
                    raise ValueError(f'{path}:{line_no}: invalid JSON') from exc


def clean(value):
    if isinstance(value, np.ndarray):
        return clean(value.tolist())
    if isinstance(value, np.generic):
        return clean(value.item())
    if isinstance(value, float) and not np.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def write_json(path, value):
    with path.open('x') as dest:
        json.dump(clean(value), dest, indent=2, allow_nan=False)
        dest.write('\n')


def stats(value):
    x = np.asarray(value, dtype=float).reshape(-1)
    x = x[np.isfinite(x)]
    if not x.size:
        return {'n': 0}
    return dict(n=int(x.size), min=float(x.min()), max=float(x.max()),
                mean=float(x.mean()), std=float(x.std()), rms=float(np.sqrt(np.mean(x*x))),
                p2p=float(np.ptp(x)), absmax=float(np.abs(x).max()),
                abs_p95=float(np.quantile(np.abs(x), .95)))


def vector(value, width):
    if value is None:
        return np.full(width, np.nan)
    result = np.asarray(value, dtype=float).reshape(-1)
    return result if result.size == width else np.full(width, np.nan)


def matrix(rows, key, width):
    return np.asarray([vector(row.get(key), width) for row in rows], dtype=float).reshape(-1, width)


def asof(source_time, destination_time):
    """Latest observed source boundary at or before each destination, no future match."""
    return np.searchsorted(source_time, destination_time, side='right') - 1


def spectrum(t, x):
    """Hann periodogram after linear detrend on a uniform sim-time grid."""
    valid = np.isfinite(t) & np.isfinite(x)
    t, x = np.asarray(t)[valid], np.asarray(x)[valid]
    source_samples = len(t)
    if len(t) < 16 or t[-1] <= t[0]:
        return {'available': False, 'reason': 'fewer than 16 finite time samples'}
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return {'available': False, 'reason': 'nonpositive sample period'}
    # A phase/support mask may have holes. Do not interpolate across an excluded
    # interval and manufacture an oscillation. Describe the longest contiguous
    # observed segment, with an explicit sample count and segment boundary.
    boundaries = np.r_[0, np.flatnonzero(np.diff(t) > 1.5*dt)+1, len(t)]
    lo, hi = max(zip(boundaries[:-1], boundaries[1:]), key=lambda pair: pair[1]-pair[0])
    t, x = t[lo:hi], x[lo:hi]
    if len(t) < 16:
        return {'available': False, 'reason': 'longest contiguous segment has fewer than 16 samples',
                'source_samples': source_samples}
    grid = np.arange(t[0], t[-1] + dt*.1, dt)
    if len(grid) < 16:
        return {'available': False, 'reason': 'fewer than 16 uniform samples'}
    y = np.interp(grid, t, x)
    slope, offset = np.polyfit(grid-grid[0], y, 1)
    y = y - (offset + slope*(grid-grid[0]))
    window = np.hanning(len(y))
    power = np.abs(np.fft.rfft(y*window))**2 / ((1/dt)*np.sum(window**2))
    if len(power) > 1:
        power[1:-1 if len(y) % 2 == 0 else None] *= 2
    frequencies = np.fft.rfftfreq(len(y), dt)
    power[0] = 0
    nonzero = np.flatnonzero(frequencies > 0)
    total = float(power.sum())
    peaks = nonzero[np.argsort(power[nonzero])[-3:][::-1]] if total > 0 else np.asarray([], dtype=int)
    cumulative = np.cumsum(power)
    f50 = float(frequencies[np.searchsorted(cumulative, total*.5)]) if total > 0 else None
    return dict(available=True, samples=len(y), source_samples=source_samples,
                contiguous_segment_sim_time_s=[float(t[0]), float(t[-1])], sample_period_sim_s=dt,
                duration_sim_s=float(grid[-1]-grid[0]), nyquist_hz=float(.5/dt),
                frequency_bin_hz=float(1/(len(y)*dt)), linear_trend_units_per_s=float(slope),
                detrended_rms=float(np.sqrt(np.mean(y*y))), median_power_frequency_hz=f50,
                top_bins=[dict(frequency_hz=float(frequencies[i]), power_density=float(power[i])) for i in peaks],
                note='Descriptive single-window periodogram; peaks are FFT bins, not a safety cutoff or diagnosis.')


class Run:
    def __init__(self, path):
        self.path = path.resolve()
        self.spec = json_file(self.path/'spec.json', {})
        self.result = json_file(self.path/'summary.json', {})
        self.sim = json_file(self.path/'sim.json', {})
        self.variant = self.result.get('variant', 'A' if (self.path/'A-control.jsonl').exists() else 'M')
        self.origin = float((self.path/'control-start').read_text())
        physics_keys = {'time', 'elapsed', 'sim_time', 'support', 'qpos', 'qvel', 'target',
                        'pd_request', 'ctrl', 'actuator_force', 'contact_force', 'contact_count',
                        'applied_support_force', 'controller_stopped', 'command_age_s', 'command_count',
                        'command_rx_at', 'applied_command_rx_at', 'remote', 'rpy'}
        self.p = [{k: v for k, v in r.items() if k in physics_keys}
                  for r in records(self.path/'physics.jsonl') if r.get('kind') == 'physics']
        if len(self.p) < 2:
            raise ValueError(f'{path}: physics trace is empty or missing')
        self.pt = np.asarray([r['elapsed'] for r in self.p])
        self.simt = np.asarray([r['sim_time'] for r in self.p])
        if np.any(np.diff(self.pt) <= 0) or np.any(np.diff(self.simt) <= 0):
            raise ValueError(f'{path}: physics sample clocks are not strictly increasing')
        self.qpos = matrix(self.p, 'qpos', 36)
        self.q = self.qpos[:, 7:]
        self.qvel = matrix(self.p, 'qvel', 35)
        self.dq = self.qvel[:, 6:]
        self.target = matrix(self.p, 'target', 29)
        self.request = matrix(self.p, 'pd_request', 29)
        self.applied = matrix(self.p, 'ctrl', 29)
        self.actuator = matrix(self.p, 'actuator_force', 29)
        self.support = np.asarray([bool(r['support']) for r in self.p])
        self.stopped = np.asarray([bool(r.get('controller_stopped')) for r in self.p])
        self.contact = np.asarray([[r.get('contact_force', {}).get(side, np.nan)
                                    for side in ['left', 'right']] for r in self.p])
        self.contact_count = np.asarray([[r.get('contact_count', {}).get(side, np.nan)
                                          for side in ['left', 'right']] for r in self.p])
        w, x, y, z = self.qpos[:, 3:7].T
        self.heading = np.unwrap(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
        heading_cos, heading_sin = np.cos(self.heading), np.sin(self.heading)
        self.actual_velocity = np.column_stack([
            heading_cos*self.qvel[:, 0]+heading_sin*self.qvel[:, 1],
            -heading_sin*self.qvel[:, 0]+heading_cos*self.qvel[:, 1],
            np.gradient(self.heading, self.simt),
        ])
        self.rpy = matrix(self.p, 'rpy', 2)
        self.ctrl = []
        self.control_events = []
        self.pairing = Counter()
        self.timing = []
        self.inputs = {}
        if self.variant == 'M':
            timing_fields = {'actual_start', 'complete', 'planned_release', 'state_sample_at',
                             'state_age_s', 'phase', 'input_armed', 'takeover_pending',
                             'lin_vel_command', 'ang_vel_command', 'stand_command', 'desired_height',
                             'remote', 'wakeup_delay', 'deadline_error', 'receipt'}
            self.timing = [{k: v for k, v in row.items() if k in timing_fields}
                           for row in records(self.path/'timing.jsonl') if row.get('kind') == 'timing']
            timing_by_state = {r['state_sample_at']: r for r in self.timing if r.get('state_sample_at') is not None}
            for row in records(self.path/'M-control.jsonl'):
                if row.get('kind') == 'input':
                    state = vector(row.get('state'), 141)
                    self.inputs[row['time']] = dict(state_q=state[7:36], state_dq=state[42:71],
                                                    gyro_body=state[39:42])
                elif row.get('kind') == 'cycle':
                    at = row['time']
                    state = self.inputs.get(at)
                    timing = timing_by_state.get(at)
                    self.pairing['cycle_records'] += 1
                    self.pairing['exact_input_pairs' if state is not None else 'missing_input_pairs'] += 1
                    self.pairing['exact_timing_pairs' if timing is not None else 'missing_timing_pairs'] += 1
                    keep = {k: row.get(k) for k in ['phase', 'target', 'raw_target', 'raw_action', 'reference',
                                                 'takeover_pending', 'takeover_delta_rad', 'takeover_steps']}
                    keep.update(time=at, elapsed=at-self.origin, complete=(timing or {}).get('complete', at),
                                state_q=(state or {}).get('state_q'), state_dq=(state or {}).get('state_dq'),
                                gyro_body=(state or {}).get('gyro_body'),
                                velocity=np.concatenate([vector((timing or {}).get('lin_vel_command'), 2),
                                                         vector((timing or {}).get('ang_vel_command'), 1)]),
                                stand=vector((timing or {}).get('stand_command'), 1)[0],
                                desired_height=(timing or {}).get('desired_height'),
                                remote=(timing or {}).get('remote'), input_armed=(timing or {}).get('input_armed'))
                    self.ctrl.append(keep)
                elif row.get('kind') in {'fault', 'accepted_receipt_fault', 'shutdown'}:
                    self.control_events.append(row)
        else:
            for row in records(self.path/'A-control.jsonl'):
                keep = {k: row.get(k) for k in ['phase', 'state_q', 'state_dq', 'raw_action', 'reference',
                                              'remote', 'desired_height', 'command_kp', 'command_kd']}
                keep.update(time=row['start_ns']/1e9, elapsed=row['elapsed'], complete=row['end_ns']/1e9,
                            target=row.get('command_q'), raw_target=row.get('command_q'),
                            velocity=np.concatenate([vector(row.get('linear_velocity_command'), 2),
                                                     vector(row.get('angular_velocity_command'), 1)]),
                            gyro_body=row.get('state_gyroscope'), stand=row.get('stand'))
                self.ctrl.append(keep)
                self.timing.append(dict(actual_start=row['start_ns']/1e9, complete=row['end_ns']/1e9,
                                        planned_release=None, state_age_s=None, phase=row.get('phase')))
        self.ct = np.asarray([r['elapsed'] for r in self.ctrl])
        self.complete = np.asarray([r['complete']-self.origin for r in self.ctrl])
        if len(self.ct) and (np.any(np.diff(self.ct) <= 0) or np.any(np.diff(self.complete) <= 0)):
            raise ValueError(f'{path}: control sample clocks are not strictly increasing')
        self.phase = np.asarray([r.get('phase', 'UNKNOWN') for r in self.ctrl])
        self.cvelocity = matrix(self.ctrl, 'velocity', 3)
        self.stand = np.asarray([r.get('stand', np.nan) for r in self.ctrl], dtype=float)
        self.action = matrix(self.ctrl, 'raw_action', 29)
        self.reference = matrix(self.ctrl, 'reference', 14)
        self.residual = np.clip(self.action[:, 15:29], -100, 100)*.25
        self.ctarget = matrix(self.ctrl, 'target', 29)
        self.raw_target = matrix(self.ctrl, 'raw_target', 29)
        self.stateq = matrix(self.ctrl, 'state_q', 29)
        self.statedq = matrix(self.ctrl, 'state_dq', 29)
        self.cgyro = matrix(self.ctrl, 'gyro_body', 3)
        self.p_to_c = asof(self.complete, self.pt)
        self.observed_velocity = np.full((len(self.pt), 3), np.nan)
        self.observed_stand = np.full(len(self.pt), np.nan)
        self.observed_phase = np.full(len(self.pt), 'UNKNOWN', dtype='U20')
        if len(self.ctrl):
            valid = self.p_to_c >= 0
            self.observed_velocity[valid] = self.cvelocity[self.p_to_c[valid]]
            self.observed_stand[valid] = self.stand[self.p_to_c[valid]]
            self.observed_phase[valid] = self.phase[self.p_to_c[valid]]
        if self.variant == 'M' and self.timing:
            # A fault can finish without a successful cycle record. Preserve
            # the phase of every observed timing completion, including FAULT.
            phase_times = np.asarray([r['complete']-self.origin for r in self.timing])
            phase_labels = np.asarray([r.get('phase', 'UNKNOWN') for r in self.timing])
            phase_indices = asof(phase_times, self.pt)
            valid = phase_indices >= 0
            self.observed_phase[valid] = phase_labels[phase_indices[valid]]
        self.active = (self.observed_phase == 'ACTIVE') & ~self.support & ~self.stopped

    def joint_metrics(self, mask, axes, with_spectrum=False):
        result = {}
        for axis in axes:
            row = dict(index=axis, q_rad=stats(self.q[mask, axis]),
                       target_rad=stats(self.target[mask, axis]), dq_rad_s=stats(self.dq[mask, axis]),
                       tracking_error_rad=stats(self.target[mask, axis]-self.q[mask, axis]),
                       requested_tau_Nm=stats(self.request[mask, axis]),
                       clipped_applied_tau_Nm=stats(self.applied[mask, axis]),
                       actual_actuator_force_Nm=stats(self.actuator[mask, axis]),
                       clip_observed_fraction=float(np.mean(np.abs(self.request[mask, axis]-self.applied[mask, axis]) > 1e-7)) if mask.any() else None)
            if with_spectrum:
                row['spectrum'] = {
                    key: spectrum(self.simt[mask], values[mask, axis])
                    for key, values in [('q_rad', self.q), ('target_rad', self.target),
                                        ('dq_rad_s', self.dq), ('requested_tau_Nm', self.request),
                                        ('applied_tau_Nm', self.applied)]
                }
            result[NAMES[axis]] = row
        return result

    def body_metrics(self, mask):
        if not mask.any():
            return {'samples': 0}
        positions = self.qpos[mask, :2]
        delta = positions[-1]-positions[0]
        h = self.heading[mask]
        return dict(samples=int(mask.sum()), observed_wall_span_s=[self.pt[mask][0], self.pt[mask][-1]],
                    observed_sim_duration_s=float(self.simt[mask][-1]-self.simt[mask][0]),
                    height_m=stats(self.qpos[mask, 2]), roll_rad=stats(self.rpy[mask, 0]),
                    pitch_rad=stats(self.rpy[mask, 1]), heading_delta_rad=float(h[-1]-h[0]),
                    displacement_world_xy_m=delta, displacement_norm_m=float(np.linalg.norm(delta)),
                    path_world_xy_m=float(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum()),
                    endpoint_displacement_in_initial_heading_m=[np.cos(h[0])*delta[0]+np.sin(h[0])*delta[1],
                                                               -np.sin(h[0])*delta[0]+np.cos(h[0])*delta[1]],
                    support_sample_fraction=float(self.support[mask].mean()),
                    controller_stopped_fraction=float(self.stopped[mask].mean()),
                    foot_geom_contact_force_N={s: stats(self.contact[mask, i]) for i, s in enumerate(['left', 'right'])},
                    foot_geom_contact_count={s: stats(self.contact_count[mask, i]) for i, s in enumerate(['left', 'right'])},
                    any_contact_count_fraction={s: float(np.mean(self.contact_count[mask, i] > 0)) for i, s in enumerate(['left', 'right'])},
                    both_foot_geom_contact_fraction=float(np.mean(np.all(self.contact_count[mask] > 0, axis=1))))

    def upper_metrics(self, cmask):
        if not cmask.any():
            return {'samples': 0}
        ref = self.reference[cmask]
        residual = self.residual[cmask]
        expected = ref + residual
        raw = self.raw_target[cmask, 15:29]
        return dict(samples=int(cmask.sum()),
                    reference14_rad=[stats(ref[:, i]) for i in range(14)],
                    reference14_absmax_change_rad=np.nanmax(np.abs(ref-ref[0]), axis=0),
                    reference14_exactly_constant=[bool(np.isfinite(ref[:, i]).all() and np.all(ref[:, i] == ref[0, i])) for i in range(14)],
                    reference_wrist_absmax_rad=stats(ref[:, WRIST_REF]),
                    reference_wrists_exactly_zero=bool(np.isfinite(ref[:, WRIST_REF]).all() and np.all(ref[:, WRIST_REF] == 0)),
                    clipped_scaled_action_upper14_rad=[stats(residual[:, i]) for i in range(14)],
                    raw_target_minus_reference_and_scaled_action_rad=stats(raw-expected),
                    sent_target_minus_reference_and_scaled_action_rad=stats(self.ctarget[cmask, 15:29]-expected),
                    note='M raw_target is before joint clipping and takeover blend. A command_q is already joint clipped, so a nonzero A formula error can be a joint limit, not a residual change.')

    def tracking(self, mask):
        target, actual = self.observed_velocity[mask], self.actual_velocity[mask]
        out = dict(samples=int(mask.sum()), axes={})
        for axis, name in enumerate(AXES):
            t, a = target[:, axis], actual[:, axis]
            valid = np.isfinite(t) & np.isfinite(a)
            moving = valid & (np.abs(t) > 1e-8)
            ratio = a[moving]/t[moving]
            out['axes'][name] = dict(target=stats(t), actual=stats(a), error=stats(a-t),
                                      mean_error=float(np.mean(a[valid]-t[valid])) if valid.any() else None,
                                      sign_agreement_fraction=float(np.mean(t[moving]*a[moving] > 0)) if moving.any() else None,
                                      actual_over_command=stats(ratio), commanded_nonzero_samples=int(moving.sum()))
        if len(target):
            means = np.nanmean(target, axis=0)
            commanded = np.flatnonzero(np.abs(means) > 1e-8)
            uncommanded = np.flatnonzero(np.abs(means) <= 1e-8)
            out['cross_axis_response'] = dict(
                commanded_axes=[AXES[i] for i in commanded],
                uncommanded_axes={AXES[i]: stats(actual[:, i]) for i in uncommanded},
                note='Uncommanded-axis response retains its own units; yaw and linear speeds are not combined into a dimensionless crosstalk ratio.')
        return out

    def stages(self):
        result = []
        events = self.spec.get('remote_events', [])
        end = min(float(self.spec.get('seconds', self.pt[-1])), float(self.pt[-1]))
        for i, event in enumerate(events):
            at = float(event['at'])
            until = min(float(events[i+1]['at']), end) if i+1 < len(events) else end
            if at >= end:
                continue
            begin = at+.5
            mask = (self.pt >= begin) & (self.pt < until)
            amask = mask & self.active
            cmask = (self.ct >= begin) & (self.ct < until) & (self.phase == 'ACTIVE')
            axes = np.asarray(event.get('axes', [0, 0, 0, 0]))
            expected_when_walk = [axes[1] if abs(axes[1]) > .1 else 0,
                                  -axes[0] if abs(axes[0]) > .1 else 0,
                                  -axes[2] if abs(axes[2]) > .1 else 0]
            row = dict(index=i, label=event.get('label'), requested_at_s=at,
                       requested_until_s=until, analyzed_window_s=[begin, until], settling_excluded_s=.5,
                       raw_keys=event.get('keys'), raw_axes=event.get('axes'), publication_enabled=event.get('enabled'),
                       velocity_if_walk_and_keys_zero=expected_when_walk if event.get('keys') == 0 else None,
                       observed_samples=int(mask.sum()), active_unsupported_samples=int(amask.sum()),
                       observed_stand_values=sorted(set(self.observed_stand[mask & np.isfinite(self.observed_stand)].tolist())),
                       observed_phases=dict(Counter(self.observed_phase[mask])),
                       whole_window_body=self.body_metrics(mask), active_body=self.body_metrics(amask),
                       whole_window_wrists=self.joint_metrics(mask, WRISTS, with_spectrum=True),
                       whole_window_groups={g: self.joint_metrics(mask, axes) for g, axes in GROUPS.items()},
                       active_velocity_tracking=self.tracking(amask), active_upper=self.upper_metrics(cmask),
                       active_wrists=self.joint_metrics(amask, WRISTS, with_spectrum=True),
                       active_groups={g: self.joint_metrics(amask, axes) for g, axes in GROUPS.items()})
            if event.get('keys') == 0 and event.get('enabled'):
                expected = self.observed_stand[amask, None]*np.asarray(expected_when_walk)[None, :]
                row['observed_semantic_command_minus_raw_mapping'] = [stats(self.observed_velocity[amask, j]-expected[:, j]) for j in range(3)]
            result.append(row)
        return result

    def first_active(self):
        indices = np.flatnonzero(self.phase == 'ACTIVE')
        if not len(indices):
            return {'available': False}
        i = int(indices[0])
        prev = self.ctarget[i-1] if i else np.full(29, np.nan)
        return dict(available=True, elapsed_s=float(self.ct[i]), previous_phase=self.phase[i-1] if i else None,
                    per_axis_sent_target_delta_rad=self.ctarget[i]-prev,
                    absmax_sent_target_delta_rad=stats(self.ctarget[i]-prev),
                    raw_policy_target_minus_previous_target_rad=stats(self.raw_target[i]-prev),
                    sent_target_minus_sampled_q_rad=stats(self.ctarget[i]-self.stateq[i]),
                    raw_target_minus_sampled_q_rad=stats(self.raw_target[i]-self.stateq[i]),
                    recorded_takeover_delta_rad=self.ctrl[i].get('takeover_delta_rad'),
                    recorded_takeover_pending=self.ctrl[i].get('takeover_pending'),
                    first_second_sent_step_rad=stats(np.diff(self.ctarget, axis=0)[(self.ct[1:] >= self.ct[i]) & (self.ct[1:] < self.ct[i]+1)]))

    def stance(self):
        candidates = [e for e in self.spec.get('remote_events', []) if 'static standing' in e.get('label', '') or 'static stance' in e.get('label', '')]
        if not candidates:
            return {'available': False, 'reason': 'no static-stance stage is declared in spec'}
        start = float(candidates[0]['at'])+.5
        end = start+30
        all_events = self.spec.get('remote_events', [])
        next_event = min([float(e['at']) for e in all_events if e['at'] > candidates[0]['at']] + [float(self.spec['seconds'])])
        available_end = min(end, next_event, self.pt[-1]+.01)
        mask = (self.pt >= start) & (self.pt < available_end) & self.active & (self.observed_stand == 0)
        cmask = (self.ct >= start) & (self.ct < available_end) & (self.phase == 'ACTIVE') & (self.stand == 0)
        sample_dt = float(np.median(np.diff(self.pt)))
        expected_mask = (self.pt >= start) & (self.pt < end)
        complete = bool(next_event >= end and self.pt[0] <= start and self.pt[-1] >= end
                        and expected_mask.any() and np.all(mask[expected_mask]))
        covered_times = self.pt[mask]
        if len(covered_times):
            boundaries = np.r_[0, np.flatnonzero(np.diff(covered_times) > 1.5*sample_dt)+1, len(covered_times)]
            spans = [covered_times[hi-1]-covered_times[lo] for lo, hi in zip(boundaries[:-1], boundaries[1:])]
            longest_span = float(max(spans))
            actual_span = [float(covered_times[0]), float(covered_times[-1])]
        else:
            longest_span, actual_span = None, None
        return dict(available=bool(mask.any()), full_30_wall_seconds_observed=complete,
                    requested_window_s=[start, end], actual_end_limit_s=float(available_end),
                    actual_sample_span_s=actual_span, longest_contiguous_sample_span_s=longest_span,
                    full_window_note='True requires source observations through both requested boundaries and every logged interior sample ACTIVE, unsupported, controller running and stance0. Contiguous sample span excludes one sampling period by definition.',
                    body=self.body_metrics(mask), velocity=self.tracking(mask), upper=self.upper_metrics(cmask),
                    wrists=self.joint_metrics(mask, WRISTS, with_spectrum=True),
                    other_groups={g: self.joint_metrics(mask, axes) for g, axes in GROUPS.items()})

    def timing_metrics(self):
        starts = np.asarray([r.get('actual_start', np.nan) for r in self.timing])
        done = np.asarray([r.get('complete', np.nan) for r in self.timing])
        release = np.asarray([r.get('planned_release') if r.get('planned_release') is not None else np.nan for r in self.timing])
        valid = np.isfinite(release)
        intervals = np.diff(starts)
        return dict(records=len(starts), actual_duration_ms=stats((done-starts)*1000),
                    observed_start_interval_ms=stats(intervals*1000),
                    intervals_strictly_above_20ms=int(np.sum(intervals > .02)),
                    durations_strictly_above_20ms=int(np.sum(done-starts > .02)),
                    planned_deadline_records=int(valid.sum()),
                    planned_completion_deadline_error_ms=stats((done[valid]-release[valid]-.02)*1000),
                    planned_completion_deadlines_missed=int(np.sum(done[valid]-release[valid] > .02)) if valid.any() else None,
                    state_age_ms=stats([r['state_age_s']*1000 for r in self.timing if r.get('state_age_s') is not None]),
                    note='Strict 20ms comparison is unchanged; A has no recorded planned-release grid.')

    def analyze(self):
        allmask = np.ones(len(self.pt), dtype=bool)
        activec = self.phase == 'ACTIVE'
        stage_data = self.stages()
        return dict(schema=1, run=self.path.name, path=str(self.path), variant=self.variant,
                    fixture={k: self.spec.get(k) for k in ['remote_scenario', 'seconds', 'initial', 'grounded', 'support', 'release_at', 'observe_after_s']},
                    source_results=dict(experiment_status=self.result.get('experiment_status'),
                                        controller=self.result.get('controller'), sim_status=self.sim.get('status'),
                                        fall=self.sim.get('fall'), error=self.result.get('error'),
                                        final_height=self.sim.get('final_height')),
                    trace_counts=dict(physics=len(self.p), control=len(self.ctrl), timing=len(self.timing),
                                      exact_M_pairs=dict(self.pairing)),
                    terminal_control_events=self.control_events,
                    phase_counts=dict(Counter(self.phase)),
                    conventions=dict(linear_velocity='MuJoCo world free-base qvel[0:2], rotated by negative quaternion heading into horizontal body heading coordinates.',
                                     yaw_rate='Central finite difference of unwrapped quaternion heading against recorded sim_time; one-sided endpoints.',
                                     clocks='Stage boundaries and plots use experiment monotonic elapsed wall time. Kinematic velocities and spectra use simulation seconds.',
                                     command_alignment='Latest completed control cycle before physics sample. Controller semantic command is observed metadata, not proof that a given servo target was applied.',
                                     command_sign='vx=ly, vy=-lx, yaw=-rx after per-axis >0.1 deadzone, multiplied by stand_command; stand0=stance, stand1=walk.'),
                    clock_rates=dict(physics_wall_sample_period_s=stats(np.diff(self.pt)),
                                     physics_sim_sample_period_s=stats(np.diff(self.simt)),
                                     total_sim_seconds_per_wall_second=float((self.simt[-1]-self.simt[0])/(self.pt[-1]-self.pt[0]))),
                    whole_run_body=self.body_metrics(allmask), active_unsupported_body=self.body_metrics(self.active),
                    first_active=self.first_active(), timing=self.timing_metrics(),
                    active_upper=self.upper_metrics(activec),
                    active_wrists=self.joint_metrics(self.active, WRISTS, with_spectrum=True),
                    active_other_groups={g: self.joint_metrics(self.active, axes) for g, axes in GROUPS.items()},
                    initial_stance_30s=self.stance(), stages=stage_data,
                    post_controller_stop=dict(body=self.body_metrics(self.stopped),
                        command_callback_count_minmax=stats([self.p[i].get('command_count', np.nan) for i in np.flatnonzero(self.stopped)]),
                        held_target_step_rad=stats(np.diff(self.target[self.stopped], axis=0))),
                    limits=[
                        'No success label is inferred from survival alone; source runner status is retained separately from motion tracking.',
                        'No gait accuracy, drift, wrist vibration or real-robot safety threshold is invented.',
                        'Contact traces count every contact involving a foot geom; they do not independently establish foot-ground contact.',
                        'Statistics are equally weighted logged samples, approximately 50Hz; clocks and support windows are reported.',
                        'Power spectra resample/detrend over the requested window and cannot establish a real motor fault.',
                        'A missing trace or exact pair is unavailable evidence and is not classified as DDS packet loss.',
                        'Post-stop physics retains the bridge last accepted PD command; this does not establish hardware stopping behavior.',
                    ])

    def plots(self, out):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': .2,
                             'figure.dpi': 140, 'savefig.dpi': 140})
        def finish(fig, name):
            fig.tight_layout()
            fig.savefig(out/name)
            plt.close(fig)
        def decorate(ax, at=None):
            for e in self.spec.get('remote_events', []):
                if e['at'] <= self.pt[-1]:
                    ax.axvline(e['at'], color='.7', linewidth=.45)
            if at is not None:
                ax.set_xlim(*at)
            ax.set_xlabel('Experiment wall time (s)')
        fig, axs = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
        for i, ax in enumerate(axs[:3]):
            ax.plot(self.pt, self.actual_velocity[:, i], label='actual (simulation time)', linewidth=.8)
            ax.step(self.ct, self.cvelocity[:, i], where='post', color='black', label='observed semantic command', linewidth=1)
            ax.set_ylabel(AXES[i]); decorate(ax)
        axs[0].legend(loc='upper left', ncol=2)
        axs[3].step(self.ct, self.stand, where='post', label='stand command (0 stance / 1 walk)')
        axs[3].fill_between(self.pt, 0, self.support.astype(float), alpha=.2, label='support enabled')
        axs[3].fill_between(self.pt, 0, self.stopped.astype(float), alpha=.3, label='controller stopped')
        axs[3].legend(loc='upper left'); decorate(axs[3]); fig.suptitle(self.path.name+' — command and body velocity')
        finish(fig, 'velocity.png')

        fig, axs = plt.subplots(6, 2, figsize=(14, 14), sharex=True)
        for row, axis in enumerate(WRISTS):
            ax = axs[row, 0]
            ax.plot(self.pt, self.q[:, axis], label='q', linewidth=.75)
            ax.plot(self.pt, self.target[:, axis], label='servo target', linewidth=.75)
            ax.plot(self.ct, self.reference[:, axis-15], label='IK reference', linewidth=.7)
            ax.plot(self.ct, self.residual[:, axis-15], label='scaled residual', linewidth=.7, alpha=.8)
            ax.set_ylabel(NAMES[axis]+' (rad)'); decorate(ax)
            ax = axs[row, 1]
            ax.plot(self.pt, self.request[:, axis], label='PD requested Nm', linewidth=.7)
            ax.plot(self.pt, self.applied[:, axis], label='clipped applied Nm', linewidth=.7)
            ax.plot(self.pt, self.dq[:, axis], label='dq rad/s', linewidth=.6, alpha=.7)
            decorate(ax)
        axs[0, 0].legend(ncol=4, fontsize=7); axs[0, 1].legend(ncol=3, fontsize=7)
        fig.suptitle(self.path.name+' — six wrists; residual remains enabled')
        finish(fig, 'wrists.png')

        fig, axs = plt.subplots(4, 2, figsize=(14, 10), sharex=True)
        for ax, axis in zip(axs.flat, GROUPS['shoulder_elbow']):
            ax.plot(self.pt, self.q[:, axis], label='q rad', linewidth=.7)
            ax.plot(self.pt, self.target[:, axis], label='servo target rad', linewidth=.7)
            ax.plot(self.ct, self.reference[:, axis-15], label='reference rad', linewidth=.7)
            ax.plot(self.ct, self.residual[:, axis-15], label='scaled residual rad', linewidth=.7)
            ax.set_ylabel(NAMES[axis]); decorate(ax)
        axs[0, 0].legend(ncol=2, fontsize=7); fig.suptitle(self.path.name+' — shoulders and elbows')
        finish(fig, 'upper-body.png')

        fig, axs = plt.subplots(6, 2, figsize=(14, 14), sharex=True)
        axes = GROUPS['waist']+GROUPS['knee']+GROUPS['ankle']
        for ax, axis in zip(axs.flat, axes):
            ax.plot(self.pt, self.q[:, axis], label='q rad', linewidth=.75)
            ax.plot(self.pt, self.target[:, axis], label='servo target rad', linewidth=.75)
            ax.set_ylabel(NAMES[axis]); decorate(ax)
        axs[4, 1].plot(self.pt, self.qpos[:, 2], label='base z m')
        axs[4, 1].plot(self.ct, [r.get('desired_height', np.nan) for r in self.ctrl], label='desired height m')
        axs[4, 1].legend(fontsize=7); decorate(axs[4, 1])
        for i, side in enumerate(['left', 'right']):
            axs[5, 0].plot(self.pt, self.contact[:, i], label=side+' foot geom')
        axs[5, 0].set_ylabel('Contact normal force N'); axs[5, 0].legend(fontsize=7); decorate(axs[5, 0])
        axs[5, 1].plot(self.pt, self.rpy[:, 0], label='roll rad')
        axs[5, 1].plot(self.pt, self.rpy[:, 1], label='pitch rad')
        axs[5, 1].plot(self.pt, self.heading-self.heading[0], label='heading change rad')
        axs[5, 1].legend(fontsize=7); decorate(axs[5, 1])
        axs[0, 0].legend(fontsize=7); fig.suptitle(self.path.name+' — waist, legs, height and contacts')
        finish(fig, 'legs-support.png')

        fig, axs = plt.subplots(2, 2, figsize=(12, 8))
        axs[0, 0].plot(self.qpos[:, 0], self.qpos[:, 1], linewidth=.8)
        axs[0, 0].scatter(self.qpos[0, 0], self.qpos[0, 1], label='start', s=20)
        axs[0, 0].scatter(self.qpos[-1, 0], self.qpos[-1, 1], label='end', s=20)
        axs[0, 0].set(xlabel='World x (m)', ylabel='World y (m)', title='Horizontal path'); axs[0, 0].axis('equal'); axs[0, 0].legend()
        axs[0, 1].plot(self.pt, np.linalg.norm(self.qpos[:, :2]-self.qpos[0, :2], axis=1))
        axs[0, 1].set_ylabel('Distance from initial xy (m)'); decorate(axs[0, 1])
        for i, side in enumerate(['left', 'right']):
            axs[1, 0].plot(self.pt, self.contact_count[:, i], label=side)
        axs[1, 0].set_ylabel('Foot geom contact count'); axs[1, 0].legend(); decorate(axs[1, 0])
        axs[1, 1].plot(self.pt, [r.get('command_age_s', np.nan) for r in self.p])
        axs[1, 1].set_ylabel('Applied-command age (s)'); decorate(axs[1, 1])
        fig.suptitle(self.path.name+' — path and bridge observations')
        finish(fig, 'path-contact.png')

        # A dedicated static window keeps sustained wrist behavior readable
        # without folding the walking commands into a vibration diagnosis.
        starts = [float(e['at'])+.5 for e in self.spec.get('remote_events', [])
                  if 'static standing' in e.get('label', '') or 'static stance' in e.get('label', '')]
        if starts:
            a = starts[0]
            next_event = min([float(e['at']) for e in self.spec.get('remote_events', []) if e['at'] > a-.5] + [float(self.spec['seconds'])])
            b = min(a+30, self.pt[-1], next_event)
            pmask = (self.pt >= a) & (self.pt <= b) & self.active & (self.observed_stand == 0)
            cmask = (self.ct >= a) & (self.ct <= b) & (self.phase == 'ACTIVE') & (self.stand == 0)
            if pmask.any():
                fig, axs = plt.subplots(6, 2, figsize=(14, 14))
                for row, axis in enumerate(WRISTS):
                    ax = axs[row, 0]
                    ax.plot(self.pt[pmask], self.q[pmask, axis], label='q rad', linewidth=.8)
                    ax.plot(self.pt[pmask], self.target[pmask, axis], label='servo target rad', linewidth=.8)
                    ax.plot(self.ct[cmask], self.reference[cmask, axis-15], label='IK reference rad', linewidth=.8)
                    ax.set_ylabel(NAMES[axis]); ax.set_xlabel('Experiment wall time (s)')
                    ax = axs[row, 1]
                    ax.plot(self.pt[pmask], self.dq[pmask, axis], label='dq rad/s', linewidth=.8)
                    ax.plot(self.pt[pmask], self.request[pmask, axis], label='PD requested Nm', linewidth=.8)
                    ax.plot(self.pt[pmask], self.applied[pmask, axis], label='clipped applied Nm', linewidth=.7)
                    ax.set_xlabel('Experiment wall time (s)')
                axs[0, 0].legend(fontsize=7); axs[0, 1].legend(fontsize=7)
                fig.suptitle(self.path.name+' — initial static stance, settled window (up to 30 s)')
                finish(fig, 'stance-wrists.png')


def compact(summary):
    return {k: summary[k] for k in ['run', 'variant', 'fixture', 'source_results', 'trace_counts',
                                   'first_active', 'timing', 'clock_rates']} | {
        'stance_30s': {k: summary['initial_stance_30s'].get(k) for k in ['available', 'full_30_wall_seconds_observed', 'body']},
        'stages': [{k: r[k] for k in ['label', 'requested_at_s', 'requested_until_s',
                                    'observed_samples', 'active_unsupported_samples', 'active_velocity_tracking', 'active_body']}
                   for r in summary['stages']],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', required=True, type=Path, help='new output directory; overwrite is refused')
    parser.add_argument('--no-plots', action='store_true', help='only write numerical summaries')
    args = parser.parse_args()
    paths = [p.resolve() for p in args.runs]
    if len({p.name for p in paths}) != len(paths):
        parser.error('run directory basenames must be unique')
    for path in paths:
        if not path.is_dir():
            parser.error(f'run directory not found: {path}')
        if args.out.resolve() == path or path in args.out.resolve().parents:
            parser.error('output must be outside every input run directory')
    args.out.mkdir(parents=True, exist_ok=False)
    summaries = []
    for path in paths:
        run = Run(path)
        summary = run.analyze()
        out = args.out/path.name
        out.mkdir()
        write_json(out/'metrics.json', summary)
        if not args.no_plots:
            run.plots(out)
        summaries.append(compact(summary))
        print(f'{path.name}: {len(run.p)} physics samples; {len(run.ctrl)} control cycles', flush=True)
    write_json(args.out/'summary.json', dict(schema=1, tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), runs=summaries))
    write_json(args.out/'manifest.json', dict(tool=str(Path(__file__).resolve()), runs=[str(p) for p in paths],
        source_files={str(p/name): hashlib.sha256((p/name).read_bytes()).hexdigest()
                      for p in paths for name in ['spec.json', 'summary.json', 'sim.json', 'physics.jsonl',
                                                 'M-control.jsonl', 'A-control.jsonl', 'timing.jsonl'] if (p/name).exists()}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
