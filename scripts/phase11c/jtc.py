"""Synchronously run real ros2_control against one LIBERO simulation clock."""
from __future__ import annotations

import math
import os
from pathlib import Path
import re
import select
import subprocess
from xml.etree import ElementTree as ET

import numpy as np


class BridgeProcess:
    """Synchronous pipe shared by the two isolated ros2_control builds."""

    @staticmethod
    def _joints(values):
        values = np.asarray(values, dtype=np.float64)
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError("Expected seven finite joint values")
        return values

    def _receive(self, timeout=10):
        if not select.select([self._child.stdout], [], [], timeout)[0]:
            raise TimeoutError('No response from LIBERO controller manager')
        reply = self._child.stdout.readline().split()
        if not reply:
            raise RuntimeError('LIBERO controller manager exited')
        return reply

    def _send(self, values):
        if self._child.stdin.closed:
            raise RuntimeError("LIBERO controller bridge is closed")
        try:
            self._child.stdin.write(" ".join(map(str, values)) + "\n")
            self._child.stdin.flush()
        except BrokenPipeError as error:
            raise RuntimeError("LIBERO controller bridge exited") from error

    def close(self):
        """Close the rollout's controller and discard all trajectory state."""
        if not self._child.stdin.closed:
            try:
                self._child.stdin.close()
                self._child.wait(timeout=3)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                self._child.kill()
                self._child.wait()
            finally:
                self._child.stdout.close()


class ControlBridge(BridgeProcess):
    """One manager per scene. No independent simulation or control clock."""

    def __init__(self, names, q_initial, urdf):
        names = list(names)
        if len(names) != 7 or len(set(names)) != 7 or any(
            not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", name) for name in names
        ):
            raise ValueError("Expected seven distinct ROS joint names in LIBERO order")
        initial = self._joints(q_initial)
        # Use the same mounted arm geometry and position bounds as KDL.
        robot = ET.fromstring(urdf)
        control = ET.SubElement(robot, 'ros2_control', name='libero_ports', type='system')
        ET.SubElement(ET.SubElement(control, 'hardware'), 'plugin').text = 'phase11c/LiberoPorts'
        for name in names:
            joint = ET.SubElement(control, 'joint', name=name)
            ET.SubElement(joint, 'command_interface', name='position')
            ET.SubElement(joint, 'command_interface', name='velocity')
            ET.SubElement(joint, 'state_interface', name='position')
            ET.SubElement(joint, 'state_interface', name='velocity')
        eef = ET.SubElement(control, 'gpio', name='eef')
        # Absolute world position in metres and a row-major rotation matrix.
        for i in range(12):
            ET.SubElement(eef, 'command_interface', name=f'pose_{i}')
        workspace = Path(__file__).resolve().parents[2]
        install = workspace / "install" / "phase11c_jtc_bridge"
        executable = install / "bin" / "jtc_bridge"
        if not executable.is_file():
            raise FileNotFoundError(f"Build the LIBERO controller bridge with {workspace / 'scripts/phase11c/bridge/build.sh'}")
        pixi = workspace / ".pixi" / "envs" / "default"
        env = os.environ.copy()
        env["AMENT_PREFIX_PATH"] = os.pathsep.join((str(install), str(pixi)))
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        env["RCUTILS_LOGGING_USE_STDOUT"] = "0"
        self._child = subprocess.Popen(
            [str(executable), *names], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            env=env, text=True,
        )
        self.accepted_targets = 0
        self.ticks = 0
        self.pid = self._child.pid
        self.mode = 'off'
        self.switches = []
        try:
            self._child.stdin.write(ET.tostring(robot, encoding='unicode').replace('\n', ' ') + '\n')
            self._send(initial)
            if self._receive() != ["READY"]:
                raise RuntimeError("LIBERO controller bridge failed to configure")
        except BaseException:
            self.close()
            raise

    def switch(self, mode, time_s, q, dq):
        """Request a strict claim at a paused control boundary. No physics tick."""
        sizes = {'osc': 12, 'kdl-jtc': 14, 'off': 0}
        if mode not in (*sizes, 'both'):
            raise ValueError('Unknown control mode')
        self._send(('SWITCH', mode, round(time_s * 1e9), *self._joints(q), *self._joints(dq)))
        response = self._receive()
        if len(response) != 5 or response[0] != 'MODE':
            raise RuntimeError(f'Invalid controller switch response {response}')
        _, active, accepted, count, ports = response
        event = dict(request=mode, mode=active, accepted=bool(int(accepted)), sim_s=time_s,
                     active_count=int(count), claimed_interfaces=int(ports), tick=self.ticks,
                     accepted_total=self.accepted_targets)
        self.switches.append(event)
        if (active not in sizes or int(ports) != sizes[active]
                or int(count) != int(active != 'off')):
            raise RuntimeError(f'Inconsistent controller resource claims {event}')
        self.reference_velocity = None
        self.mode = active
        if not event['accepted'] or active != mode:
            raise RuntimeError(f'Controller switch rejected {event}')
        return event

    def update(self, time_s, q, dq, target=None, duration_s=0.05, *,
               start_q=None, start_velocity=None, end_velocity=None):
        """One synchronous read/update/write. Only the active controller may reply."""
        if self.mode == 'off':
            raise RuntimeError('No active arm controller')
        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError('Expected nonnegative simulation time')
        stamp = round(time_s * 1e9)
        size = 12 if self.mode == 'osc' else 7
        duration, goal = 0, ()
        if target is not None:
            duration = round(duration_s * 1e9)
            goal = np.asarray(target, dtype=np.float64)
            if duration <= 0 or goal.shape != (size,) or not np.isfinite(goal).all():
                raise ValueError(f'Invalid {self.mode} target or duration')
            if self.mode == 'kdl-jtc':
                # Two (q, dq) knots. Only the current 50 ms segment is committed.
                goal = (*goal, *self._joints(np.zeros(7) if end_velocity is None else end_velocity),
                        *self._joints(q if start_q is None else start_q),
                        *self._joints(dq if start_velocity is None else start_velocity))
        self._send((stamp, duration, *self._joints(q), *self._joints(dq), *goal))
        reply = self._receive()
        if (len(reply) != 4 + (14 if self.mode == "kdl-jtc" else size) or reply[0] != 'TICK' or int(reply[1]) != stamp
                or int(reply[2]) != self.accepted_targets + int(target is not None)
                or reply[3] != self.mode):
            raise RuntimeError(f'Controller, target count or tick mismatch {reply}')
        reference = np.asarray(reply[4:], dtype=np.float64)
        if not np.isfinite(reference).all():
            raise RuntimeError('Non-finite hardware command')
        self.accepted_targets = int(reply[2])
        self.ticks += 1
        if self.mode == 'kdl-jtc':
            self.reference_velocity = reference[7:]
            return reference[:7]
        return reference
