#!/usr/bin/env python3
"""
wrist_telemetry_logger — a CSV trail of /hsa/wrist/state whenever the wrist is up, plus a watchdog.

Bags and the HSA-UMI recorder only run during demo and rollout sessions, and sysid_excite keeps
its own CSV. On 2026-11-09 a sysid run left axis 1 stalled at ~298 deg pulling 3.3 A for 2.4 h
with no temperature or error trail and no warning. This node samples the newest WristState at
`rate` and appends one row to `out_dir`/wrist_<stamp>.csv, flushed every row so a crash loses
nothing, and warns on the console (hence in ~/.ros/log) when
  - an ODrive FET or motor temperature passes `fet_warn_c` / `motor_warn_c`,
  - an axis reports controller or ODrive errors or a disarm reason (decoded with the Pro/S1 names),
  - an axis is stalled: |extension - command| > `stall_deg` for `stall_s` with |Iq| > `stall_iq_a`,
  - an axis's ODrive feed is older than `stale_s`, or /hsa/wrist/state itself stops.
Each warning repeats at most every `warn_period_s` per axis and kind. Every `report_s` an INFO
line gives the per-axis maximum FET temperature and |Iq| since the previous report. Rows are
written only when a new state message arrived since the last tick: a dead publisher leaves a
gap, never a flat line.

Topic subscribed:
  /hsa/wrist/state  (hsa_wrist_msgs/WristState)

Parameters:
  topic          (str)    /hsa/wrist/state
  rate           (float)  10.0 Hz
  out_dir        (str)    ~/.local/share/wrist_telemetry
  fet_warn_c     (float)  80.0
  motor_warn_c   (float)  80.0   (motor_temperature_c is NaN without a thermistor: never warns)
  stall_deg      (float)  30.0
  stall_s        (float)  3.0
  stall_iq_a     (float)  2.0
  stale_s        (float)  2.0
  warn_period_s  (float)  10.0
  report_s       (float)  60.0
"""

from __future__ import annotations

import csv
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node

NAN = float('nan')

#: (WristState field, CSV column prefix) per axis, in CSV order.
PER_AXIS = (
    ('extension_deg', 'ext_deg'),
    ('command_deg', 'cmd_deg'),
    ('motor_pos_turns', 'motor_turns'),
    ('motor_vel_turns_s', 'vel'),
    ('torque_target_nm', 'torque_target'),
    ('torque_estimate_nm', 'torque'),
    ('iq_setpoint_a', 'iq_set'),
    ('iq_measured_a', 'iq'),
    ('bus_voltage_v', 'bus_v'),
    ('bus_current_a', 'bus_i'),
    ('fet_temperature_c', 'fet_c'),
    ('motor_temperature_c', 'motor_c'),
    ('axis_state', 'axis_state'),
    ('controller_errors', 'ctrl_err'),
    ('odrive_errors', 'odrv_err'),
    ('disarm_reason', 'disarm'),
    ('controller_age_s', 'ctrl_age'),
    ('odrive_age_s', 'odrv_age'),
)
INT_FIELDS = ('axis_state', 'controller_errors', 'odrive_errors', 'disarm_reason')

#: ODrive Pro / S1 `ODrive.Error` bits (active_errors and disarm_reason).
ODRIVE_ERRORS = {
    0x1: 'INITIALIZING', 0x2: 'SYSTEM_LEVEL', 0x4: 'TIMING_ERROR', 0x8: 'MISSING_ESTIMATE',
    0x10: 'BAD_CONFIG', 0x20: 'DRV_FAULT', 0x40: 'MISSING_INPUT', 0x100: 'DC_BUS_OVER_VOLTAGE',
    0x200: 'DC_BUS_UNDER_VOLTAGE', 0x400: 'DC_BUS_OVER_CURRENT', 0x800: 'DC_BUS_OVER_REGEN_CURRENT',
    0x1000: 'CURRENT_LIMIT_VIOLATION', 0x2000: 'MOTOR_OVER_TEMP', 0x4000: 'INVERTER_OVER_TEMP',
    0x8000: 'VELOCITY_LIMIT_VIOLATION', 0x10000: 'POSITION_LIMIT_VIOLATION',
    0x1000000: 'WATCHDOG_TIMER_EXPIRED', 0x2000000: 'ESTOP_REQUESTED', 0x4000000: 'SPINOUT_DETECTED',
    0x8000000: 'BRAKE_RESISTOR_DISARMED', 0x10000000: 'THERMISTOR_DISCONNECTED',
    0x40000000: 'CALIBRATION_ERROR',
}


def decode_errors(value: int) -> str:
    """'DRV_FAULT|MOTOR_OVER_TEMP' for a bitmask; unknown bits stay as hex."""
    value = int(value)
    names = [n for b, n in ODRIVE_ERRORS.items() if value & b]
    rest = value & ~sum(b for b in ODRIVE_ERRORS if value & b)
    if rest:
        names.append(hex(rest))
    return '|'.join(names) if names else '0'


def columns(n: int) -> list[str]:
    """CSV header: wall time, message stamp, the two array ages, then every per-axis field."""
    return ['t_wall', 't_msg', 'ext_age', 'cmd_age'] + [f'{col}{i}' for _, col in PER_AXIS for i in range(n)]


def axis_values(msg, n: int) -> dict[str, list[float]]:
    """{WristState field: n values} — short arrays padded (NaN, ints 0) so a column never shifts."""
    out = {}
    for field, _ in PER_AXIS:
        vals = list(getattr(msg, field))[:n]
        fill = 0 if field in INT_FIELDS else NAN
        out[field] = [float(v) for v in vals] + [fill] * (n - len(vals))
    return out


def build_row(msg, t_wall: float, n: int) -> list:
    """One CSV row for `msg` received at wall time `t_wall`."""
    st = msg.header.stamp
    vals = axis_values(msg, n)
    row = [f'{t_wall:.3f}', f'{st.sec + st.nanosec * 1e-9:.3f}',
           f'{float(msg.extension_age_s):.3f}', f'{float(msg.command_age_s):.3f}']
    for field, _ in PER_AXIS:
        if field in INT_FIELDS:
            row += [int(v) for v in vals[field]]
        else:
            row += [f'{v:.4f}' for v in vals[field]]
    return row


class Watchdog:
    """Stateful checks over successive axis_values() dicts; pure, so testable without ROS."""

    def __init__(self, n: int, fet_warn_c: float = 80.0, motor_warn_c: float = 80.0,
                 stall_deg: float = 30.0, stall_s: float = 3.0, stall_iq_a: float = 2.0,
                 stale_s: float = 2.0, warn_period_s: float = 10.0) -> None:
        self.n = n
        self.fet_warn_c, self.motor_warn_c = fet_warn_c, motor_warn_c
        self.stall_deg, self.stall_s, self.stall_iq_a = stall_deg, stall_s, stall_iq_a
        self.stale_s, self.warn_period_s = stale_s, warn_period_s
        self._stall_since: dict[int, float] = {}
        self._last_warn: dict[tuple[str, int], float] = {}
        self.max_fet = [NAN] * n
        self.max_iq = [0.0] * n

    def _warn(self, kind: str, axis: int, now: float, text: str, out: list[str]) -> None:
        last = self._last_warn.get((kind, axis))
        if last is None or now - last >= self.warn_period_s:
            self._last_warn[(kind, axis)] = now
            out.append(f'axis {axis}: {text}')

    def update(self, now: float, vals: dict[str, list[float]]) -> list[str]:
        """Warnings due at `now` for this sample (rate-limited); also tracks the report maxima."""
        out: list[str] = []
        for i in range(self.n):
            fet, mot = vals['fet_temperature_c'][i], vals['motor_temperature_c'][i]
            iq = vals['iq_measured_a'][i]
            if not math.isnan(fet):
                self.max_fet[i] = fet if math.isnan(self.max_fet[i]) else max(self.max_fet[i], fet)
            if not math.isnan(iq):
                self.max_iq[i] = max(self.max_iq[i], abs(iq))
            if fet > self.fet_warn_c:
                self._warn('fet', i, now, f'FET {fet:.0f} C (> {self.fet_warn_c:.0f})', out)
            if mot > self.motor_warn_c:
                self._warn('motor', i, now, f'motor {mot:.0f} C (> {self.motor_warn_c:.0f})', out)
            for field, label in (('controller_errors', 'controller errors'), ('odrive_errors', 'ODrive errors'),
                                 ('disarm_reason', 'disarm_reason')):
                v = int(vals[field][i])
                if v:
                    self._warn(field, i, now, f'{label} {hex(v)} = {decode_errors(v)}', out)
            err = abs(vals['extension_deg'][i] - vals['command_deg'][i])
            if err > self.stall_deg and abs(iq) > self.stall_iq_a:
                since = self._stall_since.setdefault(i, now)
                if now - since >= self.stall_s:
                    self._warn('stall', i, now,
                               f'STALLED: {err:.0f} deg from command for {now - since:.0f} s at {iq:.1f} A', out)
            else:
                self._stall_since.pop(i, None)
            for field, label in (('controller_age_s', 'controller_status'), ('odrive_age_s', 'odrive_status')):
                age = vals[field][i]
                if age > self.stale_s:
                    self._warn(field, i, now, f'{label} {age:.1f} s old', out)
        return out

    def report(self) -> str:
        """Per-axis maxima since the previous report, then reset them."""
        fet = ' '.join('nan' if math.isnan(v) else f'{v:.0f}' for v in self.max_fet)
        iq = ' '.join(f'{v:.1f}' for v in self.max_iq)
        self.max_fet = [NAN] * self.n
        self.max_iq = [0.0] * self.n
        return f'max FET [{fet}] C | max |iq| [{iq}] A'


class WristTelemetryLogger(Node):
    def __init__(self) -> None:
        super().__init__('wrist_telemetry_logger')
        p = self.declare_parameter
        p('topic', '/hsa/wrist/state')
        p('rate', 10.0)
        p('out_dir', os.path.join(os.path.expanduser(os.environ.get('HSA_WRIST_DATA', '~/hsa-ws/HSA-UMI/data/wrist')), 'telemetry'))
        p('num_axes', 6)
        p('fet_warn_c', 80.0)
        p('motor_warn_c', 80.0)
        p('stall_deg', 30.0)
        p('stall_s', 3.0)
        p('stall_iq_a', 2.0)
        p('stale_s', 2.0)
        p('warn_period_s', 10.0)
        p('report_s', 60.0)
        g = lambda k: self.get_parameter(k).value
        self.n = int(g('num_axes'))
        self.wd = Watchdog(self.n, float(g('fet_warn_c')), float(g('motor_warn_c')), float(g('stall_deg')),
                           float(g('stall_s')), float(g('stall_iq_a')), float(g('stale_s')),
                           float(g('warn_period_s')))
        self.stale_s = float(g('stale_s'))
        self.report_s = float(g('report_s'))

        out_dir = str(g('out_dir'))
        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, f'wrist_{datetime.now().strftime("%Y%m%d-%H%M%S")}.csv')
        self._f = open(self.path, 'w', newline='')
        self._w = csv.writer(self._f)
        self._w.writerow(columns(self.n))
        self._f.flush()
        self.rows = 0

        self._msg = None
        self._rx_t: float | None = None
        self._logged_t: float | None = None
        self._warned_quiet = False
        self._t_report = time.monotonic()

        from hsa_wrist_msgs.msg import WristState
        self.create_subscription(WristState, str(g('topic')), self._cb, 10)
        self.create_timer(1.0 / float(g('rate')), self._tick)
        self.get_logger().info(f'logging {g("topic")} at {float(g("rate")):.0f} Hz to {self.path}')

    def _cb(self, msg) -> None:
        self._msg = msg
        self._rx_t = time.monotonic()

    def _tick(self) -> None:
        now = time.monotonic()
        if self._msg is None or self._rx_t is None:
            return
        if now - self._rx_t > self.stale_s:
            if not self._warned_quiet:
                self.get_logger().warn(f'no /hsa/wrist/state for {now - self._rx_t:.1f} s; not logging')
                self._warned_quiet = True
            return
        self._warned_quiet = False
        if self._logged_t == self._rx_t:
            return  # nothing new since the last row
        self._logged_t = self._rx_t
        self._w.writerow(build_row(self._msg, time.time(), self.n))
        self._f.flush()
        self.rows += 1
        for text in self.wd.update(now, axis_values(self._msg, self.n)):
            self.get_logger().warn(text)
        if now - self._t_report >= self.report_s:
            self._t_report = now
            self.get_logger().info(f'{self.wd.report()} | {self.rows} rows in {os.path.basename(self.path)}')

    def close(self) -> None:
        self.get_logger().info(f'{self.rows} rows written to {self.path}')
        self._f.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WristTelemetryLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
