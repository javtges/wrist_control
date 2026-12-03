"""wrist_telemetry_logger's pure parts, without ROS: the CSV row, the error decoder and the watchdog."""

import math
from types import SimpleNamespace

from wrist_control.wrist_telemetry_logger import (
    PER_AXIS, Watchdog, axis_values, build_row, columns, decode_errors,
)


def _msg(n=6, **kw):
    d = {field: [0.0] * n for field, _ in PER_AXIS}
    d.update({'axis_state': [8] * n, 'controller_errors': [0] * n, 'odrive_errors': [0] * n,
              'disarm_reason': [0] * n, 'fet_temperature_c': [50.0] * n,
              'motor_temperature_c': [float('nan')] * n})
    d.update(kw)
    d['header'] = SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=500_000_000))
    d.setdefault('extension_age_s', 0.01)
    d.setdefault('command_age_s', 0.02)
    return SimpleNamespace(**d)


def test_columns_cover_every_field_per_axis():
    cols = columns(6)
    assert cols[:4] == ['t_wall', 't_msg', 'ext_age', 'cmd_age']
    assert len(cols) == 4 + 6 * len(PER_AXIS)
    assert 'fet_c1' in cols and 'disarm5' in cols and 'iq0' in cols


def test_row_matches_header_and_pads_short_arrays():
    m = _msg(iq_measured_a=[1.0, 2.0], controller_errors=[32])
    row = build_row(m, 1700000000.25, 6)
    cols = columns(6)
    assert len(row) == len(cols)
    assert row[cols.index('t_msg')] == '100.500' and row[cols.index('t_wall')] == '1700000000.250'
    assert row[cols.index('iq1')] == '2.0000' and row[cols.index('iq2')] == 'nan'
    assert row[cols.index('ctrl_err0')] == 32 and row[cols.index('ctrl_err3')] == 0
    vals = axis_values(m, 6)
    assert math.isnan(vals['iq_measured_a'][5]) and vals['controller_errors'][5] == 0


def test_decode_errors_names_known_bits_and_keeps_unknown_hex():
    assert decode_errors(0) == '0'
    assert decode_errors(0x20) == 'DRV_FAULT'
    assert decode_errors(0x20 | 0x2000) == 'DRV_FAULT|MOTOR_OVER_TEMP'
    assert decode_errors(0x80) == '0x80'


def test_watchdog_stall_needs_error_current_and_duration():
    wd = Watchdog(6, stall_deg=30, stall_s=3, stall_iq_a=2, warn_period_s=10)
    stalled = axis_values(_msg(extension_deg=[0, 298, 0, 0, 0, 0], command_deg=[0, 45, 0, 0, 0, 0],
                               iq_measured_a=[0.5, 3.3, 0, 0, 0, 0]), 6)
    assert wd.update(0.0, stalled) == []          # just started
    assert wd.update(2.0, stalled) == []          # not yet 3 s
    out = wd.update(3.5, stalled)
    assert len(out) == 1 and out[0].startswith('axis 1: STALLED') and '3.3 A' in out[0]
    assert wd.update(5.0, stalled) == []          # rate-limited
    assert len(wd.update(14.0, stalled)) == 1     # repeats after warn_period_s
    # error without current (e.g. HSA slipped while idle) is not a stall; the timer resets
    quiet = axis_values(_msg(extension_deg=[0, 298, 0, 0, 0, 0], command_deg=[0, 45, 0, 0, 0, 0]), 6)
    assert wd.update(15.0, quiet) == []
    assert wd.update(30.0, stalled) == [] and wd.update(33.5, stalled)


def test_watchdog_temperature_errors_and_stale_feeds():
    wd = Watchdog(6, fet_warn_c=80, stale_s=2, warn_period_s=10)
    vals = axis_values(_msg(fet_temperature_c=[50, 85, 50, 50, 50, 50], odrive_errors=[0, 0, 0x20, 0, 0, 0],
                            disarm_reason=[0, 0, 0x20, 0, 0, 0], controller_age_s=[0, 0, 0, 0, 0, 5.0]), 6)
    out = wd.update(0.0, vals)
    assert any(o.startswith('axis 1: FET 85 C') for o in out)
    assert any('axis 2: ODrive errors 0x20 = DRV_FAULT' in o for o in out)
    assert any('axis 2: disarm_reason 0x20 = DRV_FAULT' in o for o in out)
    assert any('axis 5: controller_status 5.0 s old' in o for o in out)
    assert not any('motor' in o for o in out)     # NaN motor temperature never warns
    assert wd.update(1.0, vals) == []


def test_watchdog_report_gives_maxima_then_resets():
    wd = Watchdog(2)
    wd.update(0.0, axis_values(_msg(2, fet_temperature_c=[50, 60], iq_measured_a=[-3.0, 1.0]), 2))
    wd.update(0.1, axis_values(_msg(2, fet_temperature_c=[55, 58], iq_measured_a=[1.0, 1.5]), 2))
    assert wd.report() == 'max FET [55 60] C | max |iq| [3.0 1.5] A'
    assert wd.report() == 'max FET [nan nan] C | max |iq| [0.0 0.0] A'
