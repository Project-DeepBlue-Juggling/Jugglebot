"""BUG-213: pin the firmware's Activate Leg current check to its host twin.

The can-bridge firmware (``canbridge_config.h`` LEG_IQ_*, ``leg_activate.h`` bit6) and the host
check (``jugglebot/activate_current_check.py``, the reporter with its at-rest window) enforce
the SAME rule. A drift in either number silently makes one side stricter than the other, so
the operator would see the firmware end an Activate that the host calls healthy (or the
reverse). Reads the shipped sources; no compile, no hardware.
"""

from __future__ import annotations

import os
import re

from jugglebot import activate_current_check as icc
from teensy_link import activate as activate_mod

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
_FW = os.path.join(_REPO, 'ros_ws', 'src', 'jugglebot', 'Teensy_code_canbridge')


def _read(name: str) -> str:
    with open(os.path.join(_FW, name), encoding='utf-8') as f:
        return f.read()


def _cfg(name: str) -> float:
    m = re.search(rf'^constexpr\s+\w+\s+{name}\s*=\s*([0-9.]+)(?:f|ull)?\s*;',
                  _read('canbridge_config.h'), re.M)
    assert m is not None, f'{name} missing from canbridge_config.h'
    return float(m.group(1))


def test_ratio_floor_and_hold_match_the_host_check():
    assert _cfg('LEG_IQ_RATIO') == icc.IQ_RATIO
    assert _cfg('LEG_IQ_FLOOR_A') == icc.IQ_FLOOR_A
    assert _cfg('LEG_IQ_HOLD_US') / 1e6 == icc.IQ_HOLD_S


def test_firmware_freshness_bound_is_tighter_than_the_host_read():
    # The firmware reads Get_Iq at 9 ms cyclic (50 ms bound); the host reads a 1 Hz Diagnostic
    # (2.2 s bound). Different on purpose: the firmware is the faster, the host the reporter.
    assert _cfg('LEG_IQ_FRESH_US') / 1e6 < icc.DIAG_FRESH_S


def test_trip_flag_bit_matches_the_host_decoder():
    m = re.search(r'DIAG_FLAG_LEG_IQ_TRIP\s*=\s*(0x[0-9A-Fa-f]+)u?;', _read('leg_activate.h'))
    assert m is not None
    assert int(m.group(1), 16) == activate_mod.DIAG_FLAG_LEG_IQ_TRIP == 0x40


def test_the_end_name_is_the_one_the_orchestrator_matches():
    assert activate_mod.REASON_LEG_CURRENT_IMBALANCE == icc.TRIP_TAG
