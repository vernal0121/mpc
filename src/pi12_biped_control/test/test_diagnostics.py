import numpy as np

from pi12_biped_control.diagnostics import DIAGNOSTIC_FIELDS, diagnostic_values


def test_diagnostic_schema_and_values_stay_aligned():
    data = {
        "zmp": np.zeros(2), "mpc_zmp": np.zeros(2), "support": np.zeros(4),
        "com": np.zeros(3), "com_target": np.zeros(3), "wrenches": np.zeros((2, 6)),
        "contacts": np.ones(2, dtype=bool), "planned_contacts": np.ones(2, dtype=bool),
        "mpc_ok": True, "wbc_ok": True, "mpc_ms": 1., "wbc_ms": 1., "steps": 0,
    }
    assert len(DIAGNOSTIC_FIELDS) == len(diagnostic_values(data))
    assert len(DIAGNOSTIC_FIELDS) == len(set(DIAGNOSTIC_FIELDS))
