"""Stable CSV/topic schema shared by controller adapters."""

DIAGNOSTIC_FIELDS = [
    "zmp_x", "zmp_y", "mpc_zmp_x", "mpc_zmp_y",
    "xmin", "xmax", "ymin", "ymax",
    "com_x", "com_y", "com_z", "target_x", "target_y", "target_z",
    *[f"f{foot}_{axis}" for foot in ("r", "l") for axis in ("x", "y", "z", "mx", "my", "mz")],
    "contact_r", "contact_l", "planned_contact_r", "planned_contact_l",
    "mpc_ok", "wbc_ok", "mpc_ms", "wbc_ms", "steps",
]


def diagnostic_values(data):
    """Flatten one controller diagnostic dictionary in schema order."""
    return [
        *data["zmp"], *data["mpc_zmp"], *data["support"],
        *data["com"], *data["com_target"], *data["wrenches"].reshape(-1),
        *data["contacts"].astype(float), *data["planned_contacts"].astype(float),
        float(data["mpc_ok"]), float(data["wbc_ok"]),
        data["mpc_ms"], data["wbc_ms"], float(data["steps"]),
    ]
