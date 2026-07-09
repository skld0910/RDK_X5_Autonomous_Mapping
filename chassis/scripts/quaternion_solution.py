"""Re-export Mahony AHRS for scripts; source of truth is wheeltec_c30d_driver package."""

from wheeltec_c30d_driver.quaternion_solution import (  # noqa: F401
    QuaternionState,
    quaternion_solution,
)
