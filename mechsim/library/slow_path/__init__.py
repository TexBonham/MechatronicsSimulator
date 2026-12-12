"""The Python slow path (ADR 0005, LIB-009, SIG-030): `SlowPathComponent`, the base a user's Python component type
derives from, and the Python counterparts of three shipped built-ins, run when a run's `signals.slow_path` names
their type. Importing this package needs the built core extension."""

from mechsim.library.slow_path.base import SlowPathComponent
from mechsim.library.slow_path.sensors import IncrementalEncoder, LimitSwitch, LoadCell, SampledSensor

__all__ = ["IncrementalEncoder", "LimitSwitch", "LoadCell", "SampledSensor", "SlowPathComponent"]
