"""URA integration entry point for a real Quanta X1 Pro.

Registered as ``quanta_real``; the tools, the skill library and ``vla_act`` are
identical to ``quanta_sim``, only the environment service differs
(``quanta_sim.real_server`` + the official ``x2robot`` SDK).
"""
from quanta_bridge import get_real_integration_spec as get_integration_spec  # noqa: F401
