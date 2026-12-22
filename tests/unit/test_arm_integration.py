"""The arm's committed firmware files against its design: the channel header is the builder's (FW-071, as FW-031 for
the gantry; brief M5-A1), and the lower limits that bound the homing back-off are the design's (FW-062; brief M6-F1)."""

import re

import pytest

from mechsim.design.schema import load_design
from mechsim.testing.core_driver import core_builder
from mechsim.testing.schema import ROOT


@pytest.mark.req("FW-071")
def test_committed_arm_channel_header_is_the_builder_output() -> None:
    build = core_builder(load_design(ROOT / "designs" / "arm" / "design.yaml"))
    assert build.chip is not None
    committed = (ROOT / "firmware" / "app" / "arm" / "channels.h").read_text(encoding="utf-8")
    assert committed == build.chip.channels_header


@pytest.mark.req("FW-062")
@pytest.mark.parametrize("joint", ["shoulder", "elbow"])
def test_the_arm_firmwares_lower_limits_are_the_designs(joint: str) -> None:
    """`arm.c` refuses to build with a back-off bound below the switch's angle less this limit, so a design whose limit
    moves must move the constant with it."""
    design = load_design(ROOT / "designs" / "arm" / "design.yaml")
    limits = next(item for item in design.joints if item.name == joint).angular[0].limits
    assert limits is not None
    text = (ROOT / "firmware" / "app" / "arm" / "arm_config.h").read_text(encoding="utf-8")
    found = re.findall(rf"^#define ARM_{joint.upper()}_LOWER_LIMIT_URAD \((-\d+)\)$", text, re.MULTILINE)
    assert found == [str(round(limits.lower * 1e6))]
