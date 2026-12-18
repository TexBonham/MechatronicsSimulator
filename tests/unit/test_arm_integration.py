"""The arm's committed channel header is the builder's (FW-071, as FW-031 for the gantry; brief M5-A1)."""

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
