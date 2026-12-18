"""Strict-xfail stubs for the second design, the two-joint arm (brief M5-A1): ACC-046 to ACC-054 and DES-055, converted
by brief M5-A2 with the arm's cases under `test_cases/arm/`, and FW-070, the arm firmware's tick budget on the H7
measured on the emulated stretch. The oracles are the rows' closed forms in `docs/spec/acc.md` and `docs/spec/fw.md`.
"""

import pytest

A2 = "stub (brief M5-A1): the arm's case is brief M5-A2's (test_cases/arm/)"


@pytest.mark.req("ACC-046")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_046_arm_target_before_homing() -> None:
    """A1: a target at power on before homing moves nothing and is refused with not_homed."""
    raise NotImplementedError


@pytest.mark.req("ACC-047")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_047_arm_homing_origins() -> None:
    """A2: after `home` each joint's origin within 1 cm at the end point of its true origin."""
    raise NotImplementedError


@pytest.mark.req("ACC-048")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_048_arm_move_to_target() -> None:
    """A3: target (0.40, 0.10) m at the design load, the end point within 1 cm (theta_1 0.891231, theta_2 -1.453863)."""
    raise NotImplementedError


@pytest.mark.req("ACC-049")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_049_arm_workspace_refusal() -> None:
    """A4: a target outside the reach or the joint ranges is refused with outside_workspace and nothing moves."""
    raise NotImplementedError


@pytest.mark.req("ACC-050")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_050_arm_extended_hold() -> None:
    """A5: the extended pose held at the design load, drift within 1 cm over 5 s, shaft load torques within 2 % of
    0.34697 N m and 0.08346 N m."""
    raise NotImplementedError


@pytest.mark.req("ACC-051")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_051_arm_power_loss_brakes() -> None:
    """A6: on motor power loss at the A5 pose both brakes engage and the end point drops at most 1 cm."""
    raise NotImplementedError


@pytest.mark.req("ACC-052")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_052_arm_estop_mid_move() -> None:
    """A7: the E-stop mid-move cuts motor power within 20 ms, latches estop, the end point drops at most 1 cm."""
    raise NotImplementedError


@pytest.mark.req("ACC-053")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_053_arm_encoder_stuck() -> None:
    """A8: a stuck shoulder encoder mid-move latches encoder_mismatch, a stop at the deceleration, brakes engaged."""
    raise NotImplementedError


@pytest.mark.req("ACC-054")
@pytest.mark.xfail(strict=True, reason=A2)
def test_acc_054_arm_overload_stall() -> None:
    """A9: a 2.5 kg payload lifted through horizontal ends in encoder_mismatch (stall bound 1.774 kg)."""
    raise NotImplementedError


@pytest.mark.req("DES-055")
@pytest.mark.xfail(strict=True, reason=A2)
def test_des_055_arm_ships_with_its_cases() -> None:
    """The arm builds, runs and scores from `designs/arm/`, `test_cases/arm/` and `firmware/app/arm/` alone."""
    raise NotImplementedError


@pytest.mark.req("FW-070")
@pytest.mark.xfail(strict=True, reason="stub (brief M5-A1): measured by brief M5-A2 on the arm's emulated stretch")
def test_fw_070_arm_tick_budget_on_the_h7() -> None:
    """The arm firmware's worst tick emulated on the H7 within 5120 of 6400 cycles, the kinematics' tick included."""
    raise NotImplementedError
