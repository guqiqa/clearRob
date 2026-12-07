"""ROS-independent validation for the navigation-to-chassis boundary."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Request:
    sequence: int
    received_at_s: float
    ttl_s: float
    linear_x: float
    angular_z: float
    state: str
    stop_required: bool = False
    reason: str = ""


@dataclass(frozen=True)
class Chassis:
    control_mode: str = "MANUAL"
    motion_allowed: bool = False
    emergency_stop: bool = False
    can_healthy: bool = False
    feedback_valid: bool = False
    fault_reason: str = ""


@dataclass(frozen=True)
class Decision:
    enabled: bool
    stop_required: bool
    emergency_stop: bool
    linear_x: float
    angular_z: float
    reason: str


STOP_STATES = {"WAIT_FOR_CLEARANCE", "ABORT", "FAILED", "TIMEOUT", "COMPLETED", "ABORTED", "STOPPED"}
DEPTH_STOP_STATES = {"FAULT", "BLOCKED", "EMERGENCY", "DANGER", "STOP"}


def validate_request(request: Request, chassis: Chassis, now_s: float, auto_enabled: bool,
                     emergency_stop: bool = False, max_linear_mps: float = 0.5,
                     max_angular_radps: float = 1.0) -> Decision:
    def stop(reason: str, estop: bool = False) -> Decision:
        return Decision(False, True, estop, 0.0, 0.0, reason)

    if emergency_stop or chassis.emergency_stop:
        return stop("EMERGENCY_STOP", True)
    if chassis.control_mode.upper() != "AUTONOMOUS" or not auto_enabled:
        return stop("AUTONOMOUS_MODE_DISABLED")
    if not chassis.motion_allowed:
        return stop(chassis.fault_reason or "CHASSIS_MOTION_NOT_ALLOWED")
    if not chassis.can_healthy or not chassis.feedback_valid:
        return stop("CHASSIS_FEEDBACK_OR_CAN_INVALID")
    if request.ttl_s <= 0.0 or now_s - request.received_at_s > min(request.ttl_s, 0.20):
        return stop("MOTION_REQUEST_EXPIRED")
    if request.stop_required or request.state.upper() in STOP_STATES:
        return stop(request.reason or request.state.upper())
    if not all(math.isfinite(v) for v in (request.linear_x, request.angular_z, request.ttl_s)):
        return stop("NON_FINITE_COMMAND")
    if abs(request.linear_x) < 1e-9 and abs(request.angular_z) > 1e-9:
        return stop("ZERO_RADIUS_ROTATION_REJECTED")
    if abs(request.linear_x) > max_linear_mps or abs(request.angular_z) > max_angular_radps:
        return stop("COMMAND_LIMIT_EXCEEDED")
    return Decision(True, False, False, request.linear_x, request.angular_z, "APPROVED")


def apply_depth_guard(decision: Decision, depth_state: str | None,
                      depth_age_s: float, max_age_s: float = 0.50,
                      slow_max_linear_mps: float = 0.06) -> Decision:
    """Apply the fail-safe front-depth gate after normal request validation."""
    if not decision.enabled:
        return decision
    if depth_state is None or depth_age_s < 0.0 or depth_age_s > max_age_s:
        return Decision(False, True, False, 0.0, 0.0, "DEPTH_STATE_STALE")
    state = depth_state.upper()
    if state in DEPTH_STOP_STATES or state not in {"CLEAR", "SLOW"}:
        return Decision(False, True, False, 0.0, 0.0, f"DEPTH_{state}")
    if state == "SLOW" and decision.enabled:
        limit = max(0.0, slow_max_linear_mps)
        linear = max(-limit, min(limit, decision.linear_x))
        return Decision(True, False, decision.emergency_stop, linear,
                        decision.angular_z, "DEPTH_SLOW")
    return decision
