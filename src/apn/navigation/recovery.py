"""Small deterministic recovery state machine for blocked navigation."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from apn.navigation.controller import VelocityCommand


class RecoveryState(str, Enum):
    NORMAL = "normal"
    BACKUP = "backup"
    ROTATE = "rotate"
    COOLDOWN = "cooldown"


@dataclass
class RecoveryBehavior:
    """Back up, rotate, then return control to the global planner.

    Triggered after repeated blocked forward commands. This is a simulation
    baseline; real robots need independent safety-rated stopping systems.
    """

    blocked_limit: int = 3
    backup_steps: int = 8
    rotate_steps: int = 12
    cooldown_steps: int = 5
    state: RecoveryState = RecoveryState.NORMAL
    blocked_count: int = 0
    remaining: int = 0
    attempts: int = 0

    def observe(self, *, commanded_forward: bool, moved_distance: float) -> None:
        if self.state != RecoveryState.NORMAL:
            return
        if commanded_forward and moved_distance < 1e-5:
            self.blocked_count += 1
            if self.blocked_count >= self.blocked_limit:
                self.state = RecoveryState.BACKUP
                self.remaining = self.backup_steps
                self.attempts += 1
        elif moved_distance >= 1e-5:
            self.blocked_count = 0

    def command(self) -> VelocityCommand | None:
        if self.state == RecoveryState.NORMAL:
            return None
        if self.state == RecoveryState.BACKUP:
            result = VelocityCommand(-0.18, 0.0)
        elif self.state == RecoveryState.ROTATE:
            result = VelocityCommand(0.0, 0.65)
        else:
            result = VelocityCommand(0.0, 0.0)
        self.remaining -= 1
        if self.remaining <= 0:
            if self.state == RecoveryState.BACKUP:
                self.state, self.remaining = RecoveryState.ROTATE, self.rotate_steps
            elif self.state == RecoveryState.ROTATE:
                self.state, self.remaining = RecoveryState.COOLDOWN, self.cooldown_steps
            else:
                self.state = RecoveryState.NORMAL
                self.blocked_count = 0
        return result
