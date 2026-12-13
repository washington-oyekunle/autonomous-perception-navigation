from apn.navigation.recovery import RecoveryBehavior, RecoveryState


def test_recovery_backs_up_rotates_and_resets():
    recovery = RecoveryBehavior(blocked_limit=2, backup_steps=2, rotate_steps=2, cooldown_steps=1)
    recovery.observe(commanded_forward=True, moved_distance=0)
    recovery.observe(commanded_forward=True, moved_distance=0)
    assert recovery.state == RecoveryState.BACKUP
    assert recovery.command().linear < 0
    recovery.command()
    assert recovery.state == RecoveryState.ROTATE
    recovery.command()
    recovery.command()
    assert recovery.state == RecoveryState.COOLDOWN
    recovery.command()
    assert recovery.state == RecoveryState.NORMAL
