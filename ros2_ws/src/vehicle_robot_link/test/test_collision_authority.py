"""Exercise restart, stale samples and STOP/CLEAR coalescing without ROS."""
from types import SimpleNamespace

from vehicle_robot_link.collision_authority import CollisionAuthority, GoalFence


def sample(instance='first', seq=1, epoch=0, clear=True, stamp=10_000_000_000):
    return SimpleNamespace(instance=instance, sequence=seq, stop_epoch=epoch,
                           clear=clear, steady_ns=stamp)


def test_authority_expires_and_old_writer_cannot_restore_goal():
    guard = CollisionAuthority()
    now = 10_000_000_000
    assert guard.current(now) is None
    guard.observe(sample(), now)
    first = guard.current(now)
    assert first == ('first', 0)
    guard.observe(sample(seq=3, epoch=1), now)
    assert guard.current(now) != first
    guard.observe(sample(seq=2), now)
    assert guard.current(now) != first
    guard.observe(sample(instance='second', clear=False), now)
    guard.observe(sample(seq=4), now)
    assert guard.current(now) is None
    guard.observe(sample(instance='second', seq=2), now)
    assert guard.current(now) == ('second', 0)
    assert guard.current(now + 1_000_000_000) is None


def test_restart_retains_unresolved_goal(tmp_path):
    first = GoalFence(tmp_path / 'goal')
    assert first.acquire()
    restarted = GoalFence(tmp_path / 'goal')
    assert not restarted.acquire()
    first.release()
    assert restarted.acquire()
    restarted.release()
