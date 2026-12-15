"""Verify goal identity survives collision evaluation and delayed output."""

from types import SimpleNamespace

from vehicle_robot_link.goal_epoch import (
    GoalEpochTracker,
    verified_goal_velocity_admissible,
)


def epoch(goal_id, generation, active):
    """Build a goal epoch message-like value for tracker tests."""
    return SimpleNamespace(
        goal_id=goal_id,
        generation=generation,
        active=active,
    )


def command(goal_id, generation, *, x=0.2, sample=None):
    """Build a guarded velocity message-like value for admission tests."""
    return SimpleNamespace(
        goal_id=goal_id,
        goal_generation=generation,
        velocity=SimpleNamespace(
            linear=SimpleNamespace(x=x, y=0.0, z=0.0),
            angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        ),
        sample=sample or SimpleNamespace(
            instance='monitor-1',
            sequence=4,
            stop_epoch=0,
            steady_ns=1_000_000_000,
            clear=True,
        ),
    )


def test_delayed_goal_a_after_goal_b_is_dropped_even_from_same_writer():
    """Reject delayed authority and command samples from a prior goal."""
    tracker = GoalEpochTracker()
    writer = b'supervisor-gid'
    assert tracker.observe(epoch('', 0, False), writer)
    assert tracker.observe(epoch('goal-a', 1, True), writer)
    assert tracker.observe(epoch('goal-a', 2, False), writer)
    assert tracker.observe(epoch('goal-b', 3, True), writer)

    # A delayed authority message and post-collision Twist from the same DDS
    # writer cannot roll B back to A or acquire B's permission.
    assert not tracker.observe(epoch('goal-a', 1, True), writer)
    assert tracker.matches('goal-b', 3, nonzero=True)
    assert not tracker.matches('goal-a', 1, nonzero=True)

    assert not verified_goal_velocity_admissible(
        tracker.current,
        command('goal-a', 1),
        source_timestamp_ns=1_000_000_100,
        now_ns=1_000_000_200,
        previous_source_timestamp_ns=1_000_000_000,
        now_steady_ns=1_050_000_000,
        publisher_verified=True,
    )


def test_goal_velocity_requires_fresh_source_and_collision_proof():
    """Require a fresh source stamp and a valid collision proof."""
    tracker = GoalEpochTracker()
    assert tracker.observe(epoch('', 0, False), b'supervisor-gid')
    assert tracker.observe(epoch('goal-b', 3, True), b'supervisor-gid')
    proof = SimpleNamespace(
        instance='monitor-1',
        sequence=5,
        stop_epoch=0,
        steady_ns=1_000_000_000,
        clear=True,
    )
    velocity = command('goal-b', 3, sample=proof)
    args = {
        'source_timestamp_ns': 1_000_000_100,
        'now_ns': 1_100_000_000,
        'previous_source_timestamp_ns': 1_000_000_000,
        'now_steady_ns': 1_050_000_000,
        'publisher_verified': True,
    }
    assert verified_goal_velocity_admissible(tracker.current, velocity, **args)
    assert not verified_goal_velocity_admissible(
        tracker.current,
        velocity,
        **{**args, 'publisher_verified': False},
    )
    assert not verified_goal_velocity_admissible(
        tracker.current,
        velocity,
        **{**args, 'source_timestamp_ns': 1_000_000_000},
    )
    assert not verified_goal_velocity_admissible(
        tracker.current,
        velocity,
        **{**args, 'source_timestamp_ns': 700_000_000},
    )
    proof.clear = False
    assert not verified_goal_velocity_admissible(
        tracker.current, velocity, **args
    )


def test_epoch_change_requires_an_inactive_first_sample_from_the_new_writer():
    """Only establish a replacement writer after its inactive epoch."""
    tracker = GoalEpochTracker()
    assert tracker.observe(epoch('', 0, False), b'writer-a')
    assert tracker.observe(epoch('goal-a', 1, True), b'writer-a')
    assert not tracker.observe(epoch('goal-b', 0, True), b'writer-b')
    assert tracker.current.goal_id == 'goal-a'
    assert tracker.observe(epoch('', 0, False), b'writer-b')
    assert not tracker.matches('goal-a', 1, nonzero=True)
