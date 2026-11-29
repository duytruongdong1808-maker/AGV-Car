from vehicle_dashboard_gateway.exploration import ExplorationRun
from vehicle_dashboard_gateway.frontier import Viewpoint


def start_after_map(run, *, session_id, now, map_receipt):
    assert run.start(session_id=session_id, now=now, map_receipt=map_receipt)
    assert run.observe_map(map_receipt=map_receipt + 1, now=now + 0.1)


def test_start_waits_for_a_new_map_receipt_before_selecting_frontier():
    run = ExplorationRun(map_timeout_s=3.0)

    assert run.start(session_id=12, now=20.0, map_receipt=41)

    assert run.waiting_for_map
    assert not run.selection_due
    assert not run.observe_map(map_receipt=41, now=20.1)
    assert run.observe_map(map_receipt=42, now=20.2)
    assert not run.waiting_for_map
    assert run.selection_due


def test_start_map_timeout_is_reported_without_selecting_a_stale_map():
    run = ExplorationRun(map_timeout_s=3.0)
    assert run.start(session_id=13, now=20.0, map_receipt=41)

    run.tick(now=23.0)

    assert run.state == 'stopped'
    assert run.reason == 'map did not update after exploration start'
    assert not run.selection_due


def test_success_waits_for_new_map_receipt_even_when_content_is_unchanged():
    run = ExplorationRun()
    viewpoint = Viewpoint(1.0, 2.0, 0.5)

    assert run.start(session_id=7, now=10.0, map_receipt=12)
    assert run.observe_map(map_receipt=13, now=10.1)
    assert run.begin_goal(viewpoint, 'explore-7-1')
    assert run.attempts == 1
    assert not run.goal_response('explore-7-1', accepted=True)
    run.goal_result(
        'explore-7-1', outcome='succeeded', now=11.0, map_receipt=13,
    )

    assert run.waiting_for_map
    assert not run.selection_due
    assert not run.observe_map(map_receipt=13, now=11.1)
    assert run.observe_map(map_receipt=14, now=11.2)
    assert run.selection_due
    assert run.state == 'running'


def test_failed_attempt_records_viewpoint_and_allows_an_alternate():
    run = ExplorationRun()
    first = Viewpoint(1.0, 1.0, 0.0)
    second = Viewpoint(2.0, 1.0, 0.0)
    start_after_map(run, session_id=3, now=0.0, map_receipt=5)
    run.begin_goal(first, 'explore-3-1')
    assert not run.goal_response('explore-3-1', accepted=True)
    run.goal_result('explore-3-1', outcome='failed', now=1.0, map_receipt=6)

    assert run.attempted_xy == ((1.0, 1.0),)
    assert run.waiting_for_map
    assert not run.selection_due
    assert not run.observe_map(map_receipt=6, now=1.1)
    assert run.observe_map(map_receipt=7, now=1.2)
    assert run.selection_due
    assert run.begin_goal(second, 'explore-3-2')
    assert run.attempts == 2


def test_rejected_goal_waits_for_a_new_map_receipt_before_retry():
    run = ExplorationRun()
    first = Viewpoint(1.0, 1.0, 0.0)

    start_after_map(run, session_id=31, now=0.0, map_receipt=5)
    assert run.begin_goal(first, 'explore-31-1', now=0.1)
    assert not run.goal_response(
        'explore-31-1', accepted=False, now=0.2, map_receipt=6,
    )

    assert run.attempted_xy == ((1.0, 1.0),)
    assert run.waiting_for_map
    assert not run.selection_due
    assert not run.observe_map(map_receipt=6, now=0.3)
    assert run.observe_map(map_receipt=7, now=0.4)
    assert run.selection_due


def test_stop_invalidates_a_pending_goal_until_its_late_acceptance_settles():
    run = ExplorationRun()
    start_after_map(run, session_id=4, now=0.0, map_receipt=1)
    run.begin_goal(Viewpoint(1.0, 1.0, 0.0), 'explore-4-1')

    assert run.stop('operator Stop')
    assert run.state == 'stopping'
    assert run.goal_response('explore-4-1', accepted=True)
    assert run.state == 'stopping'
    run.goal_result('explore-4-1', outcome='canceled', now=1.0, map_receipt=1)

    assert run.state == 'stopped'
    assert run.reason == 'operator Stop'
    assert run.current_goal_id is None
    assert not run.selection_due


def test_rejected_goal_and_cancel_settle_stopping_run_without_restart():
    run = ExplorationRun()
    start_after_map(run, session_id=5, now=0.0, map_receipt=2)
    run.begin_goal(Viewpoint(1.0, 1.0, 0.0), 'explore-5-1')
    run.stop('Manual takeover')

    assert not run.goal_response('explore-5-1', accepted=False)
    assert run.state == 'stopped'
    assert run.current_goal_id is None
    assert not run.begin_goal(Viewpoint(2.0, 1.0, 0.0), 'late-goal')


def test_timeout_and_attempt_limit_report_blocked():
    run = ExplorationRun(max_attempts=1, timeout_s=15.0)
    start_after_map(run, session_id=6, now=0.0, map_receipt=0)
    run.begin_goal(Viewpoint(1.0, 1.0, 0.0), 'explore-6-1')
    run.goal_response('explore-6-1', accepted=True)
    run.goal_result('explore-6-1', outcome='failed', now=1.0, map_receipt=0)

    assert not run.begin_goal(Viewpoint(2.0, 1.0, 0.0), 'explore-6-2')
    assert run.state == 'blocked'
    assert run.reason == 'maximum goal attempts reached'

    timeout = ExplorationRun(timeout_s=15.0)
    timeout.start(session_id=8, now=10.0, map_receipt=0)
    timeout.tick(now=25.0)
    assert timeout.state == 'blocked'
    assert timeout.reason == 'exploration time limit reached'


def test_map_timeout_after_arrival_stops_instead_of_reporting_completion():
    run = ExplorationRun(map_timeout_s=3.0)
    start_after_map(run, session_id=9, now=0.0, map_receipt=10)
    run.begin_goal(Viewpoint(1.0, 1.0, 0.0), 'explore-9-1')
    run.goal_response('explore-9-1', accepted=True)
    run.goal_result(
        'explore-9-1', outcome='succeeded', now=1.0, map_receipt=11,
    )

    run.tick(now=4.0)

    assert run.state == 'stopped'
    assert run.reason == 'map did not update after arrival'


def test_completion_and_blocked_outcomes_are_distinct_and_restartable():
    run = ExplorationRun()
    run.start(session_id=10, now=0.0, map_receipt=0)
    run.complete('No reachable unexplored area')
    assert run.snapshot(can_start=True) == {
        'state': 'completed',
        'reason': 'No reachable unexplored area',
        'attempts': 0,
        'canStart': True,
        'waitingForMap': False,
    }

    assert run.start(session_id=11, now=2.0, map_receipt=0)
    run.block('unsafe starting clearance')
    assert run.state == 'blocked'
    assert run.can_start


def test_pause_cancels_current_goal_and_resume_waits_for_it_to_settle():
    run = ExplorationRun()
    start_after_map(run, session_id=21, now=0.0, map_receipt=1)
    goal = Viewpoint(1.0, 1.0, 0.0)
    run.begin_goal(goal, 'explore-21-1', now=0.1)
    assert not run.goal_response('explore-21-1', accepted=True)

    assert run.pause()
    assert run.state == 'stopping'
    assert not run.resume(now=0.3, map_receipt=2)
    run.goal_result('explore-21-1', outcome='canceled', now=0.4, map_receipt=1)
    assert run.state == 'paused'
    assert run.resume(now=0.5, map_receipt=2)
    assert run.state == 'running' and run.waiting_for_map
    assert not run.selection_due
    assert run.observe_map(map_receipt=3, now=0.6)
    assert run.selection_due
    assert run.session_id == 21 and run.attempts == 1


def test_goal_level_pause_can_resume_same_frontier_goal():
    run = ExplorationRun()
    start_after_map(run, session_id=23, now=0.0, map_receipt=1)
    goal = Viewpoint(1.0, 1.0, 0.0)
    assert run.begin_goal(goal, 'explore-23-1', now=0.1)
    assert not run.goal_response('explore-23-1', accepted=True)

    assert run.pause()
    assert run.goal_paused('explore-23-1')
    assert run.state == 'paused'
    assert run.current_goal_id == 'explore-23-1'
    assert run.current_viewpoint == goal
    assert run.resume(now=0.5, map_receipt=2)
    assert run.state == 'running'
    assert run.current_goal_id == 'explore-23-1'
    assert not run.waiting_for_map
    assert not run.selection_due


def test_pause_without_goal_is_immediate_and_stop_ends_paused_session():
    run = ExplorationRun()
    run.start(session_id=22, now=0.0, map_receipt=1)

    assert not run.pause()
    assert run.state == 'paused'
    assert not run.can_start
    assert not run.stop('operator stopped while paused')
    assert run.state == 'stopped'
    assert run.can_start
