from vehicle_dashboard_gateway.navigation import NavigationLifecycle


def test_goal_ack_waits_for_acceptance_and_correlates_snapshot():
    lifecycle = NavigationLifecycle()
    assert lifecycle.begin_goal('goal-7') is None
    assert lifecycle.snapshot()['state'] == 'pending'
    assert lifecycle.snapshot()['requestId'] == 'goal-7'
    assert lifecycle.goal_response(True) == {}
    assert lifecycle.snapshot()['state'] == 'active'


def test_goal_rejection_becomes_correlated_error_and_failed():
    lifecycle = NavigationLifecycle()
    lifecycle.begin_goal('goal-rejected')
    response = lifecycle.goal_response(False)
    assert response == {'error': 'Nav2 rejected the navigation goal'}
    assert lifecycle.snapshot()['state'] == 'failed'
    assert lifecycle.snapshot()['requestId'] == 'goal-rejected'


def test_cancel_is_not_canceled_until_nav2_result():
    lifecycle = NavigationLifecycle()
    lifecycle.begin_goal('goal-9')
    lifecycle.goal_response(True)
    assert lifecycle.begin_cancel('cancel-9') is None
    assert lifecycle.snapshot()['state'] == 'canceling'
    assert lifecycle.snapshot()['cancelRequestId'] == 'cancel-9'
    assert lifecycle.cancel_response(True) == {}
    assert lifecycle.snapshot()['state'] == 'canceling'
    lifecycle.finish('canceled')
    assert lifecycle.snapshot()['state'] == 'canceled'


def test_rejected_cancel_returns_to_active():
    lifecycle = NavigationLifecycle()
    lifecycle.begin_goal('goal-10')
    lifecycle.goal_response(True)
    lifecycle.begin_cancel('cancel-10')
    assert lifecycle.cancel_response(False) == {
        'error': 'Nav2 rejected the cancellation request'
    }
    assert lifecycle.snapshot()['state'] == 'active'
