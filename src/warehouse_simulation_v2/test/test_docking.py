from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from warehouse_simulation_v2.navigation import FleetNavigation


def controller(target='A', index=2, ppo=True, action=(.299, .44)):
    return SimpleNamespace(
        ppo=ppo, target=target, index=index, path=[(-2., 0.), (-.35, 0.), (0., 0.)],
        local=SimpleNamespace(pose=(-.25, 0., 0.)), docking_logged=False,
        get_logger=Mock(), tracker=SimpleNamespace(control=Mock(return_value=action)))


@pytest.mark.parametrize('zone,sign', [('A', 1), ('B', -1), ('C', 1)])
def test_loaded_approach_brakes_and_bounds_steering(zone, sign):
    nav = controller(target=zone, action=(.299, sign*.44))
    assert FleetNavigation.predict_speed(nav, .25) == .14
    assert FleetNavigation.predict_turn(nav, sign*.1) == sign*.15
    assert FleetNavigation.predict_speed(nav, .08) == pytest.approx(.092)
    assert FleetNavigation.predict_speed(nav, .03) == .045
    nav.get_logger.return_value.info.assert_called_once()


@pytest.mark.parametrize('options', [dict(target='shelf5'), dict(target='home'),
                                     dict(index=1), dict(ppo=False)])
def test_cruise_shelves_and_mpc_keep_their_actions(options):
    nav = controller(**options)
    assert FleetNavigation.predict_speed(nav, .08) == .299
    assert FleetNavigation.predict_turn(nav, .1) == .44
    nav.get_logger.assert_not_called()


def test_limiter_preserves_smaller_actions_and_stationary_alignment():
    nav = controller(action=(.065, -.05))
    assert FleetNavigation.predict_speed(nav, .08) == .065
    assert FleetNavigation.predict_turn(nav, -.1) == -.05
    nav.predicted_turn = None  # tick clears the previous prediction before rotating.
    assert FleetNavigation.predict_turn(nav, -.3) == pytest.approx(-.495)
