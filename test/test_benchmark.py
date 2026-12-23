import pytest

from tb4_formation.benchmark import NOMINAL, ROUTES, Route, passes, trial


@pytest.mark.parametrize("name", ROUTES)
def test_seeded_formation_scenario(name):
    summary, _ = trial(name, seed=3, method="formation")
    assert passes(summary), summary


@pytest.mark.parametrize("name", ["s_turns", "two_left_turns"])
def test_turn_path_error_against_bearing_only_baseline(name):
    formation, _ = trial(name, seed=3, method="formation")
    baseline, _ = trial(name, seed=3, method="direct")
    assert formation["completed"] and baseline["completed"]
    assert formation["turn_rmse_m"] < baseline["turn_rmse_m"]


@pytest.mark.parametrize("name", NOMINAL)
def test_reference_projection_inverts_the_analytic_route(name):
    route = Route(ROUTES[name])
    for index in range(101):
        station = route.length * index / 100
        pose, _ = route.at(station)
        along, offset = route.project(pose)
        assert along == pytest.approx(station, abs=1e-8)
        assert offset == pytest.approx(0.0, abs=1e-8)
