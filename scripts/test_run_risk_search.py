from pathlib import Path
import random

import pytest
import yaml

import run_risk_search as search

CONFIG = Path(__file__).resolve().parents[1] / 'config/risk_search_occluded.yaml'


def config():
    return yaml.safe_load(CONFIG.read_text())


def test_repository_config_is_valid():
    search.validate(config())


def test_split_halves_every_dimension():
    bounds = {'a': (0.0, 2.0), 'b': (10.0, 20.0)}
    children = search.split(bounds)
    assert len(children) == 4
    assert children[0] == {'a': (0.0, 1.0), 'b': (10.0, 15.0)}


def test_adaptive_grid_refines_risky_cells_first():
    grid = search.AdaptiveGrid({'a': (0.0, 4.0)}, max_depth=2)
    rng = random.Random(1)
    assert grid.next(rng) == {'a': 2.0}
    grid.observe(2.5)
    first = grid.next(rng)
    assert first in ({'a': 1.0}, {'a': 3.0})


def test_cell_of_uses_fixed_evaluation_grid():
    value = config()
    assert search.cell_of({'ego_speed_mps': 2.4, 'trigger_distance_m': 10.0,
                           'occluder_gap_m': 1.5}, value) == (2, 0, 2)  # speed 1-3.5 m/s in 5 cells


def test_case_places_van_rear_gap_before_crosswalk():
    case, extra = search.case_for({'ego_speed_mps': 1.2, 'trigger_distance_m': 14.0,
                                   'occluder_gap_m': 1.0}, config(), 11000)
    occluder = case['occluder']
    rear_edge = search.CROSSING_X_M + occluder['offset_x'] + occluder['length'] / 2
    assert rear_edge == pytest.approx(27.0 - 1.8 - 1.0)
    assert 'seed:=11000' in extra and case['pedestrian_direction'] == 'southbound'


def test_risk_classification_and_score():
    risk = config()['risk']
    near = search.summarize_run({'safety_result': {'collision': False, 'min_distance': 1.5,
                                                   'min_ttc': 2.0}}, risk)
    assert near['risk_classification'] == 'risky'
    assert 0.0 < search.risk_score(near, risk) < 1.0
    invalid = search.summarize_run({'error': 'wall timeout'}, risk)
    assert invalid['risk_classification'] == 'invalid'
    assert search.risk_score(invalid, risk) == -1.0


def test_discovery_counts_distinct_risky_cells():
    rows = [{'risk_classification': 'risky', 'cell': '0-0'},
            {'risk_classification': 'risky', 'cell': '0-0'},
            {'risk_classification': 'safe', 'cell': '1-0'},
            {'risk_classification': 'risky', 'cell': '1-1'}]
    assert search.discovery(rows) == [1, 1, 1, 2]


def test_dilemma_config_is_valid_and_red_running_is_risky():
    dilemma = yaml.safe_load((CONFIG.parent / 'risk_search_dilemma.yaml').read_text())
    search.validate(dilemma)
    record = {'safety_result': {'collision': False, 'min_distance': 6.0, 'min_ttc': None},
              'dilemma_result': {'outcome': 'ENTERED_ON_RED', 'red_light_violation': True}}
    outcome = search.summarize_run(record, dilemma['risk'])
    assert outcome['risk_classification'] == 'risky'
    no_yellow = search.summarize_run({'safety_result': {'collision': False, 'min_distance': 6.0},
                                      'dilemma_result': {'outcome': 'NO_YELLOW'}},
                                     dilemma['risk'])
    assert no_yellow['risk_classification'] == 'invalid'


def test_contact_type_separates_impact_from_stopped_contact():
    risk = config()['risk']
    assert search.contact_type(
        {'collision': True, 'ego_speed_at_first_contact_mps': 2.5}, risk) == 'impact'
    assert search.contact_type(
        {'collision': True, 'ego_speed_at_first_contact_mps': 0.01}, risk) == 'stopped_contact'
    assert search.contact_type(
        {'collision': False, 'ego_speed_at_first_contact_mps': None}, risk) is None
    assert search.contact_type({'collision': True}, risk) is None


def test_contact_type_does_not_change_risk_label():
    risk = config()['risk']
    record = {'safety_result': {'min_distance': 0.2, 'collision': True,
                                'ego_speed_at_first_contact_mps': 0.01}}
    outcome = search.summarize_run(record, risk)
    assert outcome['risk_classification'] == 'risky'
    assert outcome['contact_type'] == 'stopped_contact'


def test_only_simulator_failures_are_retried():
    assert search.crashed({'error': 'wall timeout after 150 s'})
    assert search.crashed({'safety_result': None})
    assert not search.crashed({'safety_result': {'min_distance': 3.0}})
    assert not search.crashed({'error': 'interrupted by user', 'interrupted': True})


def test_failed_attempt_is_kept_and_rerun_with_same_seed(tmp_path, monkeypatch):
    calls = []

    def fake_run(name, point, cfg, run_seed, group, timeout_wall, route, scenario):
        calls.append(run_seed)
        (group / name).mkdir()
        if len(calls) == 1:
            return {'error': 'launch exited before results: -11'}
        return {'safety_result': {'min_distance': 3.0, 'collision': False}}

    monkeypatch.setattr(search, 'execute_run', fake_run)
    cfg = config()
    cfg['budget_per_method'] = 1
    rows = search.run_method('random', 11, cfg, (None, None), tmp_path, 1.0)
    assert calls == [11000, 11000]
    assert rows[0]['attempts'] == 2
    assert rows[0]['risk_classification'] == 'safe'
    assert (tmp_path / 'random/seed_11/run_000_failed_attempt1').is_dir()
    assert (tmp_path / 'random/seed_11/run_000/record.json').is_file()
