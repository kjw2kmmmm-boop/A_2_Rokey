"""누출 자리에서 어느 아래 밸브를 여는지 (Isaac 없이)."""
from valve_turn import outlet_near

PIVOTS = {'IBC_North_1_Outlet': (3.1, 5.55, 0.36), 'IBC_North_2_Outlet': (4.8, 5.55, 0.36),
          'IBC_North_2_Top': (4.8, 5.96, 1.22), 'IBC_South_2_Outlet': (4.8, 1.45, 0.36)}


def test_only_the_leaking_tank_outlet_is_chosen():
    assert outlet_near(PIVOTS, 4.8, 5.0) == 'IBC_North_2_Outlet'
    assert outlet_near(PIVOTS, 4.8, 2.0) == 'IBC_South_2_Outlet'
    assert outlet_near(PIVOTS, 10.4, 5.0) is None
    assert outlet_near(PIVOTS, 3.1, 4.3) == 'IBC_North_1_Outlet'      # 새 누출 자리 (탱크 앞 1.2 m)
    assert outlet_near(PIVOTS, 4.8, 2.7) == 'IBC_South_2_Outlet'
    assert outlet_near({}, 4.8, 5.0) is None


def test_selected_tank_must_match_simulated_outlet(monkeypatch):
    from types import SimpleNamespace

    import numpy as np
    import valve_turn

    def body_world(path):
        pose = np.eye(4)
        pose[:3, 3] = PIVOTS[path]
        return pose

    sim = SimpleNamespace(_body_world=body_world, valves=[
        SimpleNamespace(valve_id=name, handle_path=name) for name in PIVOTS])
    turned = []
    monkeypatch.setattr(valve_turn, 'turn_valves', lambda _, targets: turned.append(targets))

    assert valve_turn.open_leaking_valve(sim, 4.8, 2.7, tank_id='N_2') is None
    assert turned == []
    assert valve_turn.open_leaking_valve(sim, 4.8, 2.7, tank_id='S_2') == 'IBC_South_2_Outlet'
    assert turned == [{'IBC_South_2_Outlet': 90.0}]
