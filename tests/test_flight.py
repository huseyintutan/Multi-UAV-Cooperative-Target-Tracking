import flight


def test_wait_counts_simulation_steps():
    assert len(list(flight.wait(2, 1 / 60))) == 120
