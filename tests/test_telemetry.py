import pytest

import telemetry


def test_east_changes_longitude_and_north_changes_latitude():
    lat, lon, alt = telemetry.to_geodetic(0, 500, 0)
    east = telemetry.to_geodetic(1000, 500, 0)
    north = telemetry.to_geodetic(0, 500, 1000)
    assert alt == 500
    assert east[1] > lon and east[0] == pytest.approx(lat, abs=1e-6)
    assert north[0] > lat and north[1] == pytest.approx(lon, abs=1e-6)


@pytest.mark.parametrize("previous, current, expected", [(10, 12, 4), (359, 1, 4), (1, 359, -4)])
def test_heading_rate_handles_wrap(previous, current, expected):
    assert telemetry.heading_rate(previous, current, 0.5) == pytest.approx(expected)
