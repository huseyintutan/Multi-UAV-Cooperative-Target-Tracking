"""The parts of the split screen that do not draw."""
from types import SimpleNamespace

import harfang_stub

harfang_stub.install()
import split_view  # noqa: E402


def aircraft(name, model, x):
    place = SimpleNamespace(GetTransform=lambda: SimpleNamespace(GetPos=lambda: SimpleNamespace(x=x, y=1000, z=0)))
    return SimpleNamespace(name=name, model_name=model, get_linear_speed=lambda: 250.0, get_altitude=lambda: 1000.0,
                           get_parent_node=lambda: place)


def test_the_target_is_always_among_the_four():
    assert split_view.choose(["a1", "a2", "a3"], ["e1"]) == ["a1", "a2", "a3", "e1"]
    assert split_view.choose(["a1", "a2", "a3", "a4"], ["e1", "e2"]) == ["a1", "a2", "a3", "e1"]
    assert split_view.choose(["a1"], ["e1"]) == ["a1", "e1"]


def test_pictures_fill_the_window():
    corners = [split_view.corner(i, 1600, 900) for i in range(4)]
    assert corners == [(0, 450), (800, 450), (0, 0), (800, 0)]


def test_title_shows_the_distance_to_the_target():
    ally, target = aircraft("ally_2", "Miuss", 0), aircraft("ennemy_1", "TFX", 750)
    assert split_view.title(ally, target) == "Miuss 2   900 km/h   1000 m   target 750 m"
    assert split_view.title(target, target) == "TFX 1   900 km/h   1000 m"


def test_cameras_do_not_use_the_random_generator():
    import random

    random.seed(1)
    expected = random.random()
    random.seed(1)
    assert split_view.NoShake().temporal_Perlin_noise(10) == 0
    assert random.random() == expected
