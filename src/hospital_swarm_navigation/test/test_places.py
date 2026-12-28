"""The named places must match the signs in the world and lie in the right room."""

from pathlib import Path

from hospital_swarm_navigation.places import find_place, load_places
import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]
PLACES = load_places(str(SRC / 'hospital_swarm_navigation/config/places.yaml'))
AREAS = {a['text']: a['rect'] for a in yaml.safe_load(
    (SRC / 'hospital_swarm_gazebo/worlds/hospital_floor_layout.yaml').read_text())['areas']
    if a['text']}


def test_names_are_the_signs_in_the_world():
    assert set(PLACES) == set(AREAS)


@pytest.mark.parametrize('name', AREAS)
def test_place_is_inside_its_room(name):
    x0, y0, x1, y1 = AREAS[name]
    assert x0 + 0.3 < PLACES[name].x < x1 - 0.3
    assert y0 + 0.3 < PLACES[name].y < y1 - 0.3


def test_lookup():
    assert find_place(PLACES, 'isolation  1').name == 'ISOLATION 1'
    with pytest.raises(KeyError, match='ISOLATION 2'):
        find_place(PLACES, 'isolation ward')
