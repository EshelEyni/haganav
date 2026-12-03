from pathlib import Path

import pytest

from mapgen.config import ConfigError, get_city, load_cities


def write(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "cities.toml"
    path.write_text(text, encoding="utf-8")
    return path


def test_real_config_has_rosh_haayin():
    city = get_city("rosh-haayin")
    assert city.name == "Rosh HaAyin"
    assert city.name_he == "ראש העין"
    south, west, north, east = city.bbox
    assert south < city.center[0] < north
    assert west < city.center[1] < east


def test_new_city_needs_only_a_config_entry(tmp_path):
    path = write(tmp_path, '[test-town]\nname = "Test"\nbbox = [1.0, 2.0, 1.1, 2.1]\ncenter = [1.05, 2.05]\n')
    cities = load_cities(path)
    assert list(cities) == ["test-town"]
    assert cities["test-town"].osm_relation is None


def test_unknown_city_lists_known_ones(tmp_path):
    path = write(tmp_path, '[a]\nname = "A"\nbbox = [1.0, 2.0, 1.1, 2.1]\ncenter = [1.05, 2.05]\n')
    with pytest.raises(ConfigError, match="Known cities: a"):
        get_city("b", path)


@pytest.mark.parametrize(
    "body",
    [
        'name = "X"\nbbox = [1.1, 2.0, 1.0, 2.1]\ncenter = [1.05, 2.05]',  # south > north
        'name = "X"\nbbox = [1.0, 2.0, 1.1]\ncenter = [1.05, 2.05]',  # too few numbers
        'name = "X"\nbbox = [1.0, 2.0, 1.1, 2.1]\ncenter = [5.0, 2.05]',  # center outside
        'bbox = [1.0, 2.0, 1.1, 2.1]\ncenter = [1.05, 2.05]',  # no name
        'name = "X"\nosm_relation = "abc"\nbbox = [1.0, 2.0, 1.1, 2.1]\ncenter = [1.05, 2.05]',
    ],
)
def test_bad_entries_are_rejected(tmp_path, body):
    path = write(tmp_path, "[x]\n" + body + "\n")
    with pytest.raises(ConfigError):
        load_cities(path)
