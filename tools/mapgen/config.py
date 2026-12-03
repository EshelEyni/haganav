"""Load city entries from cities.toml."""

from __future__ import annotations

import tomllib
from dataclasses import dataclass
from pathlib import Path

CITIES_FILE = Path(__file__).with_name("cities.toml")


@dataclass(frozen=True)
class City:
    """One city from the config file."""

    id: str
    name: str
    name_he: str
    osm_relation: int | None
    bbox: tuple[float, float, float, float]  # south, west, north, east
    center: tuple[float, float]  # lat, lon


class ConfigError(ValueError):
    """The city config is missing or invalid."""


def _parse_city(city_id: str, raw: dict) -> City:
    try:
        bbox = tuple(float(v) for v in raw["bbox"])
        center = tuple(float(v) for v in raw["center"])
        name = str(raw["name"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ConfigError(f"city '{city_id}': {exc}") from exc
    if len(bbox) != 4 or len(center) != 2:
        raise ConfigError(f"city '{city_id}': bbox needs 4 numbers and center needs 2")
    south, west, north, east = bbox
    if not (-90 <= south < north <= 90 and -180 <= west < east <= 180):
        raise ConfigError(f"city '{city_id}': bbox must be [south, west, north, east]")
    lat, lon = center
    if not (south <= lat <= north and west <= lon <= east):
        raise ConfigError(f"city '{city_id}': center must lie inside the bbox")
    relation = raw.get("osm_relation")
    if relation is not None and (isinstance(relation, bool) or not isinstance(relation, int)):
        raise ConfigError(f"city '{city_id}': osm_relation must be a whole number")
    return City(
        id=city_id,
        name=name,
        name_he=str(raw.get("name_he", "")),
        osm_relation=int(relation) if relation is not None else None,
        bbox=bbox,  # type: ignore[arg-type]
        center=center,  # type: ignore[arg-type]
    )


def load_cities(path: Path = CITIES_FILE) -> dict[str, City]:
    """Read every city in the TOML file, keyed by id."""
    with path.open("rb") as f:
        data = tomllib.load(f)
    return {city_id: _parse_city(city_id, raw) for city_id, raw in data.items()}


def get_city(city_id: str, path: Path = CITIES_FILE) -> City:
    cities = load_cities(path)
    if city_id not in cities:
        known = ", ".join(sorted(cities)) or "(none)"
        raise ConfigError(f"unknown city '{city_id}'. Known cities: {known}")
    return cities[city_id]
