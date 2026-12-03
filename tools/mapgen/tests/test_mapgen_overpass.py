import json
import urllib.error
from pathlib import Path

import pytest

from mapgen.config import get_city
from mapgen.overpass import ENDPOINTS, build_query, count_elements, fetch_osm

SAMPLE = Path(__file__).with_name("data") / "overpass_sample.json"


@pytest.fixture
def city():
    return get_city("rosh-haayin")


def test_query_uses_the_city_bbox(city):
    query = build_query(city)
    south, west, north, east = city.bbox
    assert f"[bbox:{south},{west},{north},{east}]" in query
    assert 'way["highway"]' in query and 'way["building"]' in query
    assert query.strip().endswith("out body qt;")


def test_download_is_cached_and_reused(city, tmp_path):
    calls = []

    def fake_post(url, query):
        calls.append(url)
        return SAMPLE.read_bytes()

    first = fetch_osm(city, cache_dir=tmp_path, post=fake_post)
    second = fetch_osm(city, cache_dir=tmp_path, post=fake_post)
    assert first == second
    assert len(calls) == 1  # the second run used the cache, no network
    assert (tmp_path / "rosh-haayin.json").exists()


def test_refresh_downloads_again(city, tmp_path):
    calls = []

    def fake_post(url, query):
        calls.append(url)
        return SAMPLE.read_bytes()

    fetch_osm(city, cache_dir=tmp_path, post=fake_post)
    fetch_osm(city, cache_dir=tmp_path, post=fake_post, refresh=True)
    assert len(calls) == 2


def test_failing_server_falls_back_to_the_next(city, tmp_path):
    def flaky_post(url, query):
        if url == ENDPOINTS[0]:
            raise urllib.error.URLError("504 gateway timeout")
        return SAMPLE.read_bytes()

    data = fetch_osm(city, cache_dir=tmp_path, post=flaky_post)
    assert count_elements(data) == {"node": 4, "way": 2, "relation": 1}


def test_all_servers_failing_raises_and_writes_no_cache(city, tmp_path):
    def broken_post(url, query):
        raise urllib.error.URLError("down")

    with pytest.raises(RuntimeError, match="all Overpass servers failed"):
        fetch_osm(city, cache_dir=tmp_path, post=broken_post)
    assert not (tmp_path / "rosh-haayin.json").exists()


def test_hebrew_names_survive_the_cache(city, tmp_path):
    data = fetch_osm(city, cache_dir=tmp_path, post=lambda u, q: SAMPLE.read_bytes())
    way = next(e for e in data["elements"] if e["id"] == 10)
    assert way["tags"]["name"] == "הרצל"
    cached = json.loads((tmp_path / "rosh-haayin.json").read_text(encoding="utf-8"))
    assert cached == data
