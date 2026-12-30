import io
import json
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from mapgen.config import get_city
from mapgen.overpass import ENDPOINTS, build_query, cache_path, count_elements, fetch_osm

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


def test_query_asks_for_park_and_forest_multipolygons(city):
    # Big parks and woods are often relations, not ways. Without these
    # lines Overpass never sends them.
    query = build_query(city)
    assert 'relation["leisure"~"^(park|garden|playground|pitch)$"]' in query
    assert 'relation["natural"~"^(water|wood|scrub|grassland)$"]' in query


def test_a_request_does_not_name_the_project(city, tmp_path, monkeypatch):
    # Overpass is a public server. It must learn nothing about this project.
    sent = []

    def fake_urlopen(request, timeout):
        sent.append(request)
        return io.BytesIO(SAMPLE.read_bytes())

    # Only the network call is faked, so this checks the request as it would go out.
    monkeypatch.setattr(urllib.request, "urlopen", fake_urlopen)
    fetch_osm(city, cache_dir=tmp_path)
    assert len(sent) == 1
    assert sent[0].get_header("User-agent") == "osm-map-import/1.0"
    everything = f"{sent[0].full_url} {sent[0].header_items()} {sent[0].data.decode('utf-8')}"
    assert "haganav" not in everything.lower()


def test_download_is_cached_and_reused(city, tmp_path):
    calls = []

    def fake_post(url, query):
        calls.append(url)
        return SAMPLE.read_bytes()

    first = fetch_osm(city, cache_dir=tmp_path, post=fake_post)
    second = fetch_osm(city, cache_dir=tmp_path, post=fake_post)
    assert first == second
    assert len(calls) == 1  # the second run used the cache, no network
    assert cache_path(city, tmp_path).exists()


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
    assert not cache_path(city, tmp_path).exists()


def test_hebrew_names_survive_the_cache(city, tmp_path):
    data = fetch_osm(city, cache_dir=tmp_path, post=lambda u, q: SAMPLE.read_bytes())
    way = next(e for e in data["elements"] if e["id"] == 10)
    assert way["tags"]["name"] == "הרצל"
    cached = json.loads(cache_path(city, tmp_path).read_text(encoding="utf-8"))
    assert cached == data


def test_timed_out_answer_is_not_cached(city, tmp_path):
    partial = json.dumps({
        "elements": [],
        "remark": "runtime error: Query timed out in \"query\" at line 3 after 271 seconds.",
    }).encode("utf-8")

    def post(url, query):
        return partial if url == ENDPOINTS[0] else SAMPLE.read_bytes()

    data = fetch_osm(city, cache_dir=tmp_path, post=post)
    assert count_elements(data)["way"] == 2  # came from the second server


def test_non_utf8_answer_tries_the_next_server(city, tmp_path):
    def post(url, query):
        return bytes([0xFF, 0xFE, 0x20]) if url == ENDPOINTS[0] else SAMPLE.read_bytes()

    assert count_elements(fetch_osm(city, cache_dir=tmp_path, post=post))["way"] == 2


def test_changed_bbox_uses_a_new_cache_file(city, tmp_path):
    import dataclasses

    moved = dataclasses.replace(city, bbox=(32.0, 34.9, 32.2, 35.0))
    assert cache_path(city, tmp_path) != cache_path(moved, tmp_path)
