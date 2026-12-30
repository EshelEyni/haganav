"""Download OpenStreetMap data from Overpass, with a local cache.

One request per city. The raw JSON is cached in tools/.cache/ and reused
unless refresh is asked for.
"""

from __future__ import annotations

import hashlib
import json
import sys
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Callable
from pathlib import Path

from .config import City
from .places import KINDS as PLACE_KINDS

CACHE_DIR = Path(__file__).resolve().parent.parent / ".cache"

# Public Overpass servers, tried in order. Be polite: one request per city.
ENDPOINTS = (
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
)

# A generic client name. Every request sends it to a public server. So it holds
# no personal details, and not the name of this project either.
USER_AGENT = "osm-map-import/1.0"
TIMEOUT_SECONDS = 300


# "nwr" means nodes, ways and relations.
PLACES_LINE = f'  nwr["amenity"~"^({"|".join(PLACE_KINDS)})$"];\n'


def _query(city: City, wanted: str) -> str:
    """A query for the `wanted` lines, plus every node and way they are made of."""
    south, west, north, east = city.bbox
    return (
        f"[out:json][timeout:{TIMEOUT_SECONDS - 30}]"
        f"[bbox:{south},{west},{north},{east}];\n"
        "(\n"
        f"{wanted}"
        ");\n"
        "(._;>;);\n"
        "out body qt;\n"
    )


def build_query(city: City) -> str:
    """The Overpass QL query for everything the game map needs."""
    return _query(
        city,
        '  way["highway"];\n'
        '  way["building"];\n'
        '  relation["building"];\n'
        '  way["landuse"];\n'
        '  relation["landuse"];\n'
        '  way["leisure"~"^(park|garden|playground|pitch)$"];\n'
        '  relation["leisure"~"^(park|garden|playground|pitch)$"];\n'
        '  way["natural"~"^(water|wood|scrub|grassland)$"];\n'
        '  relation["natural"~"^(water|wood|scrub|grassland)$"];\n'
        + PLACES_LINE,
    )


def build_places_query(city: City) -> str:
    """A small query for the places only (see --places-only)."""
    return _query(city, PLACES_LINE)


def cache_path(city: City, cache_dir: Path = CACHE_DIR, *, query: str | None = None) -> Path:
    """The cache file name includes a hash of the query. A changed bbox or
    query gets a new file, so a stale download is never reused."""
    text = build_query(city) if query is None else query
    digest = hashlib.sha256(text.encode("utf-8")).hexdigest()[:10]
    return cache_dir / f"{city.id}-{digest}.json"


def _server_error(data: dict) -> str | None:
    """Overpass reports timeouts and memory limits with HTTP 200 and a
    'remark' field. The elements are then empty or partial."""
    if "elements" not in data:
        return "no 'elements' in the response"
    remark = str(data.get("remark", ""))
    if "error" in remark.lower():
        return f"server remark: {remark}"
    return None


def _http_post(url: str, query: str) -> bytes:
    body = urllib.parse.urlencode({"data": query}).encode("utf-8")
    request = urllib.request.Request(url, data=body, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(request, timeout=TIMEOUT_SECONDS) as response:
        return response.read()


def fetch_osm(
    city: City,
    *,
    query: str | None = None,
    refresh: bool = False,
    cache_dir: Path = CACHE_DIR,
    post: Callable[[str, str], bytes] = _http_post,
) -> dict:
    """Return the Overpass JSON for a city. Uses the cache when it can.

    Without `query`, it asks for everything the map needs (build_query)."""
    if query is None:
        query = build_query(city)
    path = cache_path(city, cache_dir, query=query)
    if path.exists() and not refresh:
        with path.open(encoding="utf-8") as f:
            return json.load(f)

    errors = []
    for url in ENDPOINTS:
        try:
            raw = post(url, query)
            data = json.loads(raw.decode("utf-8"))
        except (
            urllib.error.URLError,
            TimeoutError,
            json.JSONDecodeError,
            UnicodeDecodeError,
            OSError,
        ) as exc:
            errors.append(f"{url}: {exc}")
            print(f"overpass: {url} failed ({exc}), trying the next server", file=sys.stderr)
            continue
        problem = _server_error(data)
        if problem:
            errors.append(f"{url}: {problem}")
            print(f"overpass: {url} gave an incomplete answer ({problem})", file=sys.stderr)
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_bytes(raw)
        tmp.replace(path)  # atomic, so a crash never leaves half a cache file
        return data
    raise RuntimeError("all Overpass servers failed:\n  " + "\n  ".join(errors))


def count_elements(data: dict) -> dict[str, int]:
    counts = {"node": 0, "way": 0, "relation": 0}
    for element in data.get("elements", []):
        kind = element.get("type")
        if kind in counts:
            counts[kind] += 1
    return counts
