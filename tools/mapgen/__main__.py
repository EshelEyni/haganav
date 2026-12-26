"""Command line: python -m mapgen --city rosh-haayin [--refresh] [--download-only] [--places-only]

Run it from the tools/ folder. It downloads OSM data (or reuses the cache)
and writes the game map file to data/<city>.json.

With --places-only, it makes one small request and changes only the `places`
list of the existing map file. The roads and buildings stay as they are.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .config import City, ConfigError, get_city
from .osm import OsmData
from .overpass import build_places_query, build_query, cache_path, count_elements, fetch_osm
from .writer import FORMAT, build_map, replace_places, summarize, write_map

DATA_DIR = Path(__file__).resolve().parents[2] / "data"


def read_map(path: Path, city: City) -> dict:
    """Read an existing map file of this city. Raises ValueError if it is not one."""
    try:
        map_data = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ValueError(f"cannot read {path} ({exc}). Make the whole map first") from exc
    except ValueError as exc:  # bad JSON or bad UTF-8
        raise ValueError(f"{path} is not a JSON file ({exc})") from exc
    if not isinstance(map_data, dict) or map_data.get("format") != FORMAT:
        raise ValueError(f"{path} is not a {FORMAT} file")
    map_city = map_data.get("city", {}).get("id")
    if map_city != city.id:
        raise ValueError(f"{path} is a map of '{map_city}', not of '{city.id}'")
    return map_data


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="mapgen", description=__doc__)
    parser.add_argument("--city", required=True, help="city id from cities.toml")
    parser.add_argument("--refresh", action="store_true", help="download again, ignore the cache")
    parser.add_argument("--download-only", action="store_true", help="stop after the download")
    parser.add_argument("--places-only", action="store_true",
                        help="change only the places in the existing output file")
    parser.add_argument("--out", type=Path, help="output file (default: data/<city>.json)")
    args = parser.parse_args(argv)

    try:
        city = get_city(args.city)
    except ConfigError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    out = args.out or DATA_DIR / f"{city.id}.json"
    old_map = None
    if args.places_only and not args.download_only:
        # Check the file before the download, so a wrong path costs no request.
        try:
            old_map = read_map(out, city)
        except ValueError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2

    query = build_places_query(city) if args.places_only else build_query(city)
    data = fetch_osm(city, query=query, refresh=args.refresh)
    counts = count_elements(data)
    print(f"{city.name}: {counts['node']} nodes, {counts['way']} ways, "
          f"{counts['relation']} relations (cache: {cache_path(city, query=query)})")
    if args.download_only:
        return 0

    osm = OsmData.from_overpass(data)
    if old_map is not None:
        replace_places(old_map, osm)
        write_map(old_map, out)
        print(f"wrote {out}\n  places:    {len(old_map['places'])} (nothing else changed)")
        return 0

    map_data = build_map(city, osm)
    size = write_map(map_data, out)
    print(summarize(map_data, size, out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
