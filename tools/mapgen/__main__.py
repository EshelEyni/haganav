"""Command line: python -m mapgen --city rosh-haayin [--refresh] [--download-only]

Run it from the tools/ folder. It downloads OSM data (or reuses the cache)
and writes the game map file to data/<city>.json.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .config import ConfigError, get_city
from .osm import OsmData
from .overpass import cache_path, count_elements, fetch_osm
from .writer import build_map, summarize, write_map

DATA_DIR = Path(__file__).resolve().parents[2] / "data"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="mapgen", description=__doc__)
    parser.add_argument("--city", required=True, help="city id from cities.toml")
    parser.add_argument("--refresh", action="store_true", help="download again, ignore the cache")
    parser.add_argument("--download-only", action="store_true", help="stop after the download")
    parser.add_argument("--out", type=Path, help="output file (default: data/<city>.json)")
    args = parser.parse_args(argv)

    try:
        city = get_city(args.city)
    except ConfigError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    data = fetch_osm(city, refresh=args.refresh)
    counts = count_elements(data)
    print(f"{city.name}: {counts['node']} nodes, {counts['way']} ways, "
          f"{counts['relation']} relations (cache: {cache_path(city)})")
    if args.download_only:
        return 0

    map_data = build_map(city, OsmData.from_overpass(data))
    out = args.out or DATA_DIR / f"{city.id}.json"
    size = write_map(map_data, out)
    print(summarize(map_data, size, out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
