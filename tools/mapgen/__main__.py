"""Command line: python -m mapgen --city rosh-haayin [--refresh]

Run it from the tools/ folder, or with tools/ on PYTHONPATH.
"""

from __future__ import annotations

import argparse
import sys

from .config import ConfigError, get_city
from .overpass import cache_path, count_elements, fetch_osm


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="mapgen", description=__doc__)
    parser.add_argument("--city", required=True, help="city id from cities.toml")
    parser.add_argument("--refresh", action="store_true", help="download again, ignore the cache")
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
