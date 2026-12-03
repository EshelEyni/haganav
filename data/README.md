# Game data

Generated game data lives here, such as city map files made by the pipeline in `tools/`.

Map files are made from OpenStreetMap data.
Map data © OpenStreetMap contributors, ODbL. See <https://www.openstreetmap.org/copyright>.

## Files

| File | City | How to make it again |
| --- | --- | --- |
| `rosh-haayin.json` | Rosh HaAyin, Israel | `cd tools; python -m mapgen --city rosh-haayin` |

The format is described in `docs/map-format.md`.
The game loads `rosh-haayin.json` by default when no `--map` is given.
Running the pipeline again uses the cached download in `tools/.cache/`. Add `--refresh` to download fresh OSM data.
