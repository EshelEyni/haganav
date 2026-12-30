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

A fresh download also changes the roads and buildings. To update only the places (clinics, hospitals and police stations), run this.
It makes one small request and leaves the rest of the file as it is:

```
cd tools; python -m mapgen --city rosh-haayin --places-only --refresh
```

The police station in `rosh-haayin.json` was added by hand, with no download (#402). It is the OpenStreetMap way 414267738.
Its point is the middle of the box around the building with the same id, as the tool would write it.
