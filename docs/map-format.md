# Haganav map file format, version 1

A map file describes one city. The Python pipeline (`tools/mapgen`) writes it.
The game (`src/core/map/`) reads it.

- The file is UTF-8 JSON. Hebrew text is stored as plain UTF-8, not `\u` escapes.
- All distances are in **meters**. All heights are in meters.
- Coordinates are local and flat: `x` points **east**, `y` points **north**.
  The origin `(0, 0)` is the city center from the city config.
- A point is a JSON array `[x, y]`. Values are rounded to 0.1 m.
- Polygons are **counter-clockwise** (seen from above, `y` north).
  The closing point is **not** repeated. A polygon has at least 3 points.
- Field order does not matter. Readers ignore unknown fields, so new optional fields can be added without a new version.
- A breaking change needs a new `version` number.

## Top level

```json
{
  "format": "haganav-map",
  "version": 1,
  "attribution": "Map data © OpenStreetMap contributors, ODbL",
  "city": { ... },
  "roads": [ ... ],
  "buildings": [ ... ],
  "landuse": [ ... ],
  "graph": { ... }
}
```

| Field | Type | Meaning |
| --- | --- | --- |
| `format` | string | Always `"haganav-map"`. |
| `version` | int | Always `1` for this spec. |
| `attribution` | string | Credit text. The game must show it. |
| `city` | object | See below. |
| `roads` | array | Road objects. |
| `buildings` | array | Building objects. |
| `landuse` | array | Land use area objects. |
| `graph` | object | The road graph for AI drivers. |

## `city`

| Field | Type | Meaning |
| --- | --- | --- |
| `id` | string | Config key, for example `"rosh-haayin"`. |
| `name` | string | English name. |
| `name_he` | string | Hebrew name. |
| `center` | `[lat, lon]` | WGS84 degrees of the local origin. |
| `bounds` | `[min_x, min_y, max_x, max_y]` | Meters. Every point in the file lies inside. |
| `osm_timestamp` | string | OSM data time from Overpass (`osm3s.timestamp_osm_base`), or `""`. |

## `roads[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `id` | int | Index of this road in the `roads` array. |
| `osm_id` | int | OSM way id. |
| `kind` | string | OSM `highway` value, for example `"primary"`, `"residential"`, `"footway"`. |
| `width` | number | Full width in meters (> 0). |
| `oneway` | bool | True if traffic may only follow the point order. |
| `drivable` | bool | True if cars may use it. |
| `name_he` | string | Hebrew name, or `""`. |
| `name_en` | string | English name, or `""`. |
| `points` | `[[x, y], ...]` | Center line, at least 2 points. |

## `buildings[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `osm_id` | int | OSM way or relation id. |
| `kind` | string | OSM `building` value, for example `"yes"`, `"house"`, `"apartments"`. |
| `height` | number | Meters (> 0). The pipeline writes `6.0` when it has no better guess. The game reads `6.0` as "unknown" and picks its own height from the footprint size. |
| `footprint` | `[[x, y], ...]` | Outer ring, counter-clockwise, no repeated last point. Holes are dropped in v1. |

## `landuse[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `osm_id` | int | OSM way or relation id. |
| `kind` | string | One of `"residential"`, `"commercial"`, `"industrial"`, `"park"`, `"grass"`, `"forest"`, `"farmland"`, `"water"`. |
| `polygon` | `[[x, y], ...]` | Counter-clockwise, no repeated last point. |

## `graph`

A directed graph over drivable roads.

| Field | Type | Meaning |
| --- | --- | --- |
| `nodes` | `[[x, y], ...]` | Intersections and road ends. |
| `edges` | array | `{ "from": int, "to": int, "length": number, "road": int }`. `from` and `to` index `nodes`. `length` is meters along the road. `road` indexes `roads`. A two-way road gives one edge in each direction. |
