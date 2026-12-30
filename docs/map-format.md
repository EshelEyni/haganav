# Haganav map file format, version 2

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
  The game still loads older versions. See [Versions](#versions) at the end.

## Top level

```json
{
  "format": "haganav-map",
  "version": 2,
  "attribution": "Map data © OpenStreetMap contributors, ODbL",
  "city": { ... },
  "roads": [ ... ],
  "buildings": [ ... ],
  "landuse": [ ... ],
  "graph": { ... },
  "places": [ ... ]
}
```

| Field | Type | Meaning |
| --- | --- | --- |
| `format` | string | Always `"haganav-map"`. |
| `version` | int | Always `2` for this spec. |
| `attribution` | string | Credit text. The game must show it. |
| `city` | object | See below. |
| `roads` | array | Road objects. |
| `buildings` | array | Building objects. |
| `landuse` | array | Land use area objects. |
| `graph` | object | The road graph for AI drivers. |
| `places` | array | Optional. Place objects, such as clinics and police stations. A missing list means "none". |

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
| `height` | number | Meters (> 0). |
| `height_source` | string | Where `height` comes from. One of `"tag"`, `"levels"`, `"kind"`, `"default"`. See below. |
| `footprint` | `[[x, y], ...]` | Outer ring, counter-clockwise, no repeated last point. Holes are dropped. |

### `height_source`

The pipeline takes the first rule that gives a height:

| Value | Meaning |
| --- | --- |
| `"tag"` | The OSM `height` tag, or else `building:height`. |
| `"levels"` | The OSM `building:levels` tag, plus `roof:levels`, times 3 m per floor. |
| `"kind"` | A typical height for the `kind`, from the pipeline's table. For example `"apartments"` is 15 m and `"house"` is 6 m. |
| `"default"` | Nothing is known. The pipeline writes `6.0`. |

Every height is then kept between 2.5 m and 200 m and rounded to 0.1 m.

The game keeps a `"tag"` or `"levels"` height as it is, even when it is exactly `6.0`.
For `"kind"` and `"default"`, a height of `6.0` is only a placeholder.
The game then picks its own height from the footprint size, so houses get some variety.
Other `"kind"` heights (such as 15 m for apartments) are kept.

## `landuse[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `osm_id` | int | OSM way or relation id. |
| `kind` | string | One of `"residential"`, `"commercial"`, `"industrial"`, `"park"`, `"grass"`, `"forest"`, `"farmland"`, `"water"`. |
| `polygon` | `[[x, y], ...]` | Counter-clockwise, no repeated last point. Holes are dropped. |

The pipeline cuts every area to the city's download box (its `bbox` in `cities.toml`).
One OSM area can reach kilometers past the city. Without the cut, it would stretch `bounds` far beyond the city.
A cut area keeps its `osm_id`. One OSM area can give several entries, one per piece or outer ring.

## `graph`

A directed graph over drivable roads.

| Field | Type | Meaning |
| --- | --- | --- |
| `nodes` | `[[x, y], ...]` | Intersections and road ends. |
| `edges` | array | `{ "from": int, "to": int, "length": number, "road": int }`. `from` and `to` index `nodes`. `length` is meters along the road. `road` indexes `roads`. A two-way road gives one edge in each direction. |

Every edge's `road` is drivable.
Every node can reach every other node along the edges, so an AI car never gets stuck (the graph is strongly connected).
On a one-way road, every edge follows the point order: `from` comes before `to` in the road's `points`.
A closed one-way loop, such as a roundabout, can still have edges `a → b` and `b → a`, one on each half.

## `places[]`

Spots the game needs to find. The list is optional, so older version 2 files stay valid.

| Field | Type | Meaning |
| --- | --- | --- |
| `osm_id` | int | OSM node, way or relation id. OSM numbers these three separately, so two places can share an id. |
| `kind` | string | OSM `amenity` value: `"clinic"`, `"hospital"` or `"police"` (a police station). |
| `point` | `[x, y]` | The node, or the middle of the box around an area. Inside `bounds`. |

A point often lies inside a building. It is not always a spot where a person can stand.

A hospital counts as a clinic. A police station never does.

Places have no name. The names of Israeli clinics are mostly brands of the health funds.

`mapgen --places-only` changes only this list. Then the places are newer than `osm_timestamp`,
which is the time of the roads and buildings.

## Versions

| Version | Change |
| --- | --- |
| 1 | The first version. |
| 2 | Adds `buildings[].height_source`. Before, the game read every `6.0` m height as "unknown", even a real one from a tag. |

The game still loads version 1 files. Their buildings have no `height_source`.
The game then reads every `6.0` m height as a placeholder, as it did before version 2.
