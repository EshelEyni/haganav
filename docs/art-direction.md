# Art direction: the city look

This is the look Haganav is aiming for. Every rendering change should move the game toward it.

![Target look: the Jabotinsky / Zayit junction in central Rosh HaAyin](images/look-target.png)

The image is a mockup, not a screenshot. It was painted from the real Rosh HaAyin map data
(the Jabotinsky / Zayit junction). The HUD in it shows features that arrive in later milestones.

## The feel in one sentence

A hot, hazy afternoon in a real Israeli town, seen from straight above: muted, dusty, worn and gritty,
with a few strong colors that matter for play.

## Rules

1. **Daylight is the default.** Do not make the city dark to make it feel serious. Night can come later as a time of day.
2. **Muted, not candy.** No bright greens, pure whites or saturated primaries in the world.
   Bright color is reserved for things the player must spot: police lights, the player's car, the HUD.
3. **Grit everywhere.** No large flat fills. Every surface gets texture: speckle, stains, patches, cracks, grime.
4. **Real places, own style.** Geometry comes from OpenStreetMap. Details come from how Israeli towns really look.
   Nothing comes from another game: no copied art, HUD, icons, fonts or layouts.
5. **Readable first.** Roads, cars and people must stay easy to see at the default zoom.

## Camera

- Perspective camera that looks **straight down** (pitch 90°).
- Default view: about **120 × 75 m** of ground on a 1280 × 800 window (about 10–11 pixels per meter).
- Because the camera looks straight down with perspective, tall things lean away from the screen center.
  As the camera moves, roofs slide and walls swing into view. This is what makes the city feel 3D. Do not fake it.
- Zoom stays close. Zooming far out is for looking around, not for play.

## Light and shadow

- One sun, from the south-west, fixed for now.
- Hard shadows. A point `h` meters high casts its shadow `0.50·h` m east and `0.36·h` m north.
- Shadow color: `rgba(22, 20, 24, 0.52)`. Overlapping shadows must not get darker (draw them as one mask).
- Wall shading: faces toward the sun are lit, faces away are darker (about 28% darker at most).
- Grime: walls get darker toward the ground (`rgba(45, 38, 30, 0.45)` at the base, fading out by mid-height).

## Palette

All world colors in RGB hex. Speckle colors are mixed in as small random dots over the base.

| Surface | Base | Speckle and detail |
| --- | --- | --- |
| Lawn (sun-dried) | `#5f6a3e` | `#556037` `#6b7547` `#757c4c` `#4b5531` `#7d7a50`, brown patches `rgba(140,125,90,0.3)` |
| Yard ground (dusty) | `#958a76` | `#8a7f6b` `#9e9380` `#837864` `#a59a86` `#7a705e`, olive patches `rgba(90,96,60,0.3)` |
| Bare earth | `#8f8471` | `#857a67` `#9a8f7b` `#7d725f` `#a29681` |
| Asphalt | `#4d4c4b` | `#44433f` `#575551` `#5e5c58` `#3c3b39`, repair patches `rgba(105,102,96,0.35)`, oil `rgba(20,18,16,0.35)`, cracks `rgba(25,24,22,0.5)` |
| Sidewalk pavers | `#6f6c66` (joints) | pavers `#8b8780` `#827e77` `#7a766f` `#918c84` `#857a70` |
| Shared street pavers | `#6e645a` (joints) | pavers `#857a6e` `#7b7064` `#8a7f72` `#776b5f` |
| Curb, white part | `#bdb9b0` | — |
| Curb, red part (no parking, near junctions) | `#8e3a33` | — |
| Curb, blue part (paid parking) | `#3a5878` | — |
| Road paint (worn) | `#d6d2c8` at 55–90% opacity | — |
| Walls (stone and plaster) | `#b9b09c` `#ada18a` `#c0baae` `#a89b84` `#b3ab98` `#9f988a` | — |
| Windows | `#273038` (dark), `#5c6b78`, `#7d8287` (reflections) | frames `#cfc9bd` |
| Roof tiles (weathered) | `#8e4a36` `#84432f` `#97563e` `#7a4232` | ridge `#5e3022`, stains `rgba(30,25,20,0.22)` and `rgba(110,110,90,0.2)` |
| Flat roof concrete | `#9d988e` | `#938e84` `#a8a398` `#8a857b`, parapet `#b8b2a6` |
| Solar water heater | panel `#253348`, frame `#9ea3a8` | tank `#c9c7c0` |
| Garden walls | `#a39a87` `#988f7c` `#aaa392` | — |
| Trees | `#2b3520` (shade) | `#3a4629` `#4a5732` `#5b673d` (light) |
| Palms | `#3e4a29` `#56603a` | trunk top `#5a4a32` |
| Bougainvillea | `#4a2a33` | `#6b2f45` `#80405a` |
| Street lamps | pole `#6b7079`, head `#2b2e36` | lamp `#cfc9b4` |

Cars and people use muted colors too:
cars `#6e2a2a` `#b9b8b2` `#2f4d4a` `#33485e` `#7b6334` `#4a4252` `#85898c` `#28282c` `#8f875f` `#a7a49b`,
clothes `#7a3030` `#c8c4ba` `#3e5568` `#8a7440` `#4f5a3a` `#4a3e58` `#2a2a2e` `#6b6259`.

Reserved accents: the player's car `#c8641c`, police blue `#2c6cff` and red `#ff3b3b`.

## Color grade

Applied to the whole world image, before the HUD:

1. Desaturate by 25%.
2. Multiply by `#e2dbcf` (a warm, hazy tint).
3. Film grain: gray noise of ±35, blended as overlay at 35%.
4. Vignette: fades to `rgba(15, 12, 10, 0.4)` at the corners.

## Israeli street details

These make the city feel like Rosh HaAyin, not a generic town:

- Red-white curbs near junctions, blue-white curbs along parking streets.
- Zebra crossings on every arm of a junction, and painted **עצור** with a stop line on minor roads.
- Red-tile hip roofs on private houses. Flat concrete roofs with solar water heaters and AC units.
- Low stone walls around yards. Palms, dark trees and bougainvillea in the gardens.
- Hebrew street names. The current street shows on a blue plate in the HUD.

## HUD

The HUD is drawn after the color grade, so it stays crisp. It is Haganav's own design:

- Top left: a blue street-name plate in Hebrew, with the area name under it.
- Bottom right: a round minimap of the real streets, north up.
- Bottom center: the OpenStreetMap credit. It is always visible.
- Later milestones add cash in shekels (top right), heat as five siren lights, and health and armor bars (bottom left).

## Where the art comes from

All textures are made by code from a fixed seed (procedural), so they are our own work and need no license.
If a hand-made asset is ever added, list it in `assets/CREDITS.md`.
