# Art direction: the city look

This is the look Haganav is aiming for. Every rendering change should move the game toward it.

![Target look: the Jabotinsky / Zayit junction in central Rosh HaAyin](images/look-target.png)

The image is a mockup, not a screenshot. It was painted from the real Rosh HaAyin map data
(the Jabotinsky / Zayit junction). The HUD in it shows features that arrive in later milestones.
The code that painted it is in [`docs/mockup/`](mockup/README.md).

**Where the image and this doc differ, this doc wins.**

## The feel in one sentence

A hot, hazy afternoon in a real Israeli town, seen from straight above: muted, dusty, worn and gritty,
with a few strong colors that matter for play.

## Rules

1. **Daylight is the default.** Do not make the city dark to make it feel serious. Night can come later as a time of day.
2. **Muted, not candy.** No bright greens, pure whites or saturated primaries in the world.
   Bright color is reserved for things the player must spot: police cars and their lights, the player (on foot or in their car),
   cash on the ground, the stripe on a weapon spot, a muzzle flash, the phone over a caller, the arrest ring, the HUD.
3. **Grit everywhere.** No large flat fills. Every surface gets texture: speckle, stains, patches, cracks, grime.
4. **Real places, own style.** Geometry comes from OpenStreetMap. Details come from how Israeli towns really look.
   Nothing comes from another game: no copied art, HUD, icons, fonts or layouts.
5. **Readable first.** Roads, cars and people must stay easy to see at the default zoom.

## Camera

- Perspective camera that looks **straight down** (pitch 90°).
- Reference view: about **120 × 75 m** of ground on a 1280 × 800 window (about 10–11 pixels per meter).
- Reference camera height: **70 m** above the ground. For a 75 m tall view, that is a vertical field of view of about 56°
  (`2·atan(37.5 / 70)`). A point `h` m high then shows `70 / (70 − h)` times as far from the screen center as its foot.
- The game **starts at the closest zoom, 45 m** (#145), so the player is easy to see.
  There it sees about 77 × 48 m (about 16–17 pixels per meter). The mouse wheel zooms out. `--camera-height` picks another start.
- **Drive zoom** (#160). While the player drives, the camera rises **1.2 m for each m/s** of car speed, on top of the wheel's zoom.
  At top speed (30 m/s) that is 36 m more: from 45 m to about 81 m. The zoom trails the speed by about 0.8 s, so a hard brake does not snap the view.
  The camera also looks **0.5 s ahead** of the car, at most **12 m**. On foot it glides back to the wheel's zoom (45 m unless the wheel moved it).
  The zoom limits (45 to 1500 m) still hold.
- Because the camera looks straight down with perspective, tall things lean away from the screen center.
  As the camera moves, roofs slide and walls swing into view. This is what makes the city feel 3D. Do not fake it.
- **Drawn building heights.** The camera is only 70 m up, and real towers in Rosh HaAyin are 66 m tall.
  So buildings are drawn with a squeezed height:
  - Up to **12 m**, a building is drawn at its real height. That covers houses and low blocks.
  - Above 12 m, the extra height `x` (the meters above 12 m) is squeezed to `18·(1 − e^(−x/18))`.
    The curve starts at the real slope, so there is no kink at 12 m. It bends over and never passes **30 m**.
  - A taller building is always drawn taller, so towers still stand out. For example, 15 m is drawn as 14.8 m,
    30 m as 23.4 m, 48 m as 27.6 m and 66 m as 29.1 m.
  - Shadows and everything else that needs a building's height use the drawn height, never the real one.
    The rule is `drawnHeight()` in `src/core/drawn_height.hpp`.
- Zoom stays close. Zooming far out is for looking around, not for play.
- The closest zoom keeps the camera at least **15 m** above the highest drawn roof. That puts it 45 m up,
  where it sees about 48 m of ground from top to bottom.

## Light and shadow

- One sun, from the south-west, fixed for now.
- Hard shadows. A point `h` meters high casts its shadow `0.50·h` m east and `0.36·h` m north.
- **One shadow mask.** Draw every shadow (buildings, trees, cars, lamp poles) into one mask, as plain coverage.
  Then blend the mask over the ground once, as a normal alpha blend of the color `rgba(22, 20, 24, 0.52)`.
  So a pixel is either in shadow or not. Overlapping shadows never get darker.
- Shadows fall on the ground only, not on walls or roofs, for now.
- Wall shading: faces toward the sun are lit, faces away are darker (about 28% darker at most).
- Roof shading: tiled roof faces away from the sun are darker too (about 28% darker at most).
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
| Roof tiles (weathered) | `#8e4a36` `#84432f` `#97563e` `#7a4232` | ridge cap: the house's own tile color at 50% (for example `#47251b` on `#8e4a36`), stains `rgba(30,25,20,0.22)` and `rgba(110,110,90,0.2)` |
| Flat roof concrete | `#9d988e` | `#938e84` `#a8a398` `#8a857b`, parapet `#b8b2a6` |
| Solar water heater | panel `#253348`, frame `#9ea3a8` | tank `#c9c7c0` |
| AC unit (on flat roofs) | body `#b9bcbf` | fan `#7d8185` |
| Garden walls | `#a39a87` `#988f7c` `#aaa392` | — |
| Footpaths (through parks and yards) | `#d8c9a8` | — |
| Trees | `#2b3520` (shade) | `#3a4629` `#4a5732` `#5b673d` (light) |
| Bushes | `#2f3a22` (shade) | `#414d2c` `#525e36` `#606a40` (light) |
| Palms | `#3e4a29` `#56603a` | trunk top `#5a4a32` |
| Bougainvillea | `#4a2a33` | `#6b2f45` `#80405a` |
| Street lamps | pole `#6b7079`, head `#2b2e36` | lamp `#cfc9b4` |

Cars and people use muted colors too:
cars `#6e2a2a` `#b9b8b2` `#2f4d4a` `#33485e` `#7b6334` `#4a4252` `#85898c` `#28282c` `#8f875f` `#a7a49b`,
clothes `#7a3030` `#c8c4ba` `#3e5568` `#8a7440` `#4f5a3a` `#4a3e58` `#2a2a2e` `#6b6259`.

People on the street (see [People on the street](#people-on-the-street)):

| Part | Colors |
| --- | --- |
| Shirts | the 8 clothes colors above |
| Trousers | `#3e5568` `#2a2a2e` `#4a3e58` `#6b6259` `#4f5a3a` |
| Skin | `#a87e60` (the player's) `#8a6248` `#c49a7a` `#6e4c38` |
| Hair | `#3f3128` `#2a2a2e` `#6b6259` (gray) `#5a4a32` |
| Shoes | `#2a2a2e` |

Weapons, cash and dead people (M6, see [Weapons](#weapons), [Cash on the ground](#cash-on-the-ground)
and [Dead people](#dead-people)):

| Part | Color |
| --- | --- |
| Submachine gun | `#2b2e36` (dark metal) |
| Shot line | `#fff6c8` |
| Dust where a shot hits a wall | the wall's own color |
| Cash on the ground | `#e3b94a` (the cash color of the HUD) |
| Crate on a weapon spot | sides `#7b6334`, inside `#5a4a32` |
| Stripe on a weapon spot | `#c8641c` (the player accent) |
| Stain under a dead person | `#3b2522` |

Police, calls and the arrest (M7, see [Police](#police)). These are defaults. The user can change them:

| Part | Color |
| --- | --- |
| Police car | body `#f2f4f7`, stripe `#1f4fd1` |
| Light bar, lit | left `#2c6cff`, right `#ff3b3b` |
| Light bar, dark | left `#122b66`, right `#661818` (the lit colors at 40%) |
| Light on the ground | the color of the lit lamp, alpha 0.35 in the middle |
| Officer | shirt `#7fa3c7`, trousers and cap `#1d2740`, shoes `#17181c`. Skin as for other people |
| Muzzle flash | `#fff6c8` |
| Phone over a caller | body `#141018`, screen `#8fd0ff` |
| Arrest ring | empty part `#3a3d4a`, filled part `#3b7bff` |

Car details: headlights `#fff6c8`, tail lights `#d23030`, taxi roof sign `#ffd400`.

Reserved accents: the player `#c8641c` (the shirt on foot, the stripe on the player's car, the stripe on a weapon spot, and the aim mark), police light bar blue `#2c6cff` and red `#ff3b3b`.

The tables list the main colors. Texture generators may add a few nearby shades for variety.
They must not add a new hue.

## Player on foot

The player is a simple person made in code from low-poly shapes. No sprite, art or pose comes from another game.

- Parts: two legs with shoes, a body, two arms (short sleeves, bare forearms), a neck and a head with hair.
- Size: the person mesh is 1.75 m tall and 0.6 m across the shoulders with the arms.
  The body is a little deeper than a real chest, so from above it shows as a ring of shirt around the head.
- The player is a **1.5 times bigger** person: 0.9 m across the shoulders, the width of its 0.45 m physics circle.
- It is drawn **1.3 times larger** again, so it reads well on screen: about 20 pixels across the shoulders at the 45 m start zoom.
  (PR #146 tried 2.6. The user found that too big, so #148 set it back to 1.3.)
  The physics circle does not grow with this factor. So the drawn figure is much wider than the circle,
  and it overlaps a wall a little when the player touches it. That is accepted: a bigger circle would not fit 1.2 m garden gates.
- Colors: shirt `#c8641c` (the player accent, the same as the minimap arrow), trousers `#3e5568`,
  shoes `#2a2a2e`, skin `#a87e60`, hair `#3f3128`.
  Side faces are up to 25% darker than faces that look straight up.
- Walk: the legs swing opposite each other, and each arm swings opposite its own leg.
  The cycle moves with the distance walked, so the feet do not slide.
  A life-size person takes one cycle of two steps per 1.39 m walking and 2.0 m running. These lengths come from the leg size and swing.
  The cycle lengths grow with the figure scale (1.95 for the player: about 2.7 m walking, 3.9 m running).
  Running swings the limbs 1.5 times as far. Standing still gives a neutral pose: straight legs, arms down.
- The body dips a little at the widest step, so the lower foot always stands on the ground.
- The player casts no sun shadow. Buildings, plants, walls and lamps keep theirs.
  The player is drawn after the shadow mask, so no shadow falls on the player.
- Tree canopies hide what is under them (#77). But the player must stay easy to find.
  So a faint copy of the player, at half opacity, is drawn first, over everything. Then the player is drawn normally.
  The normal player covers the copy wherever the player is in plain view. So the copy only shows under a canopy.
- A player at 0 health lies flat for 3 s, like a knocked-down person (M6). There is no stain, because the player does not die.
  The gun is not drawn then. Near a wall the figure turns to stay clear of it, as a pedestrian does.
  Then the player wakes up at a [clinic](#clinics).

## People on the street

People arrive in M5. A pedestrian is the same low-poly person as the player on foot, made in code.
No sprite, art, character or pose comes from another game.

- Size: a pedestrian is a **life-size** person. Its physics circle has a 0.3 m radius.
  So the circle is as wide as the person mesh's shoulders (0.6 m).
- It is drawn **1.3 times larger**, the same draw factor as the player. So its shoulders are 0.78 m across,
  about 13 pixels at the 45 m start zoom. The user chose this size (#188).
- The player is a 1.5 times bigger person to begin with, so it is drawn 1.95 times life size, about 20 pixels.
  With its orange shirt, the player stays easy to pick out of a crowd.
- Walk: the same walk as the player. The cycle grows with the figure scale (1.3): about 1.8 m walking and 2.6 m running.
- Colors: each person picks a shirt, trousers, a skin tone and hair from the people rows in [Palette](#palette).
  Shoes are always `#2a2a2e`. The trousers never match the shirt.
  Each part reads its own bits of the person's look number, so the picks do not line up.
  No pedestrian ever wears the player accent `#c8641c`.
  Side faces are up to 25% darker than faces that look straight up, as on the player.
- Knocked down: a car faster than 3 m/s, and up to 10 m/s, knocks a person down.
  The person tips backward around the line across its feet, and ends flat on its back.
  The head points away from the way the person faced. Its limbs rest in the neutral pose while it falls and lies.
  The light follows the turned faces, so the chest of a lying person is lit like the top of a standing one.
  The person lies still for 3 s, then gets up unhurt. A person who is only knocked down has no stain.
- Killed (M6): bullets can kill a person. So can any car faster than 10 m/s (36 km/h), and AI cars count too.
  The user chose both (#334). See [Dead people](#dead-people).
- Shadows: pedestrians cast no sun shadow, like the player.
- Under a tree canopy a pedestrian is hidden, as a parked car is (#77). It gets no faint copy.
  Only the player and the player's car get one.
- Near a wall: a person who is knocked down or killed lies flat about 2.3 m long, so the head could land inside a building.
  So the figure turns as it falls, the smallest turn that keeps it clear: 45, 90, 135 or 180 degrees.
  It turns back as the person gets up. In a gap too narrow for any way, the person only tips as far as fits.
- Only the people in view are drawn: at most 60, the ones closest to the middle of the view.
  The [dead people](#dead-people) count too. All of them go into one mesh each frame.
- Far out, when the view is taller than 300 m (a camera about 280 m up), no pedestrian and no dead person is drawn.
  A person is then under 3 pixels wide. Higher up, the corners of the view would also reach the ring where people appear,
  so they would pop in and out in plain view.

### Dead people

Dead people arrive in M6. The user chose that people can die, and that a small dark stain lies under them (#334).
The color, the sizes and the times here are defaults. The user can change them.

- A dead person falls flat, exactly as a knocked-down person does, and does not get up.
- It lies there for up to 20 s. Then it goes away. It goes sooner when it is out of view.
  At most 20 dead people lie in the city at once. One more makes the oldest one go, even in plain view.
- A small dark stain lies flat on the ground under the person. Its color is `#3b2522`, and it is about 0.6 m wide.
  - It has an uneven edge. Each person's look number picks the shape, so the stains differ.
  - It starts when the person lies flat, and grows to its full size in 1 s.
  - The drawn person is 0.78 m across at the shoulders. So the middle of the stain is next to the chest,
    0.4 m from the body's middle line. Up to half of it shows past the arm. It keeps to the side with no wall.
  - Sun shadows fall on it, as on the rest of the ground.
  - A person who is only knocked down has none.
- The stain goes away together with the person.
- There is no other blood: no splashes, and no marks on people, cars or walls.

## Cars

Cars arrive in M4. Like the player, a car is made in code from simple low-poly shapes.
No model, sprite, name or look comes from another game. No car shows a real brand.

- Parts:
  - A lower body. The hood at the front and the trunk at the back are lower than the cabin.
  - A narrower cabin, set back from the front.
  - Dark windows: the windshield, the rear window and the side windows.
  - Four dark wheels. They show a little at the sides.
  - Headlights `#fff6c8` at the front and tail lights `#d23030` at the back.
- Size: **life size**, 4.4 m long, 1.8 m wide and 1.45 m tall. The user chose this (#150).
  At the 45 m start zoom, a car is about 73 × 30 pixels.
  The drawn car matches its physics box. So a car stops at a wall right where it seems to touch it.
  Cars are not drawn bigger, unlike the player. A bigger drawing would hide where the car really hits.
- Colors: each car body takes one of the 10 car colors in [Palette](#palette).
  Windows are `#273038` with a `#5c6b78` reflection. Tires are `#28282c`.
  Faces turned away from the sun are darker, like walls: about 28% darker at most.
- **The player's car** keeps its own body color. While the player drives it, a bold stripe in the player accent `#c8641c`
  runs front to back along the middle of the hood and the roof. The windows stay dark.
  The user chose a bold orange stripe over the roof and hood (#150).
  The width is a design detail, not the user's choice: about 0.6 m, a third of the car's width.
  The stripe goes away when the player gets out. So no other car ever shows the accent.
- **AI cars** (M5) look just like parked cars: the same shapes, the same size and the same 10 colors.
  They never show the stripe.
- **Police cars** (M7) have the same shape and size, in their own colors. See [Police](#police).
- Shadows: every car casts a sun shadow into the one shadow mask, by the rule in [Light and shadow](#light-and-shadow).
  The player's car casts one too. Only people on foot have no shadow: the player, the pedestrians and the officers.
- Draw order: the city and its shadow mask first, then the weapon spots and the cash, then the parked cars and the AI cars, then the pedestrians, then the player's car,
  then the player, then the shots, then the faint copy of the player's car.
  M7 adds more. The order is a default. The light of a police car on the ground comes before all cars.
  Police cars go with the AI cars, and officers with the pedestrians.
  After the player come the phones over callers, then the arrest ring, then the shots with their muzzle flashes.
  The stains under dead people are part of the city: they lie on the ground and the roads, under the shadows.
  The shots are see-through, so they come after everything solid.
  Cars and pedestrians are drawn after the mask is blended, like the player. So no shadow falls on them.
- Under a tree canopy, the player's car shows as a faint copy at half opacity, like the player on foot.
  The copy is drawn last, with its own depth. So its hidden inner faces, such as the cabin floor, never show through.
  Where the car is in plain view, the copy lands on the same faces in the same colors, so it changes nothing there.
  Parked cars and AI cars get no copy. They follow the canopy rule (#77), so a canopy hides them.
- Only the cars in view are drawn: at most 300, the ones closest to the middle of the view.
- Far out, when the view is taller than 300 m, a car is under about 12 pixels long.
  Then each parked car and each AI car is drawn as two plain blocks: the body, and the cabin with its dark windows and roof.
  Its wheels and lamps would be smaller than a pixel anyway. The player's car always keeps its full shape and stripe.
- Parked cars stand in the road along the curb. Israel drives on the right,
  so a parked car's nose points the way traffic moves on its side of the road.
  Cars never park along red-white curbs or on sidewalks. There are never so many that a road is blocked.
  - Density: about one car per 40 m of legal curb, in 6 m slots that a seeded chance fills.
    A city has at most 3000 parked cars. The user kept these defaults (#155).
    If more places win a car, a lottery picks which cars stay. The car closest to the player's start always stays (#327).
  - A parked car stands 0.2 m from the road's edge. At least 4.5 m of road stays open
    on a two-way road, and 3.0 m on a one-way road. So a 6.6 m two-way road has cars on one side only.
  - No car parks where it would block the street (#322): beside a building or wall that reaches into the open part
    of the road, up to 10 m before and after it, or at a bend of more than 8 degrees.
  - Only city streets with curbs get parked cars: primary, secondary, tertiary, residential,
    unclassified and plain roads. Not links, service roads, shared streets or highways.
- HUD: nothing new in M4. Cars have no names. Real brands are trademarks, and made-up names add nothing yet.
  While the player drives, the minimap arrow follows the car.

## Weapons

Weapons arrive in M6. The user chose one weapon, a submachine gun, and that the player buys the gun and its ammo
at marked spots (#334). The looks below are defaults. The user can change them.

- **The gun** is a plain submachine gun, made in code from a few boxes. It is dark metal, `#2b2e36`.
  - It copies no real gun, and no gun from another game.
  - The Uzi is a famous Israeli gun and a brand. Our gun must not look like it or be named after it.
  - It has no brand and no model name. In Hebrew it is just **תת-מקלע** ("submachine gun").
  - The player holds it out in front with both hands, at chest height. The arms do not swing then, but the legs walk as before.
    The gun ends 0.8 m in front of a life-size person, so about 1.6 m in front of the drawn player.
  - From M7, police officers can hold the same gun in the same way (see [Police](#police)).
    An officer is drawn smaller than the player, so the gun ends about 1 m in front of them.
- **A shot** is a thin, pale, straight line, `#fff6c8`. It shows for 3 simulation steps (0.05 s), and fades out.
  It starts at the end of the gun, and it is 8 cm wide: about 1.3 pixels at the 45 m start zoom.
  Where it hits a wall, there is a small puff of dust in the wall's own color.
  A trunk, a pole or the city edge gives dust in the color of dusty yard ground, `#958a76`. A car gives none.
  A person who is hit gives no splash (see [Dead people](#dead-people)).
- **The muzzle flash** (M7) is a small patch of light at the end of the gun, `#fff6c8` and 0.5 m wide.
  It shows only for the first 2 simulation steps of a shot. The player's gun has it too, not only an officer's.
- **The aim mark** is a small open ring in the player accent `#c8641c`.
  It shows only while the player holds a gun on foot. It does not show in the free camera,
  or while the player lies on the ground or is under arrest. It is part of the [HUD](#hud).
- **A weapon spot** is a small open crate on the sidewalk, with a stripe in the player accent `#c8641c`.
  The rest of the crate is muted, like the world around it.
  - It is 1.4 m long, 0.9 m wide and only 0.3 m tall. The spot is not solid, so people walk through the crate.
    A low crate hides that: from above, they seem to step over it.
  - Its long side runs along the street. The stripe, 0.34 m wide, runs across the middle, inside the crate too.
  - It casts no sun shadow, and no shadow falls on it. So it is easy to spot in the shade too.
  - It has no text and no sign. When the view is taller than 300 m, it is not drawn.
  - From M7 it also sells body armor. The crate looks the same. Only the [HUD](#hud) tells the player.
  The minimap shows each spot as a small square in the cash color `#e3b94a`.

## Cash on the ground

Dropped cash arrives in M6. The user chose that people drop a few shekels, and that the player picks them up.
The look is a default. The user can change it.

- It is a small stack of plain notes in the cash color `#e3b94a`, the same as the cash in the HUD.
- The notes have no print: no number, no face and no text. They are not a copy of a real bank note.
- It lies about 0.8 m from the feet of the dead person, on the side away from the body. So the legs never hide it.
  Next to a wall it lies more to one side, and never behind the wall. With no free spot there, it lies at the feet.
- Three notes lie on top of each other, spread a little. The lower two are darker, so their edges show.
- A note is 0.68 × 0.34 m, about 11 × 6 pixels at the 45 m start zoom. A real one would be too small to see.
- Every stack looks the same, whatever it is worth. Each one is turned its own way.
- Shadows work as for a weapon spot: it casts none, and none falls on it. When the view is taller than 300 m, it is not drawn.
- A tree canopy hides cash, as it hides a parked car.

## Clinics

From M6, cars can hurt the player: a fast hit on foot, or a hard crash while driving.
A player whose health runs out wakes up at a clinic. The user chose both rules (#334). The marker is a default.

- The minimap marks a clinic with a white dot and the letter **מ**, for **מרפאה** ("clinic").
- A hospital in the map file gets the same marker, because it helps the player in the same way. (Rosh HaAyin has none.)
- Never use a red cross or a red Star of David, on the minimap or anywhere else. Both signs are protected by law.
- **The clinic screen** covers the move to the clinic, so the view does not seem to jump.
  - The whole window goes dark in the last 0.5 s before the move, and clears in the 1 s after it. The dark is `#141018`.
    It covers the HUD too, because the minimap and the street name also change. Only the map credit stays on top.
  - A notice shows for 4 s from the move: **התעוררת במרפאה** ("you woke up at the clinic").
    Under it is the cost, for example **שילמת 40 ₪** ("you paid"). If the clinic took nothing, there is no second line.
  - It sits on a panel just above the middle of the window. The player is in the middle, so the notice does not hide them.
  - The issue (#353) set the times and the words. The colors and the exact place are defaults. The user can change them.

## Police

Police arrive in M7. The user chose the rules (#400): five levels, a chase, an arrest, and officers who shoot from level 3.
**Every look, size, time and word in this section is a default. The user can change it.**

Nothing here copies a real police force or another game. There is no badge, no emblem, no rank mark, no text,
no name of a force and no checkered pattern: not on cars, officers, the minimap or the notice.

### Police cars

- A police car has the normal car shape and the normal size. Only its colors and its light bar are different.
- The body is white, `#f2f4f7`. No other car has this color.
- A blue stripe, `#1f4fd1`, runs front to back along the middle of the hood, the roof and the trunk. It is 0.6 m wide.
  The player's stripe does not cover the trunk. That part stays in the body color.
  A police car never shows the player's orange stripe. The player can never take one.
- **The light bar** is two boxes side by side on the roof. Each one is 0.44 m long, 0.6 m wide and 0.12 m high.
  Left and right are as the driver sees them: blue `#2c6cff` on the left, red `#ff3b3b` on the right.
  The roof is 1.28 m wide, so both fit on it. The bar stands in the middle of the roof.
  It covers a short piece of the stripe.
- **On patrol** the light bar is dark: `#122b66` and `#661818`. It is dark too when a car leaves after a chase.
- **In a chase**, blue and red take turns. Each one is lit for 15 simulation steps (0.25 s), and then the other one.
  The police still flash while they search for a player who hides.
  - The lit lamp throws a soft, round patch of its own color on the ground. The patch has a radius of 3 m.
    It is strongest in the middle, with alpha 0.35, and fades to nothing at its edge.
  - All police cars flash in step. Many cars that each flash at their own time would add up to a fast flicker.
  - Never flash faster than this. Each lamp flashes 2 times a second.
    The common safety limit for people with photosensitive epilepsy is three flashes a second.
- When the view is taller than 300 m, a police car is two plain blocks, as other cars are. It still shows white and blue.
  The flashing lights are not drawn then.
- Sun shadows and tree canopies work as for an AI car.

### Officers

- An officer is the same low-poly person as a pedestrian, at the same size (see [People on the street](#people-on-the-street)).
- The shirt is light blue, `#7fa3c7`. The trousers and the cap are dark blue, `#1d2740`. The shoes are `#17181c`.
  The cap takes the place of the hair. No pedestrian wears these colors.
  The skin is picked as for other people, and an officer keeps it after death.
- At levels 1 and 2 the hands are empty. From level 3 an officer holds the gun. So the player sees when it gets dangerous.
  An officer who lies on the ground holds nothing, like the player.
- Every living officer in view is drawn, also when the list of 60 people is full. A dead one counts as one of the 60.
  When the view is taller than 300 m, none is drawn.
- An officer casts no sun shadow, like the player and the pedestrians.
- A dead officer keeps the clothes, and lies there like all [dead people](#dead-people), with the same stain.

![Officers in the game's view, close up at level 2 and at level 3 next to two passers-by, and a dead officer](images/officers.jpg)

### The phone over a caller

People who saw a crime call the police. A small phone over the head shows who is calling.
So the player understands why the chase lights come on.

- It is a plain phone with no brand: a dark body, `#141018`, and a pale screen, `#8fd0ff`.
- It is 0.5 m wide and 0.9 m high. A life-size phone would be too small to see.
- It lies flat over the head and faces the camera. It always stands upright on the screen, whichever way the person walks.
- People also call from the ground, after a car knocked them down. The phone is over their head then too.
  It stays higher than a car, so the car that hit them does not hide it.
- A tree canopy hides it, as it hides the caller.
- It shows from the crime until the call lands (4 s) or the caller dies. One person has at most one phone.
- When the view is taller than 300 m, it is not drawn, as the people are not.

![Three callers: two on their feet, and one whom a car knocked down](images/phone-over-caller.jpg)

### The arrest ring

- A flat ring on the ground around the player shows how close an arrest is. It is 0.15 m wide.
- Its outer edge is 1.6 m from the player's center on foot, and 2.9 m from the car's center while the player drives.
  A car's corner is 2.4 m from its center, so the whole car fits inside.
- The empty part is `#3a3d4a`. The filled part is `#3b7bff`. It fills clockwise from the north, which is up on the screen.
- It shows only while the arrest meter is above 0. When it is full, the player is under arrest, and it stays full until the move.
- It is drawn over cars and people, so they never hide it.

### The arrest screen

An arrested player stands still for 2 s, and then wakes up at the police station.
The screen is the same as [the clinic screen](#clinics), with other words.

- It has the same darkness (0.5 s before the move, 1 s after it), the same panel, place and colors, and the same 4 s.
- The notice says **נעצרת** ("you were arrested").
- Under it is the fine, for example **שילמת קנס של 40 ₪** ("you paid a fine of"). With no fine, there is no second line.

### The police on the minimap

- In a chase, and while the police search, each police car is a dot, `#3b7bff`, with a radius of 4 px.
  An officer on foot who is not next to a police car gets a dot too.
- All police up to 330 m away show, seen or not. Farther police do not show, not even at the edge.
- The police station has a marker of its own, but only in a chase or a search:
  a dark blue dot, `#24467a`, with the white letter **ת**, for **תחנה** ("station").
  It has the size of the clinic's marker, so it is easy to tell from a police car.
  It follows the clinic's rule for far places: the closest station sits at the edge and shows the way.
- With no chase, the minimap shows no police at all.

## Color grade

Applied to the whole world image, before the HUD, in this order:

1. Desaturate by 25% (mix each pixel 25% of the way toward its own gray).
2. Multiply by `#e2dbcf` (a warm, hazy tint).
3. Film grain. Each grain pixel is a gray value of 128 ± 35 on a 0–255 scale, picked uniformly at random.
   Blend it over the image as overlay at 35% strength.
   Make a new grain pattern every rendered frame, so it shimmers like film instead of looking like dirt on the screen.
   Seed it from the render frame number, so a given frame always looks the same.
4. Vignette: a radial fade around the window center. Measure distance from the center in window heights.
   It is clear up to 0.40 and reaches `rgba(15, 12, 10, 0.4)` at 0.95. Beyond that it stays at that color.

## Israeli street details

These make the city feel like Rosh HaAyin, not a generic town:

- Red-white curbs near junctions, blue-white curbs along parking streets.
- Zebra crossings on every arm of a junction, and painted **עצור** with a stop line on minor roads.
- Red-tile hip roofs on private houses. Flat concrete roofs with solar water heaters and AC units.
- Low stone walls around yards. Palms, dark trees and bougainvillea in the gardens.
- Hebrew street names. The current street shows on a blue plate in the HUD.

## HUD

The HUD is drawn after the color grade, so it stays crisp. It is Haganav's own design.
The street-name labels over the map are drawn after the grade too, so they stay crisp as well.

### Layout

| Place | What | Milestone |
| --- | --- | --- |
| Top left | Blue street-name plate in Hebrew, with the area name under it | M2.5 |
| Bottom right | Round minimap of the real streets, north up. In a chase it also shows [the police](#the-police-on-the-minimap) | M2.5 (map), M7 (police) |
| Bottom center | The OpenStreetMap credit. It is always visible. | M2 (already in) |
| Bottom center, above the credit | At a weapon spot: what `B` buys and the price, and a second line under it: what `V` buys and the price. In a narrow window they go above the status panel and the minimap | M6 (`B`), M7 (`V`) |
| Top right | Cash in shekels | M6 |
| Bottom left | One status panel, from top to bottom: chase lights (**מרדף**, five siren lights, only while the player is wanted), the health bar (**חיים**, as in the mockup), the armor bar (**שריון**, only with armor above 0), the ammo count (**תחמושת**, only while the player has a gun) | M6 (health and ammo), M7 (chase lights and armor) |
| Just above the middle | The notice after the player wakes up at a [clinic](#clinics) or at the [police station](#the-arrest-screen), for 4 s | M6 (clinic), M7 (police station) |
| At the mouse cursor | The aim mark, only while the player holds a gun on foot | M6 |

The status panel:

- Ammo goes at the bottom, under the bars. It does not go beside the cash.
  Cash and ammo together in a top corner is a layout that other games are known for.
- The ammo row shows only while the player has a gun. A gun with no shots left keeps its row, with a 0.
- The bottom edge of the panel stays in place. A new row makes the panel grow upward.
  The chase lights go on top.
- A lit segment stands for a twelfth of the health, rounded up. So a living player always sees at least one lit segment.
- **Chase row** (M7): five lights in a row, blue and red in turns. The first one is blue. The number of lit lights is the level.
  - It shows only while the player is wanted. When the chase ends, it goes away with no notice.
  - In a chase, the lit lights are fully bright. While the police search, the lit lights dim and brighten once a second.
    They never go below half of their brightness. So a screenshot always shows the level.
    A dimmed dome is a mix of its lit color and the unlit color. The glow gets more see-through.
  - Each light is a dome 14 px wide on a flat foot of 18 × 4 px, in a round dark socket 24 px wide.
    There are 6 px between two sockets. The glow is 36 px wide, so it reaches a little past the socket.
- **Armor row** (M7): 12 segments, the same as the health bar, and rounded up in the same way. It shows only with armor above 0.

Top: level 3 in a wide window. Bottom left: level 5 in a narrow window.
Bottom right: level 3 in a search, with the lights at half and at full brightness:

![The chase lights in a wide and in a narrow window, dim and bright](images/hud-chase-lights.jpg)

The place of the ammo count, the aim mark, the chase row and the armor row are defaults. The user can change them.

The lines at a weapon spot show only where the `B` and `V` keys work: on foot, within 1 m of the spot,
and not in the free camera or while the player lies on the ground or is under arrest.
The first line is about the gun and its ammo. It says one of these, and it is a default too:

| When | Line for `B` |
| --- | --- |
| No gun | **לחצו B לקניית תת-מקלע ו-60 כדורים ב-100 ₪** |
| With a gun | **לחצו B לקניית 60 כדורים ב-40 ₪** |
| Too little cash | **אין מספיק מזומן: תת-מקלע עולה 100 ₪**, or **אין מספיק מזומן: 60 כדורים עולים 40 ₪** |
| 60 more shots do not fit | **אין מקום לעוד 60 כדורים** |

The second line (M7) is about body armor. It says one of these, and it is a default too:

| When | Line for `V` |
| --- | --- |
| Armor below 100, and enough cash | **לחצו V לקניית אפוד מגן ב-150 ₪** |
| Armor below 100, and too little cash | **אין מספיק מזומן: אפוד מגן עולה 150 ₪** |
| Armor is full (100) | **השריון כבר מלא** |

Both lines are on one panel, and each line is centered. So they stay together, also in a narrow window.
Here is the HUD in a wide window and in a narrow one. The player has some armor and no gun:

![The two lines at a weapon spot, in a wide and in a narrow window](images/hud-weapon-spot.jpg)

On screen, the shekel sign always stands to the left of the number, with a space between them: in the cash and in every price.
In the code, a price in a Hebrew sentence is written with the number first (`formatPriceInHebrew()`).
The drawing order then puts the sign on the left.

The aim mark takes the place of the arrow cursor. While it shows, the arrow is hidden.
A screenshot never shows the mark, because the mouse can be anywhere.

In the debug view (`F3`) the cash stays in its corner. The frame counter and the title lines start below it.

The area name is the city's Hebrew name from the map file (`city.name_he`).
Later, the map pipeline may add neighborhoods from OpenStreetMap (`place=neighbourhood`).
Then the plate shows the neighborhood too.

The minimap shows the weapon spots and clinics up to 330 m away. The closest weapon spot and the closest clinic
always show. When they are farther away, their markers sit at the edge and show the way.
Markers cover the `N`, and the player's arrow covers the markers. Cash on the ground is not on the minimap.
In a chase it also shows the police and the police station (M7). See [The police on the minimap](#the-police-on-the-minimap).

### HUD colors

Sizes are in pixels on a 1280 × 800 window. Scale them with the window height.

| Element | Colors |
| --- | --- |
| Panels (behind the plate and the status panel) | fill `rgba(18, 20, 30, 0.72)`, border `rgba(255, 255, 255, 0.12)` 1.5 px, corner radius 10 px |
| Street-name plate | fill `#24467a`, inner border `#f4f1ea` 2 px, street name `#ffffff` (bold, 24 px) |
| Area name | `#d8dbe6` (14 px) |
| Labels (chase, health, ammo, armor) and the ammo count | `#e8e8ee` (bold, 13 px) |
| Cash | `#e3b94a`, with a 6 px outline of `#141018` (heavy, 44 px). The letters cover half of the outline, so 3 px show. |
| Lines at a weapon spot | `#e8e8ee` (bold, 16 px), both on one panel |
| Clinic notice and arrest notice (M7) | `#ffffff` (bold, 24 px), and the cost or the fine in `#e3b94a` (bold, 18 px), on a panel |
| Chase lights (M7) | socket `rgba(18, 20, 30, 0.75)`. Lit blue: dome `#79a6ff`, glow `#3b7bff`. Lit red: dome `#ff6b6b`, glow `#ff3b3b`. Unlit dome `#3a3d4a`. |
| Health bar | 12 segments, top-to-bottom gradient `#8fc46a` → `#4a8a3c` |
| Armor bar (M7) | 12 segments, gradient `#8fb4d6` → `#3d6390` |
| Empty bar segment | gradient `#2b2e3a` → `#22242e` |
| Minimap | background `rgba(150, 140, 120, 0.92)`. Main roads `#3b3f47` 4 px, minor roads `#6b6f78` 2.2 px. Screen view box `rgba(255, 255, 255, 0.25)`. Ring: `#141018` 5 px under `#c9a645` 2 px. |
| Minimap markers | player: arrow `#c8641c` with a `#141018` outline. Police (M7): dot `#3b7bff`, radius 4 px. Weapon spot: small square `#e3b94a`. Clinic: dot `#ffffff` with the letter **מ** in `#141018`. Police station (M7): dot `#24467a` with the letter **ת** in `#ffffff`. All four have a `#141018` outline. North: `N` in `#ffffff` with a `#141018` outline. |
| Aim mark | small open ring `#c8641c`, 2 px wide and 18 px across, with a 1 px edge of `#141018` on both sides |
| OSM credit | `rgba(255, 255, 255, 0.75)` (12 px), with a thin dark edge `rgba(20, 16, 24, 0.59)`: the text drawn 1 px off in four directions, under the text, so it stays readable on light ground |

The HUD blues and reds are a little lighter than the world's police colors, so they read well on the dark panels.

## Where the art comes from

All textures are made by code from a fixed seed (procedural), so they are our own work and need no license.
If a hand-made asset is ever added, list it in `assets/CREDITS.md`.
