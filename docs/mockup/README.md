# Target look mockup

This folder holds the code that painted `docs/images/look-target.png`.
It is kept so anyone can check a color or a size against the source.

- `mock.html` paints one 1280 × 800 frame on an HTML canvas. All textures come from a fixed seed, so every run gives the same image.
- `area.js` holds the roads, buildings and land use around the Jabotinsky / Zayit junction.
  Coordinates are in meters, with the junction at (0, 0).
- `minimap.js` holds the drivable roads within about 420 m of the junction, for the minimap.

`area.js` and `minimap.js` were cut from `data/rosh-haayin.json`.
They are OpenStreetMap data: Map data © OpenStreetMap contributors, ODbL.

## Render it

Open `mock.html` in a browser. Or make a PNG with headless Microsoft Edge (Git Bash, from this folder):

```
"/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe" --headless=new --disable-gpu \
  --hide-scrollbars --window-size=1280,800 --virtual-time-budget=4000 \
  --screenshot="$(cygpath -w "$PWD")\\look-target.png" "file:///$(cygpath -m "$PWD")/mock.html"
```

## It is a mockup, not the game

- The mockup uses the system font (Segoe UI). The game uses its own bundled font (see `assets/CREDITS.md`).
- Where the mockup and `docs/art-direction.md` differ, the doc wins.
  For example, the mockup draws car and lamp-pole shadows on their own, a little lighter.
  The game puts every shadow into one mask.
