# Outback Haul: Aussie truck driver game

Top-down road train + forklift game. Plain HTML/CSS/JS, no dependencies.

## Play
Download `index.html`, `game.css` and `game.js` into one folder and double-click `index.html` (Chrome or Edge).
Press `?` in game for all key commands.

## What's in it
- Rigs: semi-trailer, B-double, B-triple, A-double road train (converter dolly), truck and dog. Dimensions follow NHVR limits.
- Physics: power-limited 450 kW engine, 18-speed auto box, rolling + aero drag, exact kinematic trailer model (forward and reverse).
- Forklift loading, crane unloading, tutorials and a "Reversing School" explaining the angle maths.
- Autopilot parking (P, within 120 m of a bay): pulls the rig straight, then reverses in with an LQR controller built from the game's own trailer model, narrating each step.
- Radio: built-in Aussie country stations plus more from radio-browser.info (R / Q to change, M to mute).

Levels live in the `LEVELS` array in `game.js`; add one with a `build(rig)` that returns `{ map, start, stages, tips }`.
