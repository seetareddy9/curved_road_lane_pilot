# Curved Road Lane Pilot Demo

This is a self-contained browser demo focused only on:

- Lane centering on a curved road.
- Lane change left/right on a curved road.
- Frenet-frame planning against a bending road centerline.
- Receding-horizon tracking with lateral acceleration control.
- One-by-one scenario descriptions and road callouts.
- Fixed-road visualization: the road stays still and the ego vehicle moves along it.

Open `index.html` in a browser. If it is already open, refresh the page.

## Walkthrough

Use `Next` and `Previous` in the Scenario Walkthrough panel:

1. Hold center through a bend.
2. Move right on a curve.
3. Move left through an S-curve.
4. Recentering after lateral offset.

Each scenario shows:

- The planner question.
- What to watch in the visualization.
- Cyan reference path from the planner.
- Green MPC rollout from the controller.
- Road callouts for the target lane, lane boundary crossing, or lane-error recovery.

No adaptive cruise control or traffic logic is included in this version.
