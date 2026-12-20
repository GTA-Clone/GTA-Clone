# Adding crosswalks in Tiled

Crosswalks are plain rectangles in a `crosswalks` object layer in
`resources/map.tmj`, authored the same way as the existing `roads` and
`collision` layers. The game derives *which road* and *which intersection*
each crosswalk belongs to automatically (see `IntersectionBuilder`) - you
only need to draw the rectangle where pedestrians should be allowed to
cross; no custom properties are required.

## Steps

1. Open `resources/map.tmj` in Tiled.
2. In the **Layers** panel, select the **crosswalks** layer (already present
   - this project's Phase 0 work added the layer itself, with two example
   crosswalks near the starting area so you can see the convention).
   - If you're working from a map that predates this layer, create a new
     **Object Layer** named exactly `crosswalks` (same panel/menu you'd use
     for `roads`/`collision`).
3. Select the **Insert Rectangle** tool.
4. Draw a rectangle across the road where people should be able to cross:
   - **Width/orientation**: make the rectangle span the road's own width at
     that point (so it fully covers the lanes being crossed), with a modest
     thickness in the direction of travel - think of it as the painted
     crosswalk stripe, not the whole intersection.
   - **Placement**: it must actually overlap the road rectangle in the
     `roads` layer. A crosswalk that doesn't touch any road is treated as
     invalid and excluded (reported in the startup log, e.g. *"1 crosswalk
     rect(s) rejected - not on any road"*) rather than silently breaking
     anything.
   - You do **not** need to add `Direction`/`Lanes`/any custom property to
     the crosswalk object - unlike `roads` objects, crosswalks are
     deliberately kept propertyless; the association to a road and (if
     nearby) an intersection is computed automatically every time the game
     loads the map.
5. Save the map (`Ctrl+S`). Tiled writes the `.tmj` back out in the same
   JSON format the game already reads - no export step needed.
6. Launch the game, press **Enter** past the mission prompt, then press
   **F9** to toggle the debug overlay. Your crosswalk should appear as a
   yellow-outlined rectangle; if it's associated with a detected
   intersection, a thin cyan line connects it to that intersection's
   magenta marker.

## What NOT to worry about

- **Intersections are never hand-placed.** They're derived automatically
  from wherever two perpendicular roads overlap or nearly touch. You only
  place crosswalks; the game figures out which junction (if any) each one
  belongs to.
- **A crosswalk doesn't have to be at an intersection.** A rectangle placed
  mid-block (not near any detected junction) is still valid - it just won't
  be linked to one in the overlay (no cyan line), which is correct for a
  standalone mid-block crossing.
- **Order/placement within the layer doesn't matter** - the game reads
  every rectangle in the `crosswalks` layer the same way, regardless of how
  many you add or in what order.

## Current status

As of Phase 0, crosswalks are detected, validated, and visible in the debug
overlay, but **not yet consulted by gameplay** - pedestrians don't yet avoid
roads outside crosswalks, and vehicles don't yet yield at them. That's
Phase 1/2 of the traffic-system plan. Only two example crosswalks have been
added to the map so far (deliberately - the full map hasn't been covered
yet); add more following the steps above whenever you're ready, and they'll
be picked up automatically the next time the game loads the map.
