# Tile enclosure

3D-printable enclosure for the 5×5 LED tile. Every part stays inside the 100 × 100 mm
board outline, so tiles butt edge to edge and the 20 mm LED pitch continues across seams.

![Exploded view](./preview_exploded.png)
![2×2 wall](./preview_wall.png)

## Parts

| File                | What it is                                                  | Per wall                        |
| :------------------ | :---------------------------------------------------------- | :------------------------------ |
| `frame`             | Back tray with tongues on its right and bottom edges        | every tile except the ones below |
| `frame_right_edge`  | Same, no right tongues                                      | right column                    |
| `frame_bottom_edge` | Same, no bottom tongues                                     | bottom row                      |
| `frame_corner`      | Same, no tongues                                            | bottom-right tile               |
| `grid`              | Front 5×5 light grid, open (add your own diffuser sheet)    | one per tile, optional          |
| `grid_diffuser`     | Same grid with a 0.6 mm printed diffuser skin               | alternative to `grid`           |

`stl/` holds the parts in print orientation, `step/` holds them in assembly position
(origin on the bottom-left board corner, Z = 0 on the board's bottom face).

## How tiles lock together

Each frame has two dovetail tongues on its right edge and two on its bottom edge. They
reach 6.5 mm under the next board and sit in the notches of the next frame, which keeps
the tiles aligned. An M3 screw through the next board's edge hole (2.5 mm from the edge)
goes into the tongue, so each board is clamped to its own frame and to the frames on its
left and above.

![Back view](./preview_back.png)

The frame also has:

- windows over the four edge pad rows, so boards can be soldered to each other and
  reworked from the back with the frames in place
- a service window over the MCU, reset button, status LED and J5 pad
- two keyhole slots for wall screws (head up to 8 mm wide and 4.5 mm high)

Edge connectors are not modelled: the design assumes the J1 to J4 pad rows are bridged
with solder or short wires. Bridges have 5 mm of room under the board and 3 mm above it.

## Hardware, per tile

| With a grid                                      | Without a grid                         |
| :----------------------------------------------- | :------------------------------------- |
| 8 × M3×12 cap or button head, from the back      | 8 × M3×8 from the front + 8 × M3 nuts  |
| Screws cut their thread in the grid bosses       | Nuts sit in the hex pockets at the back |

Tiles in the left column and top row use 2 or 4 screws fewer, since no tongue reaches
under them.

## Printing

- 0.2 mm layers, no supports, PLA or PETG
- Frames print back plate down
- Grids print front face down. Print `grid_diffuser` in white or natural filament, or
  switch from white to black after the first three layers for better pixel contrast.

## Assembly

1. Solder the boards together on a flat surface.
2. Lay the grids face down, then the boards with the LEDs facing down.
3. Drop the frames on from the back, starting anywhere: the notches are open on both
   faces, so the order does not matter.
4. Fit the screws from the back.

## Changing the design

All dimensions are parameters at the top of `enclosure.py`:

```
pip install cadquery
python enclosure.py
```

Useful ones: `GRID_H` (LED to diffuser distance), `STANDOFF` (room under the board),
`EAR_PLAY` (tongue fit, raise it if tiles are hard to join), `SCREW_D` and `PILOT_D`.

The parts were checked against the KiCad 3D export of the board, with neighbours on all
four sides: no interference, and 0.2 mm between adjacent frames and grids.
