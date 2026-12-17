# E4 head box

A slim printed box for the FYSETC E4 board that clamps flat onto the front of the head's arm. Everything is printed except the 5.5 × 2.1 mm barrel jack: no screws, nuts or inserts to buy.

- **On the arm:** the box's flat back sits on the front of the arm, wire end down, just above the joint. A clamp bar goes behind the arm at each end of the box, and four printed knob screws pass through the bars, beside the arm's edges, into threads in the box. Tighten them by hand. Nothing slides along the arm, and nothing needs measuring: any arm up to 40 mm wide and 14 mm thick fits between the screws.
- **Motor wires:** each motor's four wires lie in an S-shaped slot in the bottom wall, stacked one above the other. Drop them in from above with the plug already on, then snap the lid on: it closes the slot. The S bends grip the wires, so a tug outside doesn't reach the plug, and nothing sticks out of the box. Pan goes in the left slot, tilt in the right.
- **Room for the plugs:** 30 mm deep inside, so the motors' Dupont plugs (about 15.5 mm tall) and the bend of their wires fit under the lid.
- **Board:** four printed push-rivets go through the E4's mounting holes and click under a ledge in each standoff. To release one, pinch its split tip from the back.
- **Lid:** five sprung tabs click into windows in the walls. Press each one in through its window to open.
- **The bought part:** a 5.5 × 2.1 mm panel jack, wired to PWR IN. The hole is 12.3 mm: a jack with an 11 to 12 mm thread goes straight in; for one with an 8 mm thread, push the printed reducer into the hole from outside first. Inside there's room for a nut up to 14 mm across and 17 mm of jack behind the wall.
- USB-B access on the right side (first flash only). Print `base_sma_antenna.stl` if your E4 has the external-antenna module.

Outer size 105.4 × 103.9 × 32 mm. Board geometry comes from FYSETC's E4 V1.0 dimension drawing (90 × 67 mm, 4 × Ø3.2 mm holes on an 83.5 × 60.5 mm pattern) and the E4 photos. These were checked to have zero intersection: board, plugs, wires, jack, rivets, clamp bars, knob screws and arm against the box and lid; the wires, bars and screws against the board and arm; the knob screws' threads against the box's threads (with a check that a half-turn misalignment does collide, so the thread test is real). The base's back is flat (no overhangs but short bridges), so it prints without supports.

## Printing (PETG, 4 walls, 25 % infill)

| File | Qty | Orientation |
| --- | --- | --- |
| `base_pcb_antenna.stl` (or `base_sma_antenna.stl`) | 1 | flat back down, no supports |
| `lid.stl` | 1 | outside face down |
| `clamp_bar.stl` | 2 | flat |
| `knob_screw.stl` | 4 | knob down, 0.12 to 0.16 mm layers for the thread |
| `jack_reducer.stl` | 1, only for an 8 mm jack | flange down |
| `pcb_rivet.stl` | 4 (print 6) | lying on a flat (as exported) |

PLA snaps tend to break; use PETG. Print the base first, then one knob screw, and check it turns into the box smoothly before printing the rest.

## Changing it

```sh
pip install manifold3d trimesh
python3 e4_box.py --out out
```

Every dimension is a named value at the top of the script. `--arm-width` and `--arm-thick` only place the arm in the 3D picture; the printed parts don't depend on them.
