# E4 head box

A slim printed box for the FYSETC E4 board that sits flat on the front of the head's arm and grips its two side edges with four printed cams. Everything is printed except the 5.5 × 2.1 mm barrel jack: no screws, nuts or inserts to buy.

- **On the arm:** the box's flat back sits on the front of the arm, wire end down, just above the joint. Four spiral cams under the box sit beside the arm's two side edges, 4 mm thick so they stay within the arm's thickness. Each turns on a shaft through a bearing in the floor, with a knob inside the box. To fit it:
  1. Turn each knob so its dot points at the arm (cams open).
  2. Hold the box on the arm.
  3. With the lid off, turn each knob clockwise until its cam presses the arm's edge firmly (fingers, or a coin in the slot).

  The spiral's 8° pressure angle is below PETG-on-aluminium friction, so the arm can't turn a cam back. Nothing goes behind the arm, where the camera's tilt arm swings, and nothing slides along it. No measuring: arms 28 to 40 mm wide and at least 4 mm thick fit.
- **Motor wires:** each motor's four wires lie in an S-shaped slot in the bottom wall, stacked one above the other. Drop them in from above with the plug already on, then snap the lid on: it closes the slot. The S bends grip the wires, so a tug outside doesn't reach the plug, and nothing sticks out of the box. Pan goes in the left slot, tilt in the right.
- **Room for the plugs:** 30 mm deep inside, so the motors' Dupont plugs (about 15.5 mm tall) and the bend of their wires fit under the lid.
- **Board:** four printed push-rivets go through the E4's mounting holes and click under a ledge in each standoff. To release one, pinch its split tip from the back.
- **Lid:** five sprung tabs click into windows in the walls. Press each one in through its window to open.
- **The bought part:** a 5.5 × 2.1 mm panel jack, wired to PWR IN. The hole is 12.3 mm: a jack with an 11 to 12 mm thread goes straight in; for one with an 8 mm thread, push the printed reducer into the hole from outside first. Inside there's room for a nut up to 14 mm across and 17 mm of jack behind the wall.
- USB-B access on the right side (first flash only). Print `base_sma_antenna.stl` if your E4 has the external-antenna module.

Outer size 105.4 × 103.9 × 32 mm. Board geometry comes from FYSETC's E4 V1.0 dimension drawing (90 × 67 mm, 4 × Ø3.2 mm holes on an 83.5 × 60.5 mm pattern) and the E4 photos. These were checked to have zero intersection: board, plugs, wires, jack and rivets against the box and lid; the cams against the box, lid, board and the head's joint and motor; the knobs' full turning circle against the box, lid, board, jack and wires; the cams' full turning circle against the box, lid, jack and wires. Nothing reaches more than 4 mm past the box's back face (the cams), 2 mm short of the back of a 6 mm arm. The base's back is flat (no overhangs but short bridges), so it prints without supports.

## Printing (PETG, 4 walls, 25 % infill)

`e4_box_plate.3mf` has every part below on one 220 × 210 mm plate, already in print orientation and in the quantities to print (with the built-in-antenna base and the jack reducer). Open it in any slicer; on a smaller bed, use the slicer's Arrange to split it onto two plates.

| File | Qty | Orientation |
| --- | --- | --- |
| `base_pcb_antenna.stl` (or `base_sma_antenna.stl`) | 1 | flat back down, no supports |
| `lid.stl` | 1 | outside face down |
| `cam.stl` | 4 | flat, shaft up (as exported) |
| `knob.stl` | 4 | top face down (as exported) |
| `jack_reducer.stl` | 1, only for an 8 mm jack | flange down |
| `pcb_rivet.stl` | 4 (print 6) | lying on a flat (as exported) |

PLA snaps tend to break; use PETG. Print one cam and one knob first: the knob should press onto the D-shaft firmly, and the shaft should turn freely in the base's bearing.

## Changing it

```sh
pip install manifold3d trimesh
python3 e4_box.py --out out
```

Every dimension is a named value at the top of the script. `--arm-width` and `--arm-thick` only place the arm (and the cams' turn) in the 3D picture; the printed parts don't depend on them.
