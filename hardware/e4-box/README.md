# E4 head box

A slim printed box for the FYSETC E4 board that snaps onto the head's flat arm. Everything is printed except a 5.5 × 2.1 mm barrel jack: no screws, nuts or inserts.

- **Cable glands:** printed in three parts each (body, nut, cap), on the bottom face (point it down). The body screws through the wall into the nut inside. The cap screws on outside and squeezes six collet fingers around the motor wires: a 4.8 mm bundle is gripped when it is fully tight, and the bore takes up to 6.8 mm.
- **Board:** four printed push-rivets go through the E4's mounting holes and click under a ledge in each standoff. To release one, pinch its split tip from the back.
- **Lid:** five sprung tabs click into windows in the walls. Press each one in through its window to open.
- **Arm:** two clips slide into a dovetail rail on the back. The rail is closed at the top, so the box hangs on the upper clip. Each clip has a stiff hook and a sprung hook with a pull tab: hook one edge of the arm, press the other until it clicks.
- **The bought part:** a DC-022B panel jack (5.5 × 2.1 mm, 8 mm thread), wired to PWR IN.
- USB-B access on the right side (first flash only). Print `base_sma_antenna.stl` if your E4 has the external-antenna module.

Outer size 105.4 × 96.9 × 28 mm (32 mm with the rail). Board geometry comes from FYSETC's E4 V1.0 dimension drawing (90 × 67 mm, 4 × Ø3.2 mm holes on an 83.5 × 60.5 mm pattern) and the E4 photos. These pairs were checked to have zero intersection: board, connectors, glands, clips and arm against the box and lid; the gland nut and cap against the body. The cap squeezes the fingers only in its last turn.

## Printing (PETG, 4 walls, 25 % infill)

| File | Qty | Orientation |
| --- | --- | --- |
| `base_pcb_antenna.stl` (or `base_sma_antenna.stl`) | 1 | floor down, rail on the plate |
| `lid.stl` | 1 | outside face down |
| `arm_clip.stl` | 2 | standing on its end (as exported) |
| `gland_body.stl`, `gland_cap.stl`, `gland_nut.stl` | 2 each | upright, 0.12 to 0.16 mm layers for the threads |
| `pcb_rivet.stl` | 4 (print 6) | lying on a flat (as exported) |

PLA snaps tend to break; use PETG. Print one clip and one gland first and check the fit.

## Changing it

```sh
pip install manifold3d trimesh
python3 e4_box.py --arm-width 32 --arm-thick 6 --out out
```

The clips snap over the arm's edges with 0.15 mm of play, so set `--arm-width` and `--arm-thick` from caliper readings. The defaults are estimates from photos. Every other dimension is a named value at the top of the script.
