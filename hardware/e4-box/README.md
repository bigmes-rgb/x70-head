# E4 head box

A slim printed box for the FYSETC E4 board that clamps onto the head's flat arm.

- **Bottom face** (point it down): a 5.5 × 2.1 mm barrel jack and two PG7 cable glands for the pan (X) and tilt (Y) motor cables. Inside, a 15 mm cable bay gives the gland nuts and the cable bends room.
- **Right side:** a cut-out for the board's USB-B socket (first flash only). Print `base_sma_antenna.stl` instead of `base_pcb_antenna.stl` if your E4 has the external-antenna module; it has a 6.6 mm hole for the SMA socket.
- **Lid:** vent slots over the four motor drivers; four M3 countersunk screws into heat-set inserts.
- **Back:** two rails either side of the arm, with M4 nuts sliding inside them. Two clamp bars behind the arm pull the box tight at any height, whichever way the arm's hexagon cut-outs fall.

Outer size 105.4 × 96.9 × 28 mm (34 mm including the rails). Board geometry is from FYSETC's E4 V1.0 dimension drawing (90 × 67 mm, 4 × Ø3.2 mm holes on an 83.5 × 60.5 mm pattern) and the E4 product photos. The script checks that the board, connectors, glands and jack clear the box and the lid.

## Files

| File | Print |
| --- | --- |
| `base_pcb_antenna.stl` | 1. Rails down. The floor bridges the arm channel; add support there if your printer sags on 34 mm bridges. |
| `base_sma_antenna.stl` | instead of the one above, for the external-antenna E4 |
| `lid.stl` | 1, outside face down |
| `clamp_bar.stl` | 2, flat side down (the raised pad faces the arm) |

PETG, 0.2 mm layers, 4 walls, 25 % infill.

## Parts

| Part | Qty |
| --- | --- |
| PG7 nylon cable gland (3 to 6.5 mm cable) | 2 |
| DC-022B panel jack 5.5 × 2.1 mm (8 mm thread) | 1 |
| M3 heat-set insert, 4 mm long | 8 |
| M3 × 6 pan head (board) | 4 |
| M3 × 8 countersunk (lid) | 4 |
| M4 × 16 socket head + M4 nut (clamp) | 4 + 4 |
| Red/black wire, 0.5 mm², about 25 cm (jack to PWR IN) | 1 |

## Changing it

```sh
pip install manifold3d trimesh
python3 e4_box.py --arm-width 32 --arm-thick 6 --out out
```

`--arm-width` and `--arm-thick` set the rails and clamp bars for the head's arm; the defaults are estimates from photos, so measure the arm first. Every other dimension is a named value at the top of the script.
