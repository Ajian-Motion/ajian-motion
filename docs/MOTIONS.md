**English**　 · 　[简体中文](MOTIONS.zh-CN.md)　 · 　[日本語](MOTIONS.ja.md)

# Motion catalog

Use the number in the viewer and the ID with `--example`. The original numbering is preserved.

| # | Motion | ID | Source | s |
| --- | --- | --- | --- | ---: |
| 08 | Coordinated run | `run` | Controller | 4.00 |
| 09 | Walk | `walk` | Controller | 4.00 |
| 10 | Sprint | `sprint` | Controller | 5.40 |
| 12 | Turn and wave | `06-wave` | Saved track | 5.23 |
| 13 | Check a shoe | `04-shoes` | Saved track | 4.85 |
| 14 | Steady a tray | `tray-stop` | Saved track | 3.87 |
| 16 | Wave on a run | `run-hello` | Saved track | 4.20 |
| 17 | From low to high | `raise-cup` | Saved track | 6.42 |
| 21 | Offer with a left step | `offer-left` | Saved track | 2.80 |
| 23 | Set it down | `set-case` | Saved track | 4.58 |
| 25 | Step forward | `forward` | Saved track | 4.83 |
| 26 | Step back | `back` | Saved track | 4.07 |
| 27 | Step left | `left` | Saved track | 4.50 |
| 28 | Step right | `right` | Saved track | 3.70 |
| 30 | Turn to look | `open` | Saved track | 7.00 |
| 31 | Turn and align | `align` | Saved track | 7.00 |
| 32 | Sit down | `sit` | Saved track | 2.90 |
| 35 | Quick wrist chops | `chop-wrist` | Saved track | 5.87 |
| 36 | Jump | `jump` | Physics solver | 3.13 |
| 37 | Backflip | `backflip` | Physics solver | 3.25 |
| 38 | Front flip | `front-flip` | Physics solver | 3.25 |
| 39 | Side flip | `side-flip` | Physics solver | 3.27 |
| 40 | Spin jump | `spin-jump` | Physics solver | 3.13 |
| 41 | Backflip with a full twist | `full-twist` | Physics solver | 3.30 |
| 42 | Star jump | `star-jump` | Physics solver | 3.10 |
| 43 | Leap | `leap` | Physics solver | 3.10 |
| 44 | Shoved from behind | `shove` | Physics solver | 3.80 |
| 45 | Shoved from the side | `shove-side` | Physics solver | 2.85 |
| 46 | Shoved while running | `shove-run` | Physics solver | 2.83 |
| 47 | Walk, turn and stop | `walk-turn` | Physics solver | 6.32 |
| 48 | Run and stop | `run-stop` | Physics solver | 5.27 |
| 49 | Errand | `errand` | Physics solver | 9.42 |

Moves 36–41 take `--set` and `--seed`, 42 and 43 take `--seed` alone. `--move` solves a recipe of your own. See [Physics moves](PHYSICS.md).

44–49 find their own steps. Press on the body in the viewer, drag and let go to shove it. 44–48 take `--set` and `--seed`, 49 takes `--seed` alone. `--move` also solves a list of orders. See [Steps](STEPS.md).

## Turning and changing pace

Choose a direction in 08, 09 or 10. **Export JSON** saves the selected motion. **Copy prompt** includes its parameters so your agent can create a variation. The movement stays on the original menu number.

| ID | Speed in m/s | Default speed | Default time | Left or right preset |
| --- | --- | --- | --- | --- |
| `walk` | 0.85–1.48 | 1.18 | 4 s | ±72° · 5 s |
| `run` | 1.92–4.05 | 3.42 | 4 s | ±98° · 4.9 s |
| `sprint` | 4.10–6.20 | 5.48 | 5.4 s | ±47° · 4.4 s |

`--seconds` accepts 1.5–9. `--speed` sets the target pace. Sprint builds up to that speed. `--turn` uses degrees from the performer’s perspective. Positive turns right, negative turns left, up to 180° either way. Leave it out for a straight line. `--seed` repeats a variation, with 244 as the default. If a turn is too tight, allow more time or reduce the angle.

### Generate your own

```sh
python motion.py --example walk --speed 1.06 --seconds 5 --turn -72 --seed 8 --out local/walk-left.json
python motion.py --example run --speed 3.51 --seconds 4.9 --turn 98 --seed 582 --out local/run-right.bvh
python motion.py --example sprint --speed 5.8 --seconds 4.4 --turn -47 --seed 2511 --out local/sprint-left.json
```

Use the included [route](day1-route.json) for one continuous start, walk, run, bend, sprint and stop. Save a copy before editing it.

```sh
python motion.py --route docs/day1-route.json --out local/route.json
python motion.py --check local/route.json
```

Each `levels` pair sets a speed in m/s and how many seconds to hold it once reached. Acceleration and braking add time. Use 0 for a stop or 0.8–6.2 for motion. Each `turns` pair sets a fraction of **distance** and an absolute heading in degrees. In the example, the turn finishes after 51% of the distance. `lead` chooses the first foot. `sharpness` ranges from 0 to 1. Total time with speed changes must be 1.5–30 s.

Open the output JSON in the viewer. It contains 51 joint rotations, root travel and the `stride` settings. The viewer plays the exported motion. To change it, run the generator again. The generator uses fitted gait curves and network weights in `model/stride-v1.npz`. It needs no motion clips for inference. Existing `--scene` walk events still use their original step timing.

---

[Ajian Motion](../README.md)
