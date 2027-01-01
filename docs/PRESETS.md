[English](PRESETS.md) · [简体中文](PRESETS.zh-CN.md) · [日本語](PRESETS.ja.md)

# Full-body motion · 200 ready-to-use animations

Try a sprint up the stairs, a sharp turn or a vault. Change the inputs and generate a new take from the same controller.

From source, run `python dev.py` and open the printed URL. For an offline build, run `python build_viewer.py` and open `dist/index.html`. In the Full Kit, open Start.html. The viewer features 48 examples. Click **200 Presets** and select Motions/JSON once per session. Browse the files directly in **Motions/index.html**.

The library contains 200 distinct body tracks with matching JSON and BVH files. The 30 new featured entries are part of that set. Try 36 for stairs, 37 for a sprint turn, 38 for a vault and 65 for continuous parkour. JSON includes available prop paths. BVH contains skeletal motion in centimetres.

## Prompt for Codex

```text
Set up Ajian Motion 6.5 from the main branch of https://github.com/Ajian-Motion/ajian-motion or use my local 6.5 folder. Read AGENTS.md and the bundled Skill. Use an isolated environment and requirements.txt. Run python motion.py --show stairFlow/ArmDownFree, then generate a stair descent with a fresh seed using --preset. Save JSON and BVH to new local files, check the JSON and show me how to load it in the local viewer (python dev.py) or Start.html. I handle any character license myself.
```

Use Python 3.10 or 3.11 and install requirements.txt next to motion.py. New controllers run offline after setup. The older key-pose path also uses Node. Use Open motion in the viewer for a new JSON file.

```sh
python motion.py --find stair
python motion.py --show stairFlow/ArmDownFree
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.json
python motion.py --preset stairFlow/ArmDownFree --set seed=731 --out local/descent.bvh
python motion.py --check local/descent.json
python motion.py --example vault-dash --out local/vault.json
python motion.py --example push-door --out local/door.json
```

Use --show for a preset. Some capabilities are generation-only. Use --describe suitcase, bucket, crate or pickup to inspect their inputs and --generate to create a new take. They have no example in the 200-motion library. For lifting, weight is a fraction of body mass, fill is a fraction from 0 to 1, and side is 1 for right or -1 for left. Load is supplied by the caller. Stance predictions are combined with reach and balance rules. Check contacts on your own rig.

## Preset guide

| # | English | --example | --preset |
| ---: | --- | --- | --- |
| 36 | Stairs · Stop and run | `stairs-flow` | `stairFlow/ArmFlowFree` |
| 37 | Sprint and reverse | `sprint-return` | `reverse/ApprovedReverse` |
| 38 | Vault and run | `vault-dash` | `flight/RailDash` |
| 39 | Push through a door | `push-door` | `threshold/PressGate14` |
| 40 | Standing weight shift | `relaxed-shift` | `move/shift` |
| 41 | Quick descent | `stairs-down` | `stairFlow/ArmDownFree` |
| 42 | Climb a ladder | `ladder-walk` | `climb/LadderWalk` |
| 43 | Pick up on the move | `fruit-pass` | `along/FruitGo14` |
| 44 | Uneven steps | `uneven-steps` | `terrain/SoftMixedSteps` |
| 45 | Rise and walk | `sit-walk` | `seating/SteadyLearn14` |
| 46 | Rolling terrain | `rolling-trail` | `terrain/SoftTrail` |
| 47 | Running jump | `spring-jump` | `jump/Spring` |
| 48 | Wipe a tray | `wipe-tray` | `laborFlow/RelayTray17` |
| 49 | Drawer to bowl | `drawer-reach` | `threshold/DrawSupport14` |
| 50 | Yield and rejoin | `give-way` | `passby/YieldRight14` |
| 51 | Change walking pace | `walk-pace` | `move/variable` |
| 52 | Turn in place | `about-face` | `move/p180` |
| 53 | Recover balance | `balance-step` | `regain/CatchFromRush14` |
| 54 | Duck while walking | `duck-walk` | `balance/DuckWalk` |
| 55 | Peek from cover | `look-back-in` | `cover/SideWait` |
| 56 | Clear a gap | `jump-gap` | `cross/Creek` |
| 57 | Take a high seat | `high-seat` | `stool/Bar` |
| 58 | Sweep | `sweep` | `yard/Broom` |
| 59 | Rake and shift | `rake` | `yard/GardenMove` |
| 60 | Roll dough | `rolling-pin` | `bench/Roll` |
| 61 | Stir a pot | `stir` | `hands/Pot` |
| 62 | Use a hand pump | `hand-pump` | `bench/Pedal` |
| 63 | Cross a slope | `bank-walk` | `terrain/SoftBankWalk` |
| 64 | Reach at a counter | `table-pass` | `stridePick/Took14` |
| 65 | Vault and take the stairs | `parkour-steps` | `chain/ChainTerrace` |
