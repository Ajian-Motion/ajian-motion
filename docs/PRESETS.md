[English](PRESETS.md) · [简体中文](PRESETS.zh-CN.md) · [日本語](PRESETS.ja.md)

# Full-body motion · 500 ready-to-use animations

Try a sprint up the stairs, a sharp turn or a vault. Change the inputs and generate a new take from the same controller.

Open index.html from source or Start.html in the Full Kit. The viewer features 48 examples. Click **500 Presets** and select Motions/JSON once per session. Browse the files directly in **Motions/index.html**.

The library contains 500 distinct body tracks with matching JSON and BVH files. The 30 featured full-body examples are part of that set. Try 36 for stairs, 37 for a sprint turn, 38 for a vault and 65 for continuous parkour. JSON includes available prop paths. BVH contains skeletal motion in centimetres.

## 1,000-star collection

Thank you for 1,000 GitHub stars! This collection features 500 animations, with 311 new selections and 189 from the previous release. Eleven earlier variations remain available by their original CLI IDs. The NPC life filter includes 180 actions for shops, homes, gardens, workshops and performances. Watch someone wrap a gift, turn a page or scatter grain for pigeons.

### Quick picks

- Fold tissue, close the gift box and fasten its ribbon · `shop/WrapGift`
- Scatter grain for pigeons in the square · `town/FeedPigeons`
- Turn a page in a hardback · `daily/TurnPage`
- Pin a shirt to the line and smooth the hem · `house/HangShirt`
- Twist a high apple free and lower it into a basket · `garden/AppleReach`
- Crimp a row of rings onto a stack of notebook pages · `market/BindNotebook`
- Draw the curtains and look outside · `home/Curtains`
- Accelerate into a left-hand dribbling turn · `basketball/LeftCorner`
- Accelerate, coast, brake and pedal again · `ride/Journey`
- Start swimming, dive, surface and stop · `aquatic/Voyage`
- Swing both arms up into a vertical jump · `jump/ReachJump`

Some presets have fixed timing. Check `--show` first. If `params` is empty, run `--preset` without `--set`. For an adjustable example, open `ride/SeatedPedal` and edit the cadence with `--set rpm=76`.

```sh
python motion.py --find npc
python motion.py --show shop/WrapGift
python motion.py --preset shop/WrapGift --set tempo=1.12 --out local/gift.json
python motion.py --preset daily/TurnPage --out local/page.bvh
python motion.py --show ride/SeatedPedal
python motion.py --preset ride/SeatedPedal --set rpm=76 --out local/ride-76.json
```

The portable generator includes the inference weights for the published settings. It runs without the finished motion files or a training corpus. Ajian AC02 has separate character terms.

## Prompt for Codex

```text
Set up Ajian Motion 6.5 from the main branch of https://github.com/Ajian-Motion/ajian-motion or use my local 6.5 folder. Read AGENTS.md and the bundled Skill. Use an isolated environment and requirements.txt. Run python motion.py --show stairFlow/ArmDownFree, then generate a stair descent with a fresh seed using --preset. Save JSON and BVH to new local files, check the JSON and show me how to load it in index.html or Start.html. I handle any character license myself.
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

Use --show for a preset. Some capabilities are generation-only. Use --describe suitcase, bucket, crate or pickup to inspect their inputs and --generate to create a new take. They have no example in the 500-motion library. For lifting, weight is a fraction of body mass, fill is a fraction from 0 to 1, and side is 1 for right or -1 for left. Load is supplied by the caller. Stance predictions are combined with reach and balance rules. Check contacts on your own rig.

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
