# Field photo notes (FIRST field photo albums, 2023–2026)

These notes exist so that FIRST's field photos never need to be downloaded again just to recall
what was in them. The photos themselves are not kept (about 2 GB).

- **Numbers:** measured albedos, with the photo, the pixel region and the tag that referenced each
  one, are in [`frcsim/field_colors.yaml`](../frcsim/field_colors.yaml) (regions) and
  [`frcsim/field_colors.results.yaml`](../frcsim/field_colors.results.yaml) (results).
- **Re-measuring:** `python -m frcsim.photocal measure <root> --sheet crops.jpg` re-measures
  everything and writes a contact sheet of every region for a visual audit.
- **Choosing new regions:** `python -m frcsim.photocal grid <photo> out.jpg` draws a 5% grid and the
  detected tags.

Measured 2026-12-22.

## Sources

| Year | Archive (firstfrc.blob.core.windows.net) | Files | Size | Camera |
|---|---|---|---|---|
| 2023 | `frc2023/FieldAssets/WPIPlayingFieldImages.zip` | 57 | 292 MB | Olympus `PC06xxxx.JPG` (build day 2022-12-06), plus driver-station panoramas |
| 2024 | `frc2024/FieldAssets/2024CRESCENDO-PlayingFieldImages.zip` | 54 | 305 MB | Panasonic `P109xxxx.jpg`; dark venue with colored stage lights |
| 2025 | `frc2025/FieldAssets/2025PlayingFieldImages.zip` | 66 | 62 MB | Samsung phone `20241112_hhmmss.jpg`; bright, even lighting |
| 2026 | `frc2026/FieldAssets/2026-field-images.zip` | 119 | 1.32 GB | mixed; descriptive names (`blue-hub.jpg` …) |

## What each album shows

### 2023 (Charged Up), SNHU gym

- **Overviews:**
  - `HeadReferee`, `FarSideReferee`, `DoubleSubstation`, `SingleSubstation` and `ScoringTableRef` are wide panoramas.
  - `PlayerStation1-3*` are views through the driver-station glass.
  - `PC060063`–`PC060070` and `PC060083` are from the alliance walls; `PC060083` is a head-on view of the red grid with tags 1–4.
- **Grids** (`GE23000_Red/BlueGoal`): diamond-plate aluminum back wall and polycarbonate.
  - Cone-node ramps are painted alliance color: blue in `PC060004`, `006`, `007` and `016` (tag 8 is large in `006`); red in `PC060031`–`034` and `083`.
  - The hybrid row between ramps is black HDPE.
  - The cube shelves (`PC060011`, `013`) are blue with a black floor.
- **Substations:** `PC060014`, `016`–`021`. Polycarbonate shelf with a black pad (`PC060017`, `018`, `021`).
- **Charge station:** `PC060031`–`048`. Aluminum and white flaps, red/blue LED ring, "CHARGED UP" vinyl, edged by the alliance tape rectangle. `PC060025` and `042`–`046` show a blue-bumpered charging pad prop, not a field element.
- **Game pieces:** cones `PC060050`–`058` (yellow) and cubes `PC060049`, `052`–`054`, `060` (purple inflatable).
- **Tape:** blue, red and white gaffer (`PC060016`, `054`).
- **Lighting:** a gym (white walls, black drape). The tags give g ≈ 0.78–0.90, below 1: this camera's processing lifts the blacks.

### 2024 (Crescendo), dark warehouse venue

- **Speaker** (inside the alliance-wall assembly `GE24300_BriweldField*`, tags 3/4 and 7/8):
  - red or blue printed hood (`GE24333_*`, plus `GE24328*Vinyl` sides);
  - black HDPE face around the tags;
  - subwoofer base with red/blue sides and a gray printed "volume" top.
  - Photos: `P1090235`, `377`, `382`, `393`–`416`.
- **Amp** (`GE24100`, tags 5/6): black face, red/blue HDPE (`GE24114`/`GE24115`, named in the drawing), and polycarbonate. Photos: `P1090240` (tags 1/2 are the source, behind it) and `P1090279` (red face, close up).
- **Source** (`GE24000`, tags 1/2 and 9/10): aluminum and polycarbonate with black HDPE. Photos: `P1090216`–`225` and `262`–`270`.
- **Stage** (`GE24200`, tags 11–16): aluminum truss, with chain, polycarbonate and an alliance-colored HDPE base (`GE24207_Red/Blue`). Photos: `P1090246`, `253`, `273`, `276`, `331`–`348` and `439`–`443`.
- **Game piece:** notes (orange foam rings) in `P1090262`, `283`, `288`, `309`, `331`–`363` and `423`.
- **Wide views:** `P1090429`–`443`.
- **Lighting:** colored stage washes (red and blue) and deep shadows.
  - Tag-derived g varies from 1.07 to 2.09 between tags in the same frame.
  - Several tags sit behind polycarbonate, whose glare lifts the black.
  - **2024 photo albedos are unreliable.** They were used only for hue, never for level.

### 2025 (Reefscape), bright venue

- **Barge and cages** (`GE25200`, tags 4/5/14/15): cages are steel powder-coated RAL 3020 (red) / 5017 (blue) per drawings GE25201/2. Photos: `164652`–`164758` (red close-ups, blue in `164746`/`758`).
- **Reef** (`GE25300`, tags 6–11 and 17–22): purple powder-coated branch pipes (GE25301), black HDPE base with tags, and a blue/red HDPE floor plate (GE25307/8). Photos: `164816`–`164958`.
- **Game pieces:** algae (teal playground ball) in `165140`–`165243`; coral (white PVC tube) in `164917`–`165517`.
- **Coral station / processor:** `165344`–`165542`.
- **Wide views:** `182203`–`184400`.

### 2026 (Rebuilt)

File names say what each photo shows: `{red,blue}-{hub,tower,trench,bump,outpost,depot,alliance-wall,ds*}*.jpg`, plus `fuel-*`, `starting-fuel*` and `full-field-high4`.

- Bumps, trench arms, tower uprights and hub base are painted steel/aluminum, gloss blue or red. The CAD marks these with FF0000/0000FF; the drawings say steel/aluminum.
- The bump side panels are dark navy.
- Hub and tower faces are black HDPE with tags. The hub top is white HDPE, lit red/blue by LEDs.
- Outposts are aluminum and polycarbonate with diamond plate.
- **Game piece:** fuel, yellow foam balls (`fuel-*`).
- A bumpered KitBot appears in `blue-bump-with-KitBot2`, `blue-trench-with-KitBot*` and `blue-tower-side-with-KitBot`; useful later for robot colors.

## Method (`frcsim/photocal.py`)

1. **Reference.** Each AprilTag has a white margin (paper, taken as 0.8) and a black border (ink, 0.04).
   - The tag is rectified with its four corners.
   - Medians are taken of the margin ring and of the black ring (cell edges skipped).
2. **Tone curve.** The camera's curve is modelled as a power g on linear light: g = ln(0.8/0.04) / ln(Lw/Lb).
3. **Albedo.** For a region, albedo = 0.8 · (L/Lw)^g per channel, which also white-balances on the paper. The result is reported as the median, with the IQR as spread.
4. **Tag choice.** The biggest detected tag is used unless the measurement names one.
5. **Caveat.** This is only valid when the region and the tag see similar light: same plane orientation, same fixture. Floors measured against wall-mounted tags failed in 2024 and 2025; see below.

## Results and the choices made from them

| Element | Measured albedo (lin RGB) | Used |
|---|---|---|
| 2023 grid ramp, red (×2) | (0.92, 0.19, 0.12), (0.89, 0.19, 0.14) | default `alliance_red` (0.85, 0.18, 0.12) |
| 2023 grid ramp, blue (×2) | (0.14, 0.30, 0.73), (0.27, 0.34, 0.64) | default `alliance_blue` (0.20, 0.32, 0.68) |
| 2023 cone | (0.92, 0.66, 0.004) | `cone_yellow` (0.85, 0.61, 0.004) |
| 2023 cube | (0.45, 0.35, 0.78) | `cube_purple` |
| 2023 carpet (check) | (0.24, 0.23, 0.17) | carpet.py unchanged |
| 2024 speaker hood red | (1.0, 0.013, 0.011), clipped, g = 1.78 | hue only |
| 2024 subwoofer red | (1.0, 0.15, 0.15), clipped | hue only |
| 2024 speaker face black | 0.27: glare, g unreliable | `hdpe_black` |
| 2024 amp face black | 0.044 | `hdpe_black` |
| 2025 cage red | (0.79, 0.005, 0.025) | `cage_red` |
| 2025 cage blue | not measured: no tag-referenced view | RAL 5017 → (0.0, 0.10, 0.26) |
| 2025 reef purple (×2) | (0.38, 0.13, 0.29), (0.41, 0.13, 0.36) | `reef_purple` (0.39, 0.13, 0.32) |
| 2025 reef base black | 0.028 | `hdpe_black` 0.04 |
| 2025 algae | (0.10, 0.53, 0.49) | `algae_teal` |
| 2025 coral | 1.0, clipped | `coral_white` 0.75, assumed |
| 2025 carpet (check) | 0.9–1.0: tag 5 hangs in shadow; invalid | — |
| 2026 tower red | (0.50, 0.006, 0.017), IQR to 0.92 (gloss) | 2026 `alliance_red` |
| 2026 tower blue / trench blue | (0.0, 0.075, 0.50) / (0.0, 0.11, 0.76) | 2026 `alliance_blue` (0.0, 0.09, 0.63) |
| 2026 bump ramp blue | (0.0, 0.28, 1.0), clipped | — |
| 2026 bump side navy | (0.018, 0.027, 0.072) | `alliance_navy` (no CAD rule yet) |
| 2026 tower / hub panel black | 0.02 / 0.04 | `hdpe_black` 0.04 |
| 2026 carpet (check) | (0.18, 0.15, 0.12) | carpet.py unchanged |

Black HDPE disagrees with the earlier pass (0.057–0.071 around the 2025 reef tags). 0.04 sits between the two.

Game pieces measured without a tag:

- **2024 note:** `P1090357`, referenced to the white tape under it, gives (0.97, 0.11, 0.02). Used as `note_orange` (0.85, 0.10, 0.02).
- **2026 fuel:** `fuel-single`, referenced to the carpet (2026_carpet), gives (1.0, 0.54, 0.0), red clipped. Used as `fuel_yellow` (0.85, 0.48, 0.0), ±30%.

Not measured: the 2026 hub top (white HDPE washed by LEDs).

## CAD findings (why the renders looked gray)

- **Drawing classes:** 2023's alliance-colored grid HDPE (GE23021/22 BLU/RED, CAD 0000FF/C00000) was drawing class `hdpe`, which rendered black. Likewise, 2026's painted steel and aluminum (CAD FF0000/0000FF) rendered as bare metal.
  - Fixed by rule `alliance_cad_color`: a drawn, non-clear body in an alliance CAD color gets that alliance's class.
- **2024 has no color at all:** one material (`Color_C0C0C0`), and `displayColor` is E0E0E0 on every gprim.
  - Colors come only from the drawings (GE24114/5 red/blue HDPE) and from part names (`GE24333_Red/Blue` hood, `GE24207_Red/Blue` stage, `GE24328*Vinyl*Red/Blue`).
  - Rules are in `field_colors.yaml`.
  - The subwoofer's red sides aren't separable by name yet.
- **2025:** cages are `GE25231Red/Blue` (`cage_*`); reef pipes are GE25301 (`reef_purple`).
- **Perimeter (all years):** FIRST's standard parts aren't in the game drawings, and their CAD colors (FFFFFF / C0C0C0 / E6E6E6) mapped them to opaque white.
  - Clear in every photo: border panels FE-00008 (0.91 × 0.48 m), FE-00009 (1.25 × 0.48 m), FE-00010, FE-00044 (in FE-00047), all 6 mm sheet, and the alliance-wall upper panel FE-00012 (2026 calls it DriverStationAcrylic).
  - 2026's FE-00055/56 are 10 mm and partly dark gray (666666); left on their CAD colors.
  - The 2023–2025 CAD includes a white `ScoringTable`; `ScoringTableRef` shows a black skirt with banners.
  - 2026 has the same block as `BLOCKCADSCORINGTABLE`.
- **Game pieces in the CAD** carry no color of their own and need a name rule, otherwise they render as their CAD color:
  - 2024 note: GE24500 (staged on the floor) and GE24501 (three stacked on each amp), both C0C0C0 → `note_orange`.
  - 2025 algae: GE25501 (3FFF75 green) → `algae_teal`.
  - 2026 fuel: GE26900Fuel (FACB43) → `fuel_yellow`.
  - 2025 coral: GE25500 (FFFFFF) is already white.
  - 2022 cargo: GE22497 (FF463F) → `cargo_red` and GE22498 (3F6AFF) → `cargo_blue`, at their match-start places. Colors from the ball photo in the 2022 game manual (Figure 5-31).
- **Why renders looked gray (Dec 2026), two causes, both fixed:**
  - Polycarbonate as a preview surface with opacity 0.25 rendered as a quarter-opaque white veil, both in Isaac and in Blender 5.1 (whose importer turns it into transmission 0.75).
  - The raw 16-bit PNG clipped at 1.0, which the sensor model maps to ~60 % output. The 2023 blue ramp left Isaac as (216, 253, 255) and came out pale gray-cyan.
  - 2023 front view, mean HSV saturation: 28 before, 44 after; the photo `PC060083` is 40.
- **`displayColor`:** in 2023 and 2025 it mostly repeats the material colors; the renderers don't read it.
- **Tag-to-assembly map**, from the alignment, used to find elements:
  - 2023: grids 1–3 / 6–8, substations 4 / 5.
  - 2024: source 1, 2, 9, 10; speaker (in the wall assembly) 3, 4, 7, 8; amp 5 / 6; stage 11–16.
  - 2025: reef 6–11 / 17–22; barge 4, 5, 14, 15.
  - 2026: hub 2–5, 8–11 / 18–21, 24–27; trench 1, 6, 7, 12 / 17, 22, 23, 28; outpost 13, 14 / 29, 30; tower 15, 16 / 31, 32.

## Robot POV video (qualitative), viewed 2026-12-22

Source: YouTube playlist "FRC POV Cam" by 9062_Aris (`PLGNaeelmKUqCPk16FA4mj6AfAMr2oBiB1`). Watched in the browser; nothing was downloaded.

- Team 5406 at Rah Cha Cha Ruckus 2023 (`f3hYB6uR1O8`, frames at 1:10, 2:10 and 3:10), off-season Charged Up.
- Team 9062 at 2025 Southwest International QM 19 (`bSsBGSM9te8`, frames at 0:20, 1:00, 1:40 and 2:15), Reefscape.

Both are GoPro-type action cameras mounted inside the robot, not vision cameras. Treat what they show as what a badly placed camera sees, not as the typical vision view.

- **Self-occlusion dominates:** the robot's own intake rollers, polycarbonate shield, net, game piece in the gripper and side plates fill 40–70% of the frame.
- **Polycarbonate in front of the lens:** visible haze, scratches and reflections, which lower contrast across the whole frame.
- **Venues are bright and busy:** a gym or arena with light walls, banners, rows of ceiling lights and people in bright team shirts just outside the field. The drivers stand behind the alliance-wall glass, and bleachers are full.
  - Our renders put a dark gray box behind the field. The gap is largest here.
- **Carpet color varies by venue:** purple at the 2023 off-season event, blue-gray at the 2025 regional.
- **Game pieces accumulate:** by the end of the 2023 match the grid holds cones and cubes; 2025 algae and coral sit on the reef and on the field.
- **Field colors agree with the photo measurements:**
  - 2023 grid ramps are salmon-red, matching (0.85, 0.18, 0.12).
  - 2025 reef pipes are pink-purple; algae is teal.
- **Motion blur is heavy** during turns (GoPro auto-exposure under gym lighting).
