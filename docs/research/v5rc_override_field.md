# VEX V5RC 2026-27 "Override": field geometry (research report, 2026-12-10)

The numbers `examples/scripts/make_override_field.py` writes `examples/fields/v5rc_override.yaml` and `v5rc_override_skills.yaml` from, with their sources. The script cites them by the sections below.

Sources: the manual's Appendix A drawing sheets (each "ALL DIMENSIONS ARE IN INCHES [MILLIMETERS]", released 2026-04-27; identical in v0.1 through v2.2; v1.0 PDF https://download.vexrobot.cn/documents/v5rc-override-1.0.pdf pp. 106–118 = A5–A17; current v2.2 https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf pp. 133–145): A5 Pin, A6 Cup, A7 Goal, A8 Toggle, A9 Loader, A10 Field Element Locations, A12 Scoring Object Locations, A13 Portable perimeter, A14 Metal perimeter, A15 Toggle starting orientation, A16 AprilTag numbering. Glossary [GL] (v2.2 pp. 148–157), Field Overview [FO] (v2.2 pp. 22–24, https://manuals.vex.com/v5/override/v2.2/game/). Official field CAD [CAD]: https://content.vexrobotics.com/docs/2026-2027/override/files/v5rc-override-fieldcad.zip (one STEP, "276-9250-000 (2026-04-26).STEP", mm, starting configuration); every part instance was measured from it. Q&A: https://events.vex.com/V5RC/2026-2027/QA.

## Frame
Origin: the field centre (tile-seam intersection under the centre goal; also the CAD origin). +X toward the blue Alliance Station wall (right of every Appendix A plan), +Y toward the "0°" wall (top of the plans, opposite AUDIENCE VIEW). H = height above the tiles. Inches. The red Alliance Station is on the −X wall. This is the frame 1239E's code uses (and the VEX GPS/VR frame). Appendix A coordinates start at the bottom-left inside corner: subtract 70.20.

## 1. Perimeter
- Portable perimeter: "~140.40" Square Wall to Wall, Inside / 11.54" Wall Height / 2.00" Wall Thickness" [A13]; metal: "~140.5" … 11.5" … 1.27"" [A14]; location sheets use 140.41 [A10, A12]. CAD inner face at ±70.205, flat to 0.1 in from floor to top; nothing protrudes inward except the Loader brackets.
- 36 tiles; seams at X, Y = 0, ±23.55, ±47.09 (CAD pitch 23.546).
- Tolerances [T5]: field elements ±1.0" from nominal; scoring-object placement ±1"; scoring-object rotation unspecified.

## 2. Goals (9), all on seam intersections
| Goal | Centre (X, Y) | Colour |
|---|---|---|
| Centre ("Midfield") goal, tall | (0, 0) | black |
| Red alliance | (−47.09, −23.55), (−23.55, −47.09) | red (PMS 199c) |
| Blue alliance | (+47.09, +23.55), (+23.55, +47.09) | blue (PMS 299c) |
| Short neutral | (−47.09, +23.55), (−23.55, +47.09), (+47.09, −23.55), (+23.55, −47.09) | black (stands black with a yellow embossed pattern) |

[GL]: "Goals are octagonal … The center Goal is 8.7" (222.7mm) tall, neutral Goals in Quadrants are 5.8" (146.5mm) tall, and Alliance-specific Goals are 3.25" (82.5mm) tall."
[A7]: goal body 3.25 tall on a 0.39 base plate; base 5.61 across flats, centre-to-flat 2.81, corners R3.22; top 3.49 across; opening ⌀2.37. Short neutral adds a 2.52 stand (total 5.77); centre adds a 5.52 stand (total 8.77).
- Plan outline of all 9 base plates and both stands: a 5.61 in square with its corners trimmed by a circle of radius 3.22 about the centre: four flats 3.16 long (along X and Y) plus four corner arcs; 6.45 across the corners (CAD: flats ±2.808, arcs R3.225).
- Height profile (CAD). Alliance goal: base plate H 0–0.40 (base outline); octagonal frustum from 5.17 across flats / 5.88 across corners at H 0.40 to 3.49–3.53 across flats / 4.06 across corners at H ≈3.0–3.25. Linear: half-flat ≈ 2.586 − 0.317·(H − 0.40); half-corner ≈ 2.939 − 0.349·(H − 0.40). AprilTag plates inset, flush.
- Short neutral: stand H 0–2.52 (base outline), plate to 2.92, frustum 2.92–5.77 (same formulas with H − 2.52). Centre: stand 0–5.52, plate to 5.92, frustum 5.92–8.77.
- Top: ⌀3.19 counterbore ~0.25 deep, conical seat to the ⌀2.37 throat, ⌀1.40 bore through; hollow.
- Scored objects: a Pin in a goal spans goal top −3.17 to goal top +3.33; its ⌀3.16 flange spans goal top −0.27 to +0.48. A Cup over that Pin rests on the flange, bottom ≈ goal top + 0.19. Each further Pin + Cup pair adds ≈6.72.
- At the start: Pin on each short neutral goal spans H 2.60–9.09; on the centre goal 5.60–12.09. Alliance goals start empty; a Pin placed on one spans ≈0.08–6.58.

## 3. Loaders (4)
- Two beside each Alliance Station: red on the −X wall, blue on the +X wall; centreline Y = ±58.76; reach 3.74 out from the wall face; footprint centre ≈ (±68.33, ±58.76) [A10].
- [A9]: plan a trapezoidal tube with a ⌀3.39 round opening, 3.74 deep; lowered: overall 14.37 tall (lower dimension 3.25); raised: overall 22.97 (lower 11.85); base width 4.02.
- CAD: black channel bracket bolted through the wall, 0–1.30 out from the wall face, 4.66 wide, H 0.16–12.56. The body (clear tube, red/blue cap with handle, bottom piece) slides vertically in it.
- Lowered outline (CAD): tube at H ≈3.4–14.7: a trapezoid 4.24 wide at 0.64 from the wall, narrowing to 2.69 wide at 3.74 from the wall. H 0.3–3.4: only the bottom piece, at most 2.5 from the wall (4.2 narrowing to 3.5 wide): the open bottom where robots take Match Loads. Handle above and behind the wall. Raised: body above ≈11.85, only the bracket below.
- Starting state: lowered (CAD, renders, Q&A 3205 "fully lowered position"; the manual doesn't say). Drive teams may raise/lower them in driver control only.

## 4. Toggles (4)
- Triangular bars on top of each wall's centre: (0, ±70.2), (±70.2, 0). 25.8–26.0 long, faces ≈2.05; CAD body H 12.11–14.30 entirely above the wall top and within its thickness; end brackets H 10.67–14.35, inner face 0.10 inside the wall face. Invisible to any sensor below ≈10.6 in, and outside the field's inside face.
- **They don't hide the GPS code strip** (added 2026-12-24). [A8] (v2.2 p. 136) draws the strip on the wall's inside face with a Toggle over it. Scaled from the sheet's 25.99 and 13.20 in dimensions (±0.04): two rows of blocks, H 9.16–11.40, their middle line at 10.28. The bar is above all of it. Each end bracket, 2.0 wide, covers the top row down to 10.65 and leaves the bottom row whole, with 21.9 in clear between the two. A strip is required in Autonomous Coding Skills [RSC4]. VEX recommends mounting the sensor "high enough off of the ground to be in line with the Field Code" (https://kb.vex.com/hc/en-us/articles/360061932711), so its line of sight passes under the brackets and over every Goal (8.77 at most). Loaders (to 14.7) and the Pin in the centre goal (to 12.09) do stand in the way. No sheet draws the strip on a metal perimeter.

## 5. Cups (56)
- [GL] "approximately 3.15" (80mm) in diameter and 6.5" (164.5mm) tall. Each Cup consists of two halves: one transparent and one opaque."
- [A6]: ⌀3.16 at both ends, ⌀2.32 at the mid-height joint, 6.48 tall: a symmetric hourglass. CAD height 6.50.
- CAD profile (radius vs height from either end): 1.579 at the end; curved flared lip from r 1.42 at 0.37 in to 1.579 at the end; straight taper from r 1.42 (0.37 in) to 1.16 at mid-height (3.24). Wall ≈0.06–0.09 (CAD). Opaque half dark grey (PMS 425c), other half clear.
- Stacking: Cups nest with Pins, not each other: a Pin end sits 3.14 below the Cup rim, its flange seated in the Cup's lip.

## 6. Pins (63)
- [GL] "approximately 1.6" (40mm) in diameter and 6.5" (165mm) tall. Each Pin consists of two Pin Halves … red/yellow, blue/yellow, red/blue, or yellow/yellow."
- [A5] and CAD: a symmetric double cone (bobbin), z from the bottom: 0–0.64 ⌀1.40; 0.64–2.87 cone ⌀1.40→2.35; 2.87–3.63 flange, max ⌀3.16 at 3.20–3.30 (three flats 1.443 from the axis); 3.63–5.86 cone ⌀2.35→1.40; 5.86–6.50 ⌀1.40. Body ≈10% narrower across its flats. Height 6.50.
- Lying Pin (CAD): horizontal, H 0–2.94.

## 7. Starting setup (head-to-head)
Counts [FO]: 56 Cups (20 Match Loads, 24 gray side up, 12 clear side up); 63 Pins.
| What | Where (X, Y) | H |
|---|---|---|
| 8 wall stacks: three grey-up Cups touching in a row along the wall, a yellow/yellow Pin in the middle Cup | middle Cup at (±23.55, ±68.63) on the ±Y walls and (±68.63, ±23.55) on the ±X walls; outer Cups ±3.16 along the wall; centres 1.58 from the wall | Cups 0–6.50; Pin 3.36–9.86 |
| A yellow/yellow Pin in each of the 5 neutral goals | the neutral goals | short 2.60–9.09; centre 5.60–12.09 |
| Clear-up Cup with a yellow/yellow Pin on top (×4) | (+23.55, +23.55), (−23.55, −23.55), (+47.09, +47.09), (−47.09, −47.09) | Cup 0–6.50; Pin 3.36–9.86 |
| Clear-up Cup with a red/blue Pin (×4, corners of the Midfield diamond) | (0, +23.55) and (+23.55, 0) blue half up; (0, −23.55) and (−23.55, 0) red half up (FO-2's description) | same |
| Clusters (×4): clear-up Cup with 4 Pins lying along ±X and ±Y around it, yellow halves inward | (−47.09, +47.09), (−23.55, +23.55), (+23.55, −23.55), (+47.09, −47.09) | Cup 0–6.50; lying Pins H 0–2.94, reaching from 1.33 to 7.90 in from the cluster centre, 3.16 wide at the flange (4.58 in out) |
| Alliance goals | empty | — |
Match Loads and Preloads start outside the field. Skills: all goals start empty (no Placed Pins). Nothing else on the floor (only flat tape lines).

## Mapping onto 1239E's model (their frame is this one)
- Grid 23.55 / 47.09, not 23.5 / 47.5. Goal footprints: the 5.61 octagon (6.45 across corners), not 5 × 5 squares; alliance goals taper above 0.40. The centre goal's "⌀3.187 pole" is really its ⌀3.19 opening; what sticks up above a goal is its Pin.
- The 12 interior objects are all clear-up Cups: 8 with a standing Pin (top 9.86), 4 clusters with lying Pins.
- Wall stacks: 9.47 × 3.16 at the Cup rims; at mid-height the Cups are ⌀2.32 with 0.84 in gaps between them.
- Loaders at (±68.33, ±58.76) match; outline a trapezoid 4.24 → 2.69 wide plus the 4.66 × 1.30 bracket.
- Field size 140.41 (portable) or 140.50 (metal).

## Unsure / not found
Cup wall thickness and all nesting heights come from the CAD (moulded parts may differ ≈0.1 in). The Loader's starting position (lowered assumed). Whether lying Pins lie flat or tilt. The VEX Forum couldn't be read (403).
