# Autonomous routes and Visualizer files

Every `@Autonomous` OpMode in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/Auto/` has a matching
Pedro Pathing Visualizer project file here, named `<OpMode>.pp.json`. Open one at
<https://visualizer.pedropathing.com> with File > Import (the visualizer accepts
`.pp.json`, `.pp`, and `.json`).

The files are generated, not hand-drawn: run

```sh
python3 scripts/generate-visualizer-autos.py         # rewrite doc/autos/*.pp.json
python3 scripts/generate-visualizer-autos.py --check # fail if committed files are stale
```

The generator parses the starting pose and `setRoute()` steps from the Java, mirrors blue
poses exactly as `Poses.mirror` does, and expands each step with the same paths and headings
as the matching state class. Known approximations: a shoot window is a 2.0 s `Shoot` wait
(its real length depends on wheel spin-up), feed phases are not visualizable and appear only
in leg names/colors, and flower approach legs that carry a 0.3 s timeout in code are drawn
as the full path the code builds. Leg colors: amber = drive to a shot, green = intake/blind
leg, slate = transit, blue = park. Shoot-pose headings in the channel routes are chosen for
the drive (the turret aims regardless). The Visualizer robot uses the measured footprint
(15.33 in along the heading × 17.40 in wide, chopper up; see `../robot-dimensions.md`) as a
centred rectangle, which approximates the real front/rear asymmetry (16.4 cm rear / 22.55 cm
front) and the longer chopper-down extents. Two poses are into-wall targets in code — the
garden pickup (a SETTLED leg that ends on corner contact) and the X=6.5 sweep end — so the
modelled robot's edge passes the wall there by design.

## Routes

Poses are authored red-relative; blue is the same route rotated 180°. Channels are 23.5 in
lanes along X (channel 1/2/3 shoot poses at X=12/34/58.75, Y=122). "Scoring park" / "audience
park" is the end pose (`scoringPark` / `audiencePark`).

| Route class | Start | Steps after preload shot | End |
| --- | --- | --- | --- |
| `Channel2Auto` | `startChannel2` | audience flower (direct), shoot ch2, garden, shoot ch2 | audience park |
| `Channel2ScoringParkAuto` | `startChannel2` | audience flower, shoot ch2, garden, shoot ch2 | scoring park |
| `Channel1Auto` | `startChannel1` (X=30.2244094, channel 2 start Y/heading) | audience flower, shoot ch1 (audience-facing), via audience flower leave, garden, via audience flower leave, shoot ch1 | scoring park (arrival heading kept) |
| `Channel2ScoringFlowerAuto` | `startChannel2` | via audience flower leave + red-scoring transit point, scoring flower (+shoot), red-scoring transit point, garden, shoot ch2 | audience park |
| `Channel2GardenFirstAuto` | `startChannel2` | garden, shoot ch2, audience flower, shoot ch2 | audience park |
| `Channel2BlindScoringAuto` | `startChannel2` | blind intake toward scoring down ch2, shoot, garden, shoot ch2 | audience park |
| `Channel2BlindReturnAuto` | `startChannel2` | audience flower, shoot ch2, garden, shoot ch2, blind intake toward audience down ch2, shoot | audience park |
| `Channel3Auto` | `startChannel3` | audience flower, shoot ch3 (via red lane), red-scoring transit point, garden, via audience flower leave, shoot ch3 | audience park |
| `Channel3ScoringParkAuto` | `startChannel3` | audience flower, shoot ch3, red-scoring transit point, garden, via audience flower leave, shoot ch3 | scoring park |
| `Channel3BlindAuto` | `startChannel3` | blind intake toward scoring down ch3 (under the HIVEs), shoot | audience park |
| `Channel3BlindGardenAuto` | `startChannel3` | blind toward scoring, shoot, red-scoring transit point, garden, via audience flower leave, shoot ch3 | audience park |
| `Channel3FlowerBlindAuto` | `startChannel3` | audience flower, audience leave, blind toward scoring down ch3, shoot | audience park |
| `SoloScoringAuto` | `startScoringIntakeBack` | leave scoring, scoring flower (+shoot), red-scoring transit point, audience flower, shoot | audience park (direct) |
| `SoloThreeTipBlindAuto` | `startSolo` | audience flower, centre-line wall sweep blind intake, scoring shot, scoring flower | scoring park |
| `SoloGardenAuto` | `startSolo` | garden shot+collect, audience flower, scoring shot, scoring flower | scoring park |
| `SoloAuto` (existing) | `startSolo` | audience flower, scoring shot, scoring flower | scoring park |
| `AudienceSideAuto` / `ScoringSideAuto` (existing) | audience/scoring start | — | audience/scoring park |
| `ScoringSidePlusFlowerAuto` (existing) | `startScoringIntakeBack` | scoring flower | scoring park |

Per-alliance files use the concrete OpMode names, e.g. `RedChannel3BlindAuto.pp.json` and
`BlueChannel3BlindAuto.pp.json`.
