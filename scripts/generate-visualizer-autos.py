#!/usr/bin/env python3
"""Generate Pedro Pathing Visualizer project files (.pp.json) for every @Autonomous auto.

The files in doc/autos/ must match the Java routes, so nothing here is hand-authored per auto:
starting poses and route step order are parsed out of the Java sources (Poses.java and each
abstract auto's setRoute()), blue poses are mirrored exactly as Poses.mirror does (141 - x,
141 - y, heading + 180), and each AutoStates step is expanded into drive legs using the same
paths/headings as the matching state in OpModes/Auto/States/. Waits that are not drives
(shoot windows, chopper settles, named route waits) become waitBefore/waitAfter segments; a
shoot window is approximated as a 2.0 s wait named "Shoot" because its real duration depends
on wheel spin-up. Feed phases (TO_INTAKE/AT_INTAKE/...) have no visualizer equivalent and are
not represented beyond leg names.

Run from the repo root:  python3 scripts/generate-visualizer-autos.py [--check]
--check exits non-zero if a committed file differs from what the Java currently generates.
Import in the visualizer: https://visualizer.pedropathing.com (File > Import, .pp.json/.pp/.json).
"""

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
AUTO_DIR = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/Auto"
OUT_DIR = ROOT / "doc/autos"
MIDLINE_X2 = 141.0  # 2 * FieldMap.MIDLINE; Poses.mirror mirrors both axes through 70.5.

SHOOT_WAIT_MS = 2000  # spin-up + gate + feed dwell, approximated (see docstring).


def norm_deg(deg):
    deg = round(deg % 360.0, 4)
    return 0.0 if deg == 360.0 else deg


def parse_poses():
    """field name -> (x, y, headingDeg) as authored (red-relative) in Poses.java."""
    text = (AUTO_DIR / "Poses.java").read_text()
    poses = {}
    for name, args in re.findall(r"(\w+) = pose\(([^;]+)\);", text):
        values = []
        for arg in args.split(","):
            arg = arg.strip()
            if not re.fullmatch(r"[0-9.\-+*/ ]+", arg):
                raise ValueError(f"unparseable pose arg {arg!r} for {name}")
            values.append(eval(arg))  # numbers and +/- only, checked above
        poses[name] = tuple(float(v) for v in values)
    return poses


def parse_route(class_name):
    """(startPoseField, [steps]) from an abstract auto's getStartingPose/setRoute."""
    text = (AUTO_DIR / f"{class_name}.java").read_text()
    start = re.search(r"return poses\.(\w+);", text).group(1)
    steps = []
    for line in text.splitlines():
        m = re.search(r"addStep\((.+)\);", line)
        if not m or line.strip().startswith("//"):
            continue
        arg = m.group(1).strip()
        named = re.fullmatch(r'"([^"]+)",\s*(.+)"?', arg) or re.fullmatch(r'"([^"]+)",\s*(.+)', arg)
        if arg.startswith('"'):
            wait = eval(named.group(2))  # int arithmetic only in practice (e.g. 15 - 7)
            steps.append(("wait", named.group(1), int(wait * 1000)))
        else:
            steps.append(("state", arg.removeprefix("AutoStates.")))
    return start, steps


def concrete_autos():
    """(opmodeName, abstractParent, mirrored) for every @Autonomous class."""
    out = []
    for path in sorted(AUTO_DIR.glob("*.java")):
        text = path.read_text()
        if "@Autonomous" not in text:
            continue
        parent = re.search(r"class \w+ extends (\w+)", text).group(1)
        team = re.search(r"return Team\.(\w+);", text).group(1)
        out.append((path.stem, parent, team == "BLUE"))
    return out


class Route:
    """Cursor over one alliance's poses, expanding AutoStates steps into visualizer lines."""

    def __init__(self, poses, mirrored):
        self.poses = {}
        for name, (x, y, h) in poses.items():
            if mirrored:
                x, y, h = MIDLINE_X2 - x, MIDLINE_X2 - y, h + 180.0
            self.poses[name] = (x, y, norm_deg(h))
        self.lines = []
        self.pending_ms = 0
        self.pending_names = []
        self.cur = None  # (x, y, headingDeg)

    def pose(self, name):
        return self.poses[name]

    def wait(self, ms, name):
        self.pending_ms += ms
        if name:
            self.pending_names.append(name)

    def shoot(self):
        self.wait(SHOOT_WAIT_MS, "Shoot")

    def leg(self, name, end, controls=(), heading=None, color="#f59e0b"):
        """One drive leg to pose `end`; heading is ('linear', endDeg) or ('constant', deg)."""
        if heading is None:
            heading = ("linear", end[2])
        wait_before, names = self.pending_ms, "+".join(self.pending_names)
        self.pending_ms, self.pending_names = 0, []
        if heading[0] == "linear":
            spec = {"type": "linear", "startDeg": norm_deg(self.cur[2]), "endDeg": norm_deg(heading[1])}
        else:
            spec = {"type": "constant", "degrees": norm_deg(heading[1])}
        self.lines.append(
            {
                "name": name,
                "color": color,
                "end": end,
                "controls": list(controls),
                "heading": spec,
                "waitBeforeMs": wait_before,
                "waitBeforeName": names,
            }
        )
        self.cur = (end[0], end[1], end[2])

    # -- step templates, mirroring OpModes/Auto/States/*.java ---------------------------------

    def step(self, state):
        p, cur = self.pose, self.cur
        if state in ("shootPreload", "shoot"):
            self.shoot()
        elif state == "leaveScoring":
            self.leg("LeaveScoring", p("scoringFlowerLeave"), heading=("constant", cur[2]), color="#64748b")
        elif state == "leaveAudience":
            self.leg("LeaveAudience", p("audienceLeave"), heading=("constant", cur[2]), color="#64748b")
        elif state == "leavePushAlliance":
            self.leg("LeavePushAlliance", p("parkingZoneAlliancePush"), heading=("constant", cur[2]), color="#64748b")
        elif state in ("goToGarden", "goToGardenShooting"):
            shooting = state == "goToGardenShooting"
            self.leg("ToGarden", p("toGarden"), color="#f59e0b")
            if shooting:
                self.shoot()
            self.wait(200, "SettleCollect")
            # GardenSub collects with .constant(start), i.e. the toGarden heading it starts from.
            self.leg("CollectGarden", p("pickupGarden"), heading=("constant", p("toGarden")[2]), color="#22c55e")
        elif state in ("pickFromFlowerAudience", "pickFromFlowerAudienceDirect"):
            self._flower_audience(direct=state.endswith("Direct"))
        elif state == "pickFromFlowerScoring":
            self._flower_scoring()
        elif state == "GoToShootScoring":
            self.leg(
                "ToScoringShoot",
                p("scoringFlowerIntake1"),
                controls=[p("firstFlowerControl1")],
                color="#f59e0b",
            )
            self.shoot()
            self.leg(
                "LeaveScoringFlower",
                p("scoringFlowerLeave"),
                heading=("constant", p("scoringFlowerLeave")[2]),
                color="#64748b",
            )
        elif state == "goToShootChannel1":
            self._channel_shoot("channel1Shoot")
        elif state == "goToShootChannel2":
            self._channel_shoot("channel2Shoot")
        elif state == "goToShootChannel3":
            self._channel_shoot("channel3Shoot", control="firstFlowerControl1")
        elif state == "blindCrossChannel2":
            self.leg(
                "BlindCrossChannel2",
                p("channel2Shoot"),
                controls=[p("channel2BlindControl")],
                heading=("constant", p("channel2Shoot")[2]),
                color="#22c55e",
            )
        elif state == "blindCrossChannel3":
            self.leg("BlindCrossChannel3", p("channel3Shoot"), heading=("constant", p("channel3Shoot")[2]), color="#22c55e")
        elif state == "blindCrossChannel2Audience":
            self.leg(
                "BlindCrossChannel2Audience",
                p("channel2ShootAudience"),
                heading=("constant", p("channel2ShootAudience")[2]),
                color="#22c55e",
            )
        elif state == "transitRedScoring":
            self.leg("TransitRedScoring", p("redScoringTransit"), color="#64748b")
        elif state == "goToAudienceFlowerLeaveKeepHeading":
            self.leg(
                "ToAudienceFlowerLeaveKeepHeading",
                p("audienceFlowerLeave"),
                heading=("constant", cur[2]),
                color="#64748b",
            )
        elif state == "goToAudienceFlowerLeave":
            self.leg("ToAudienceFlowerLeave", p("audienceFlowerLeave"), color="#64748b")
        elif state == "blindWallSweep":
            self.leg("ToSweepStart", p("sweepStart"), color="#64748b")
            self.leg(
                "WallSweep",
                p("sweepEnd"),
                heading=("constant", p("sweepEnd")[2]),
                color="#22c55e",
            )
        elif state == "parkScoringPreLoadOnly":
            self.leg(
                "ParkScoring",
                p("scoringPark"),
                controls=[p("scoringParkControl1"), p("scoringParkControl2")],
                heading=("constant", cur[2]),
                color="#3b82f6",
            )
        elif state == "parkScoring":
            self.leg("ParkScoring", p("scoringPark"), heading=("constant", cur[2]), color="#3b82f6")
        elif state == "parkAudience":
            self.leg(
                "ParkAudience",
                p("audiencePark"),
                controls=[p("audienceParkControl")],
                color="#3b82f6",
            )
        elif state == "parkAudienceDirect":
            self.leg("ParkAudienceDirect", p("audiencePark"), color="#3b82f6")
        else:
            raise ValueError(f"no visualizer template for AutoStates.{state}; add one in this script")

    def _channel_shoot(self, shoot_pose, control=None):
        controls = [self.pose(control)] if control else []
        self.leg(f"To{shoot_pose[0].upper()}{shoot_pose[1:]}", self.pose(shoot_pose), controls=controls, color="#f59e0b")
        self.shoot()

    def _flower_audience(self, direct):
        p = self.pose
        self.leg("ToAudienceFlowerLeave", p("audienceFlowerLeave"), color="#f59e0b")
        self.wait(300, "SettleChopper")
        if self.cur[1] > 72 or direct:
            self.leg(
                "ToAudienceFlower",
                p("audienceFlowerIntake1"),
                heading=("constant", p("audienceFlowerIntake1")[2]),
                color="#22c55e",
            )
        else:
            self.leg(
                "ToAudienceFlower",
                p("audienceFlowerIntake1"),
                controls=[p("firstFlowerControl1")],
                color="#22c55e",
            )
        for i in range(1, 9):
            target = "audienceFlowerIntake2" if i % 2 == 1 else "audienceFlowerIntake1"
            self.leg(f"Wiggle{i}", p(target), heading=("constant", p(target)[2]), color="#22c55e")
        self.wait(200, "SettleWiggle")
        self.leg(
            "LeaveAudienceFlower",
            p("audienceFlowerLeave"),
            heading=("constant", p("audienceFlowerLeave")[2]),
            color="#64748b",
        )

    def _flower_scoring(self):
        p, cur = self.pose, self.cur
        self.wait(300, "SettleChopper")
        if cur[1] > 72:
            self.leg(
                "ToScoringFlower",
                p("scoringFlowerIntake1"),
                heading=("constant", p("scoringFlowerIntake1")[2]),
                color="#22c55e",
            )
        else:
            self.leg(
                "ToScoringFlower",
                p("scoringFlowerIntake1"),
                controls=[p("firstFlowerControl1")],
                color="#22c55e",
            )
        for i in range(1, 9):
            target = "scoringFlowerIntake2" if i % 2 == 1 else "scoringFlowerIntake1"
            self.leg(f"Wiggle{i}", p(target), heading=("constant", p(target)[2]), color="#22c55e")
        self.wait(400, "SettleWiggle")
        self.shoot()
        self.leg(
            "LeaveScoringFlower",
            p("scoringFlowerLeave"),
            heading=("constant", p("scoringFlowerLeave")[2]),
            color="#64748b",
        )

    def finish(self):
        if self.pending_ms and self.lines:
            last = self.lines[-1]
            last["waitAfterMs"] = last.get("waitAfterMs", 0) + self.pending_ms
            last["waitAfterName"] = "+".join(self.pending_names)


def biobuzz_shapes():
    """Hive/flower obstacles, copied from the visualizer's biobuzz defaults so collisions show."""
    def shape(id_, name, verts, color, fill):
        return {
            "id": id_,
            "name": name,
            "vertices": [{"x": x, "y": y} for x, y in verts],
            "color": color,
            "fillColor": fill,
        }

    red, blue = "#dc2626", "#2563eb"
    return [
        shape("biobuzz-red-hive", "Red HIVE", [(46, 50), (48.6, 50), (48.6, 91.4), (46, 91.4)], red, "#ff6b6b"),
        shape("biobuzz-blue-hive", "Blue HIVE", [(96.5, 50), (93.9, 50), (93.9, 91.4), (96.5, 91.4)], blue, "#60a5fa"),
        shape(
            "biobuzz-flower-top",
            "Scoring-Side FLOWER",
            [(43.4, 141.5), (50.1, 141.5), (50.1, 139.4), (46.75, 137.7), (43.4, 139.4)],
            red,
            "#ff6b6b",
        ),
        shape(
            "biobuzz-flower-right",
            "Blue Alliance FLOWER",
            [(141.5, 98.1), (139.4, 98.1), (137.7, 94.75), (139.4, 91.4), (141.5, 91.4)],
            blue,
            "#60a5fa",
        ),
        shape(
            "biobuzz-flower-bottom",
            "Audience-Side FLOWER",
            [(91.15, 0), (97.8, 0), (97.8, 2.1), (94.5, 3.8), (91.15, 2.1)],
            blue,
            "#60a5fa",
        ),
        shape(
            "biobuzz-flower-left",
            "Red Alliance FLOWER",
            [(0, 50.35), (2.1, 50.35), (3.8, 47), (2.1, 43.65), (0, 43.65)],
            red,
            "#ff6b6b",
        ),
    ]


def build_project(opmode, parent, mirrored, poses):
    start_field, steps = parse_route(parent)
    route = Route(poses, mirrored)
    route.cur = route.pose(start_field)
    for step in steps:
        if step[0] == "wait":
            route.wait(step[2], step[1])
        else:
            route.step(step[1])
    route.finish()

    def pt(pose):
        return {"x": round(pose[0], 4), "y": round(pose[1], 4)}

    lines, sequence = [], []
    for i, leg in enumerate(route.lines, 1):
        line_id = f"{opmode}-line-{i}"
        lines.append(
            {
                "id": line_id,
                "color": leg["color"],
                "name": leg["name"],
                "locked": False,
                "kind": "atomic",
                "endPoint": pt(leg["end"]),
                "controlPoints": [pt(c) for c in leg["controls"]],
                "heading": leg["heading"],
                "waitBeforeMs": leg.get("waitBeforeMs", 0),
                "waitBeforeName": leg.get("waitBeforeName", ""),
                "waitAfterMs": leg.get("waitAfterMs", 0),
                "waitAfterName": leg.get("waitAfterName", ""),
            }
        )
        sequence.append({"kind": "path", "lineId": line_id})
    start = route.pose(start_field)
    return {
        "version": "2.0.0",
        "startPoint": {"x": round(start[0], 4), "y": round(start[1], 4), "headingDeg": norm_deg(start[2])},
        "lines": lines,
        "shapes": biobuzz_shapes(),
        "sequence": sequence,
        "fieldPoints": [],
        "robot": {
            "forwardVelocity": 75,
            "strafeVelocity": 65,
            "aVelocity": 3.141592653589793,
            "kFriction": 0.1,
            # Measured footprint (doc/robot-dimensions.md): rLength runs along the heading
            # (16.4 cm rear + 22.55 cm front, chopper up), rWidth is side-to-side (2 x 22.1 cm).
            # The visualizer rectangle is centred, so the front/rear asymmetry is approximated.
            "rLength": round(38.95 / 2.54, 4),
            "rWidth": round(44.2 / 2.54, 4),
            "safetyMargin": 1,
            "maxAcceleration": 50,
            "maxDeceleration": 50,
        },
        "activePaths": [],
    }


def main():
    check = "--check" in sys.argv
    poses = parse_poses()
    stale = []
    for opmode, parent, mirrored in concrete_autos():
        project = build_project(opmode, parent, mirrored, poses)
        text = json.dumps(project, indent=2) + "\n"
        out = OUT_DIR / f"{opmode}.pp.json"
        if check:
            if not out.exists() or out.read_text() != text:
                stale.append(out.name)
        else:
            OUT_DIR.mkdir(parents=True, exist_ok=True)
            out.write_text(text)
            print(f"wrote {out.relative_to(ROOT)} ({len(project['lines'])} lines)")
    if check:
        if stale:
            print("stale visualizer files (rerun without --check): " + ", ".join(stale))
            return 1
        print("all visualizer files match the Java routes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
