# Recording runs with Engram

Every `MainTeleOp` and `MainAuto` run records all of its Synapse publishes to a
binary `.engram` file, so a match or practice run can be replayed and inspected
on a laptop after the fact. Engram is the `com.aaravlabs:engram-recorder`
library (https://github.com/IamCoder18/engram); the recorder runs on the robot,
the reader is a desktop tool with no FTC SDK or Android dependency.

## Where recordings go

`/sdcard/FIRST/engram/` on the Robot Controller, named `<OpMode>_<date>.engram`
(e.g. `MainTeleOp_2026-12-13_144523.engram` — subclasses use their own class
name). TeleOp telemetry shows the current file name as `Engram`.

Retention is on (Engram's built-in `RetentionPolicy`, configured in
`Utils/EngramSupport.java`): at OpMode init, before the new recording file is
created, the oldest files are pruned until the directory holds at most
256 MB and 20 recordings, keeping at least the newest one — and again after
the recording closes. The recording being written is never a prune candidate.
Tune the numbers in `Utils/EngramSupport.java`.

## Reading a recording

Copy the file off the robot (USB file transfer, or
`adb pull /sdcard/FIRST/engram/`), then use the `engram` CLI (the Go tool
from the Engram repo; there is no longer a Java replay jar):

```sh
go install github.com/IamCoder18/engram/engram-cli/cmd/engram@latest

engram inspect <file>.engram                          # summary + capture completeness
engram query <file>.engram --topic drive/power/fl
engram topics <file>.engram                           # every topic in the recording
engram export <file>.engram --format json --out match.json
```

`inspect` reports `Capture COMPLETE` only when the run closed cleanly and
every declared topic published; a killed or power-lost run reads back up to
the last flushed event and is flagged `INCOMPLETE`. `--strict` turns that into
exit code 3, and `--expect-topic <name>` (repeatable) asserts a topic you
expect is present, e.g. `--expect-topic vision/best`.

## What is (and isn't) captured

Everything published through the orchestrator during a TeleOp or Auto run:
gamepad inputs, drive/shooter/turret/intake/etc. topics, and pose as
`robot/pose/x|y|headingRad`. Engram has built-in encodings for numbers,
booleans, strings, enums and `byte[]`. The one custom value published in
match OpModes is the vision result:

- `vision/best` — one `ClusterTarget`
- `vision/targets` — a `List<ClusterTarget>`

These are encoded by `Subsystems/Vision/ClusterTargetCodec.java` as UTF-8
text. The replay tool shows custom bytes as `base64:...`; the field order is
documented in that class. Key fields: name, % cluster found, alliance match,
stale flag, frame age, and the resolved x/y/z/range/bearing/elevation.

If a future publish uses a new custom type, its publishes record as empty
bytes and TeleOp telemetry shows `Engram: N value(s) had no codec`. Add a
`ValueCodec` for the type (see Engram's `docs/USAGE.md`, "Custom value
types"), register it in `Utils/EngramSupport.start(...)`, and note the format
here.

## Troubleshooting

- **`Engram: START FAILED: ...` on telemetry** — recording could not start
  (usually storage). The OpMode runs normally without recording.
- **`Engram: unhealthy: ...`** — the recorder hit a stream failure and
  stopped writing; check `stats()` via the same telemetry line's message.
- **File not visible over USB** — Engram fell back to a non-USB-visible
  directory. Pull it with `adb pull` instead (`engram.file()` in telemetry
  gives the name; the directory is shown by `OutputLocation`).
- **Test OpModes** (`OpModes/Tests/`) do not record; only `MainTeleOp` and
  `MainAuto` start a session. The Regression tuning OpModes extend
  `MainTeleOp`, so they record too (in addition to their CSV samples).
