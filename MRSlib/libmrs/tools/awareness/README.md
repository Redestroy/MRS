# Awareness viewer

What a robot is aware of (spec 08 §3.6, BB plan T4): its sensors, the processors that read their views and the world
fields they write, each with health and a short past, and the history of its devices.

```sh
mrs_inspect --seconds 60 --every 1 --json > awareness.jsonl   # one object a second of mission time
```

Open `viewer.html` in a browser (no server, nothing fetched) and choose `awareness.jsonl`. The slider moves through the
snapshots; a field's row shows its past as a sparkline. A program that embeds libmrs writes the same lines with
`Robot::AwarenessJson(Robot::Inspect(controller, t))`.

## Layout of one line

```json
{"t": 15.0, "robot": "uav", "task": "sf.2",
 "sensors":    [{"name", "state": "works|waits|fails|unused", "views": [codes], "rate", "age", "note", "fault"}],
 "processors": [{"name", "reads": [codes], "writes": [fields], "views", "age", "process_ms", "tick_ms"}],
 "fields":     [{"path", "kind": "number|flag|text", "value", "age", "valid", "stale", "writer", "past": [..]}],
 "devices":    [{"t", "kind": "built|added|removed|replaced|unavailable|available|fault|cleared", "node", "detail"}]}
```

Times are seconds of mission time; `age` is seconds before `t`; `null` is not known. `past` is the last 60 s in 30
equal parts, oldest first: the newest number of each part, 0 or 1 for a flag, `null` where there was none.
