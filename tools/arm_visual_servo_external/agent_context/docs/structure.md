# Source layout

```text
src/arm_visual_servo_external/
  protocol/                  shared bus protocol and Owner read core
  runtime/                   OS identity, fd, lock, ledger, lifecycle
  remote/                    SSH and remote Owner boundary
  vision/                    RGB features and proposal math
  authorization/             static/probe scope validators
  tools/                     temporary replay/fake/simulation/audit CLI

agent_context/ (sibling)        agent-only docs, status and evidence

The object-only, object+gripper proxy, tracking proposal, and RGB/static
baseline replay tools stay separate: each tests a different evidence boundary.
```

Current implementation uses package imports under
`arm_visual_servo_external.*`; `src/` is the import root. CLI tools remain
modules under `arm_visual_servo_external.tools`.

Run:

```bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=/ws/tools/arm_visual_servo_external/src \
python3 -m unittest discover \
  -s /ws/tools/arm_visual_servo_external/tests -q
```
