# Project Rules

- After completing code or doc changes and passing relevant verification, proactively create a `git commit` by default without waiting for the user to ask.
- Do not `git push` unless the user explicitly asks.
- Use terse Conventional Commits messages (e.g. `fix(piperx): ...`, `docs(hardware): ...`).
- Dual IDS850PRO lift-column control is integrated via `robot_portal/backends/lift_adapter.py` (`ids850pro_ros2`) with onboard boot auto-rezero services in `deploy/lift/` (see `docs/hardware/ids850pro-lift.md`).
- Hardware integration specs live in `docs/hardware/`.
