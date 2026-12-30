# Repository conventions

Write for robotics researchers who know Python and ROS. Keep changes scoped
to the request. Preserve existing user edits, follow local naming and style,
and remove only dead code introduced by your change.

## Code and comments

- Use the simplest implementation that meets the current requirements.
  Avoid speculative options, abstractions and unrelated cleanup.
- Limit consecutive comment lines to two, excluding section dividers.
  Record constraints, units, calibration sources or ordering that the code
  cannot express. Omit narration, tutorials and change history.
- Start a docstring with the operation and any constraint a caller needs.
  Document inputs, shapes, frames, units and outputs. For modules include
  CLI usage when relevant. For classes document constructor arguments.
- For comment or docstring edits, compare Python syntax trees with docstrings
  stripped to verify executable code is unchanged.

## Documentation

Keep commands, flags, schemas and coordinate conventions in the nearest
README. Link from the [workspace guide](README.md) instead of copying setup
instructions. Put rationale, measurements, failed alternatives and the origin
of constants in [DESIGN.md](DESIGN.md). Preserve those details when moving them.

Check commands against the launch files and scripts. Distinguish workstation
and robot terminals, mark commands that move hardware, and use simulation for
unattended tests. Check links and runtime Markdown templates after edits.
