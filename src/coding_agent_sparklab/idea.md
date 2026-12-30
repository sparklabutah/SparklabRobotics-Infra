# Coding agent interface

The original experiment asked whether an agent could operate the rig with
camera images, calibration, FK, IK and a joint command API. The interface
pairs three camera views with a chat and command log. Claude Code and
Antigravity use separate conversations.

The implementation now supports [saved skills](README.md#saved-skills).
For model-based collision planning, see [cap-x](../capx_sparklab/README.md).
[Design decisions](../../DESIGN.md#the-coding-agent) · [Operator guide](README.md)
