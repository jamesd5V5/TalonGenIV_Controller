"""Functions: process robot data and report facts. They never build a command (Neptune's word).

health    latest robot state from the $2001 telemetry: battery, heading, arm angles, fresh/active
attitude  tip-over guard from pitch and roll: the executive won't run a routine past 15 degrees
compass   heading once steady (the compass is ~2 s late), shortest-turn error
"""
