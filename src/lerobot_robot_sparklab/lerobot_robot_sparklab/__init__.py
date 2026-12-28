"""LeRobot plugin for SparkLab's rigs, over ROS 2.

    --robot.type=yam_ultra_bimanual   the real arms, via the sparklab_yam drivers
    --robot.type=linearbot            the arms plus base and rail, on the LinearBot
    --robot.type=yam_ultra_sim        the Isaac twin, over HTTP
    --teleop.type=bi_quest_teleop     Quest teleop, via the sparklab_quest bridge
    --teleop.type=bi_gello            what the sparklab_gello nodes command, for recording
    --robot.type=stretch4             Stretch 4, watched over Zenoh (the Jazzy env)
    --teleop.type=stretch_gamepad     Stretch's own gamepad, for recording
    --teleop.type=stretch_quest       the Stretch's Quest teleop (scripts/stretch_quest_teleop.py), for recording

The ``lerobot_robot_`` distribution prefix and these re-exports are both
load-bearing for plugin discovery — see DESIGN.md before changing either.
"""

from .follower import YamUltraFollower, YamUltraFollowerConfig
from .linearbot import LinearBot, LinearBotConfig
from .sim_follower import YamUltraSim, YamUltraSimConfig
from .stretch import (Stretch4, Stretch4Config, StretchGamepad, StretchGamepadConfig, StretchQuest,
                      StretchQuestConfig)
from .teleoperator import (BiGelloTeleoperator, BiGelloTeleoperatorConfig, BiQuestTeleoperator,
                           BiQuestTeleoperatorConfig)

__all__ = ["BiGelloTeleoperator", "BiGelloTeleoperatorConfig", "BiQuestTeleoperator",
           "BiQuestTeleoperatorConfig", "LinearBot",
           "LinearBotConfig", "Stretch4", "Stretch4Config", "StretchGamepad", "StretchGamepadConfig",
           "StretchQuest", "StretchQuestConfig", "YamUltraFollower", "YamUltraFollowerConfig", "YamUltraSim",
           "YamUltraSimConfig"]
