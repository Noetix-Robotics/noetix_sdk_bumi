from __future__ import annotations

import importlib
import logging
import os
import sys
import threading
from pathlib import Path
from typing import Any, Literal

from typing_extensions import TypedDict

from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations

LOGGER = logging.getLogger(__name__)
PROJECT_ROOT = Path(__file__).resolve().parent.parent

Action = Literal[
    "WALK",
    "SWING",
    "SHAKE",
    "CHEER",
    "RUN",
    "START",
    "SWITCH",
    "STARTTEACH",
    "SAVETEACH",
    "ENDTEACH",
    "PLAYTEACH",
    "DANCE",
    "FALLTOSTAND",
    "STANDTOFALL",
    "DANCE1",
    "DANCE2",
    "TEAR",
]
MediaState = Literal["WAKEUP", "SLEEP", "RESET"]


class ServerInfo(TypedDict):
    hardware_enabled: bool
    project_root: str
    build_directory: str
    dds_uri: str
    available_actions: list[str]


class MotorStatus(TypedDict):
    motor_id: int
    position: float
    velocity: float
    torque: float
    error: int
    temperature: float


class RobotStatus(TypedDict):
    workmode: int
    battery_soc: int
    battery_soh: int
    battery_temperature: int
    battery_alarm: int
    motors: list[MotorStatus]


class CommandResult(TypedDict):
    action: str
    x: float
    y: float
    z: float
    index: int


class MediaConfig(TypedDict):
    volume: int
    timeout_ms: int
    audio_cue_enabled: bool
    internal_microphone_to_agent: bool
    external_audio_to_agent: bool
    agent_audio_to_playback: bool
    external_audio_to_playback: bool
    internal_video_to_agent: bool
    external_video_to_agent: bool
    external_audio_uses_internal_3a: bool
    wakeup_response_words: str
    sleep_response_words: str
    wakeup_words: str


class NoetixBackend:
    def __init__(self) -> None:
        self.hardware_enabled = os.environ.get(
            "NOETIX_MCP_ALLOW_HARDWARE", ""
        ) == "1"
        build_value = os.environ.get("NOETIX_BUILD_DIR", str(PROJECT_ROOT / "build"))
        self.build_directory = Path(build_value).resolve()
        self.dds_uri = os.environ.get(
            "CYCLONEDDS_URI", f"file://{PROJECT_ROOT / 'config' / 'dds.xml'}"
        )
        os.environ.setdefault("CYCLONEDDS_URI", self.dds_uri)
        if str(self.build_directory) not in sys.path:
            sys.path.insert(0, str(self.build_directory))

        self._high_controller: Any | None = None
        self._media_controller: Any | None = None
        self._high_module: Any | None = None
        self._media_module: Any | None = None
        self._status: RobotStatus | None = None
        self._status_lock = threading.Lock()
        self._status_received = threading.Event()

    def server_info(self) -> ServerInfo:
        return {
            "hardware_enabled": self.hardware_enabled,
            "project_root": str(PROJECT_ROOT),
            "build_directory": str(self.build_directory),
            "dds_uri": self.dds_uri,
            "available_actions": list(Action.__args__),
        }

    def _require_hardware(self) -> None:
        if not self.hardware_enabled:
            raise ToolError(
                "Hardware access is disabled. Set "
                "NOETIX_MCP_ALLOW_HARDWARE=1 before starting the MCP server."
            )

    def _load_module(self, name: str) -> Any:
        try:
            return importlib.import_module(name)
        except ImportError as exc:
            raise ToolError(
                f"Could not import {name}. Build the SDK first and verify "
                f"NOETIX_BUILD_DIR points to the build output: {exc}"
            ) from exc

    def _run_hardware_call(self, operation: str, callback: Any) -> Any:
        self._require_hardware()
        try:
            return callback()
        except ToolError:
            raise
        except Exception as exc:
            LOGGER.exception("%s failed", operation)
            raise ToolError(f"{operation} failed: {exc}") from exc

    def _get_high_controller(self) -> Any:
        if self._high_controller is None:
            module = self._load_module("highcontrol_py")
            controller = module.HighController.instance()
            if not controller.init():
                raise ToolError("HighController initialization failed.")
            self._high_module = module
            self._high_controller = controller
            controller.subscribe_robot_hardware_status(self._update_status)
        return self._high_controller

    def _get_media_controller(self) -> Any:
        if self._media_controller is None:
            module = self._load_module("mediacontrol_py")
            controller = module.MediaController.instance()
            if not controller.init():
                raise ToolError("MediaController initialization failed.")
            self._media_module = module
            self._media_controller = controller
        return self._media_controller

    def _update_status(self, status: Any) -> None:
        converted: RobotStatus = {
            "workmode": int(status.workmode),
            "battery_soc": int(status.bms_data.battery_soc),
            "battery_soh": int(status.bms_data.battery_soh),
            "battery_temperature": int(status.bms_data.battery_temp),
            "battery_alarm": int(status.bms_data.battery_alarm),
            "motors": [
                {
                    "motor_id": int(motor.motor_id),
                    "position": float(motor.pos),
                    "velocity": float(motor.vel),
                    "torque": float(motor.tau),
                    "error": int(motor.error),
                    "temperature": float(motor.temperature),
                }
                for motor in status.motor_data
            ],
        }
        with self._status_lock:
            self._status = converted
        self._status_received.set()

    def robot_status(self, timeout_seconds: float) -> RobotStatus:
        def read_status() -> RobotStatus:
            self._get_high_controller()
            if not self._status_received.wait(timeout_seconds):
                raise ToolError(
                    f"No robot status received within {timeout_seconds:.1f} seconds."
                )
            with self._status_lock:
                if self._status is None:
                    raise ToolError("No robot status is available.")
                return self._status.copy()

        return self._run_hardware_call("Reading robot status", read_status)

    def command(
        self, action: Action, x: float, y: float, z: float, index: int
    ) -> CommandResult:
        def publish() -> CommandResult:
            module = self._high_module
            controller = self._get_high_controller()
            assert module is not None
            controller.publish_cmd(x, y, z, getattr(module.ControlCmd, action), index)
            return {"action": action, "x": x, "y": y, "z": z, "index": index}

        return self._run_hardware_call("Publishing robot command", publish)

    def stop(self) -> CommandResult:
        def publish_stop() -> CommandResult:
            module = self._high_module
            controller = self._get_high_controller()
            assert module is not None
            controller.publish_cmd(0.0, 0.0, 0.0, module.ControlCmd.DEFAULT, 0)
            return {
                "action": "DEFAULT",
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "index": 0,
            }

        return self._run_hardware_call("Stopping the robot", publish_stop)

    def media_config(self) -> MediaConfig:
        def read_config() -> MediaConfig:
            controller = self._get_media_controller()
            return {
                "volume": int(controller.get_volume()),
                "timeout_ms": int(controller.get_timeout()),
                "audio_cue_enabled": bool(controller.get_audio_cue_enable()),
                "internal_microphone_to_agent": bool(
                    controller.get_internal_capture_audio_data_to_agent_enable()
                ),
                "external_audio_to_agent": bool(
                    controller.get_external_custom_audio_data_to_agent_enable()
                ),
                "agent_audio_to_playback": bool(
                    controller.get_internal_agent_audio_data_to_playback_enable()
                ),
                "external_audio_to_playback": bool(
                    controller.get_external_custom_audio_data_to_playback_enable()
                ),
                "internal_video_to_agent": bool(
                    controller.get_internal_capture_video_data_to_agent_enable()
                ),
                "external_video_to_agent": bool(
                    controller.get_external_custom_video_data_to_agent_enable()
                ),
                "external_audio_uses_internal_3a": bool(
                    controller.get_external_custom_audio_data_to_agent_use_internal_3a()
                ),
                "wakeup_response_words": str(controller.get_wakeup_response_words()),
                "sleep_response_words": str(controller.get_sleep_response_words()),
                "wakeup_words": str(controller.get_wakeup_words()),
            }

        return self._run_hardware_call("Reading media configuration", read_config)

    def set_volume(self, volume: int) -> int:
        def update_volume() -> int:
            self._get_media_controller().set_volume(volume)
            return volume

        return self._run_hardware_call("Setting media volume", update_volume)

    def set_media_state(self, state: MediaState) -> MediaState:
        def update_state() -> MediaState:
            module = self._media_module
            controller = self._get_media_controller()
            assert module is not None
            control_type = getattr(module.SystemControlType, f"TO_{state}")
            controller.set_system_control(control_type, True)
            return state

        return self._run_hardware_call("Changing media system state", update_state)


mcp = MCPServer("Noetix Bumi", version="0.1.0")
backend = NoetixBackend()


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=True, destructive_hint=False, open_world_hint=False
    )
)
def server_info() -> ServerInfo:
    """Inspect MCP safety state and configured Noetix SDK paths."""
    return backend.server_info()


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=True, destructive_hint=False, open_world_hint=True
    )
)
def robot_status(timeout_seconds: float = 2.0) -> RobotStatus:
    """Read the latest Bumi work mode, battery, and motor status."""
    if not 0.1 <= timeout_seconds <= 10.0:
        raise ToolError("timeout_seconds must be between 0.1 and 10.0.")
    return backend.robot_status(timeout_seconds)


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=False, destructive_hint=True, open_world_hint=True
    )
)
def robot_command(
    action: Action,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.0,
    index: int = 0,
) -> CommandResult:
    """Publish one high-level Bumi motion or posture command."""
    for name, value in (("x", x), ("y", y), ("z", z)):
        if not -1.0 <= value <= 1.0:
            raise ToolError(f"{name} must be between -1.0 and 1.0.")
    if index < 0:
        raise ToolError("index must be zero or greater.")
    return backend.command(action, x, y, z, index)


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=False,
        destructive_hint=True,
        idempotent_hint=True,
        open_world_hint=True,
    )
)
def stop_robot() -> CommandResult:
    """Stop high-level motion by publishing the default command."""
    return backend.stop()


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=True, destructive_hint=False, open_world_hint=True
    )
)
def media_config() -> MediaConfig:
    """Read Bumi volume, timeout, audio/video routing, and wake-word settings."""
    return backend.media_config()


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=False,
        destructive_hint=False,
        idempotent_hint=True,
        open_world_hint=True,
    )
)
def set_media_volume(volume: int) -> int:
    """Set Bumi speaker volume to an integer from 0 through 100."""
    if not 0 <= volume <= 100:
        raise ToolError("volume must be between 0 and 100.")
    return backend.set_volume(volume)


@mcp.tool(
    annotations=ToolAnnotations(
        read_only_hint=False,
        destructive_hint=False,
        idempotent_hint=False,
        open_world_hint=True,
    )
)
def set_media_state(state: MediaState) -> MediaState:
    """Wake, sleep, or reset Bumi's voice/media system."""
    return backend.set_media_state(state)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    mcp.run()
