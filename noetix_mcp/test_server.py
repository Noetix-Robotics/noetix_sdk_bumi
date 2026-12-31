import pytest
from mcp import Client

import server


class FakeBackend:
    def __init__(self) -> None:
        self.commands: list[tuple] = []

    def server_info(self):
        return {
            "hardware_enabled": False,
            "project_root": "/tmp/project",
            "build_directory": "/tmp/project/build",
            "dds_uri": "file:///tmp/dds.xml",
            "available_actions": ["WALK"],
        }

    def robot_status(self, timeout_seconds):
        assert timeout_seconds == 2.0
        return {
            "workmode": 1,
            "battery_soc": 88,
            "battery_soh": 100,
            "battery_temperature": 32,
            "battery_alarm": 0,
            "motors": [],
        }

    def command(self, action, x, y, z, index):
        self.commands.append((action, x, y, z, index))
        return {"action": action, "x": x, "y": y, "z": z, "index": index}

    def stop(self):
        return {
            "action": "DEFAULT",
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "index": 0,
        }

    def media_config(self):
        return {
            "volume": 50,
            "timeout_ms": 60000,
            "audio_cue_enabled": True,
            "internal_microphone_to_agent": True,
            "external_audio_to_agent": False,
            "agent_audio_to_playback": True,
            "external_audio_to_playback": False,
            "internal_video_to_agent": True,
            "external_video_to_agent": False,
            "external_audio_uses_internal_3a": True,
            "wakeup_response_words": "Hello",
            "sleep_response_words": "Goodbye",
            "wakeup_words": "Bumi",
        }

    def set_volume(self, volume):
        return volume

    def set_media_state(self, state):
        return state


@pytest.fixture
def fake_backend(monkeypatch):
    fake = FakeBackend()
    monkeypatch.setattr(server, "backend", fake)
    return fake


@pytest.mark.anyio
async def test_server_info(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool("server_info", {})
        assert result.structured_content["hardware_enabled"] is False
        assert result.structured_content["available_actions"] == ["WALK"]


@pytest.mark.anyio
async def test_robot_status(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool("robot_status", {})
        assert result.structured_content["battery_soc"] == 88


@pytest.mark.anyio
async def test_robot_command(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool(
            "robot_command", {"action": "WALK", "x": 0.4, "z": -0.2}
        )
        assert result.structured_content == {
            "action": "WALK",
            "x": 0.4,
            "y": 0.0,
            "z": -0.2,
            "index": 0,
        }


@pytest.mark.anyio
async def test_robot_command_rejects_out_of_range_input(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool("robot_command", {"action": "WALK", "x": 2})
        assert result.is_error
        assert "between -1.0 and 1.0" in result.content[0].text


@pytest.mark.anyio
async def test_stop_robot(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool("stop_robot", {})
        assert result.structured_content["action"] == "DEFAULT"


@pytest.mark.anyio
async def test_media_tools(fake_backend):
    async with Client(server.mcp) as client:
        config = await client.call_tool("media_config", {})
        volume = await client.call_tool("set_media_volume", {"volume": 65})
        state = await client.call_tool("set_media_state", {"state": "WAKEUP"})
        assert config.structured_content["volume"] == 50
        assert volume.structured_content == {"result": 65}
        assert state.structured_content == {"result": "WAKEUP"}


@pytest.mark.anyio
async def test_media_volume_rejects_out_of_range_input(fake_backend):
    async with Client(server.mcp) as client:
        result = await client.call_tool("set_media_volume", {"volume": 101})
        assert result.is_error
        assert "between 0 and 100" in result.content[0].text


def test_hardware_access_is_disabled_by_default(monkeypatch):
    monkeypatch.delenv("NOETIX_MCP_ALLOW_HARDWARE", raising=False)
    disabled_backend = server.NoetixBackend()

    with pytest.raises(server.ToolError, match="Hardware access is disabled"):
        disabled_backend.set_volume(10)
