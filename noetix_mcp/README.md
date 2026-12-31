# Noetix Bumi MCP

This stdio MCP server exposes guarded access to the Noetix Bumi SDK:

- robot hardware status
- high-level motion and posture commands
- an explicit stop command
- media configuration, volume, and system state

Set `NOETIX_MCP_ALLOW_HARDWARE=1` only when the robot is in a safe, supervised
state. See the repository README for VS Code configuration and usage.