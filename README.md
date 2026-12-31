# noetix_sdk_bumi
noetix robot Bumi sdk.

### Prebuild environment
* OS  (Ubuntu 22.04 LTS)
* CPU  (aarch64 and x86_64)
* Compiler  (gcc version 11.4.0)

### Environment Setup

Before building or running the SDK, ensure the following dependencies are installed:

- CMake (version 3.3 or higher)
- GCC (version 11.4.0)
- Make

You can install the required packages on Ubuntu 22.04 with:

```bash
apt-get update
apt-get install -y cmake g++ build-essential libyaml-cpp-dev libeigen3-dev libboost-all-dev libfmt-dev pybind11-dev
```

### Build examples

To build the examples inside this repository:

```bash
./build.sh
```

### Notice
For more reference information, please go to [Bumi Document Center](https://web.noetixrobotics.com/docs/).

## MCP server

This repository includes a stdio Model Context Protocol server for robot status,
high-level motion commands, emergency stopping, and media controls. VS Code is
preconfigured in `.vscode/mcp.json`.

Hardware access is disabled by default. Discovery and tool validation are safe
in this mode, but hardware tools return an explicit error. To enable them, first
make sure the SDK is built and the robot is in a safe, supervised state, then
change `NOETIX_MCP_ALLOW_HARDWARE` from `0` to `1` in `.vscode/mcp.json` and
restart the MCP server.

Run the server manually with:

```bash
cd noetix_mcp
uv run server.py
```

Open the MCP Inspector with:

```bash
cd noetix_mcp
uv run mcp dev server.py
```

Run the server tests with:

```bash
cd noetix_mcp
uv run pytest
```
