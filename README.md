# mcp-ros2

An [MCP](https://modelcontextprotocol.io) server for ROS 2. It lets an AI agent look at a running
ROS 2 system and act on it: list nodes, topics, services and actions, read and publish messages,
call services, send action goals, read and set parameters, look up transforms, see camera images,
maps and point clouds, read logs, and manage lifecycle nodes. On request, it also starts and stops
launch files and executables, and records bags.

![Claude Code makes MoveIt's Panda arm wave through mcp-ros2](demo/wave.gif)

*Claude Code moving MoveIt's Panda arm through mcp-ros2 in the [demo container](#try-it-in-docker);
the waits between steps are sped up.*

The server is a ROS 2 node written in C++ on rclcpp and the
[MCP C++ SDK](https://github.com/yurirocha15/mcp-cpp-sdk). It needs nothing else running, such as
rosbridge, and it works with every installed message, service and action type: types are loaded by
name at run time, and messages go to and from JSON through their introspection layouts.

## Try it in Docker

The [demo](demo) image holds MoveIt's Panda arm demo, on simulated hardware, and the server. Build
it from a clone of this repository, then start it:

```sh
git clone https://github.com/yurirocha15/mcp-ros2.git && cd mcp-ros2
docker build -f demo/Dockerfile -t mcp-ros2-demo .
docker run -d --rm --name mcp-ros2-demo -p 127.0.0.1:6080:6080 mcp-ros2-demo
```

Open <http://localhost:6080/vnc.html> and press Connect to see the arm in RViz. Then add the server
to your agent, as [Connect an agent](#connect-an-agent) describes, with a command that starts it
inside the container:

```sh
npx add-mcp "docker exec -i mcp-ros2-demo mcp-ros2" --name ros2-demo -g
```

Clients that read an `mcpServers` file take `"command": "docker"` and
`"args": ["exec", "-i", "mcp-ros2-demo", "mcp-ros2"]`; [options](#options) go after `mcp-ros2`.
Ask the agent to make the Panda arm wave hello, as in the recording above. `docker stop
mcp-ros2-demo` ends the demo.

The image build compiles the MCP C++ SDK, four compile jobs at a time; `--build-arg JOBS=<n>`
changes that.

## Install

The server needs ROS 2 Jazzy or Lyrical. It uses rclcpp's generic service and action clients; the
action one reached Jazzy in rclcpp 28.1.18, so Jazzy needs that release or a later one, and Humble
is not supported. CI builds it and runs its tests on Jazzy and Lyrical: on Linux, on amd64 and
arm64, with Fast DDS, Cyclone DDS and Zenoh; on Windows, with Fast DDS, Lyrical from its binary
release and Jazzy from RoboStack.

In a colcon workspace:

```sh
mkdir -p ~/mcp_ws/src && cd ~/mcp_ws/src
git clone https://github.com/yurirocha15/mcp-ros2.git
cd ~/mcp_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys mcp_cpp_sdk
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The MCP C++ SDK is not in the ROS package index yet; until it is, the build downloads it from
GitHub when it is not installed.

### Windows

Install ROS 2 Lyrical as its
[Windows binary install](https://docs.ros.org/en/lyrical/Get-Started/Installation/Windows-Install-Binary.html)
describes, then, in the "x64 Native Tools Command Prompt for VS 2022", add Boost to its pixi
environment and build:

```bat
cd C:\pixi_ws
pixi add boost-cpp zlib
pixi shell
call C:\pixi_ws\ros2-windows\local_setup.bat
mkdir C:\mcp_ws\src
cd C:\mcp_ws\src
git clone https://github.com/yurirocha15/mcp-ros2.git
cd C:\mcp_ws
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
call install\local_setup.bat
ros2 run mcp_ros2 mcp_ros2 --version
```

Jazzy's newest Windows binary release is older than rclcpp 28.1.18, so for Jazzy use a
[RoboStack](https://robostack.github.io/GettingStarted.html) environment instead, with
`https://prefix.dev/robostack-jazzy` and `conda-forge` as its channels. Add ROS, the build
dependencies and the test dependencies to it in place of `pixi add boost-cpp zlib`, and leave out
the `ros2-windows` setup script:

```bat
pixi add ros-jazzy-ros-base ros-jazzy-tf2-ros ros-dev-tools cmake openssl nlohmann_json zlib ^
  "libboost-devel>=1.90,<1.91" ros-jazzy-ament-cmake-gtest ros-jazzy-test-msgs ros-jazzy-example-interfaces
```

## Connect an agent

The server speaks MCP over standard input and output, so the client starts it. It needs the ROS
environment of the system it joins, so the command sources it first.
[add-mcp](https://github.com/neon-solutions/add-mcp), which runs on Node.js, adds the server to MCP
clients such as Claude Code, Codex, Cursor, Gemini CLI, OpenCode, VS Code and Zed. It finds the
clients installed on this machine and asks which ones to set up:

```sh
npx add-mcp /bin/bash --name ros2 -g --args -c --args \
  "source /opt/ros/jazzy/setup.bash && source ~/mcp_ws/install/setup.bash && exec ros2 run mcp_ros2 mcp_ros2"
```

Clients that read an `mcpServers` file take this entry:

```json
{
  "mcpServers": {
    "ros2": {
      "command": "bash",
      "args": [
        "-c",
        "source /opt/ros/jazzy/setup.bash && source ~/mcp_ws/install/setup.bash && exec ros2 run mcp_ros2 mcp_ros2"
      ]
    }
  }
}
```

Set `ROS_DOMAIN_ID` in the command, as for any node, to join another domain. The server finds the
interface types of the packages in that environment, so source the workspace that holds your own
message packages too.

## Things to ask

The agent picks the tools itself. For example:

- "What is running, and is anything wrong?"
- "Why does /scan have no messages?"
- "Show me what the front camera sees."
- "Drive forward half a meter, slowly, then stop."
- "Move the arm to its ready pose."
- "Record /odom and /scan for 30 seconds." (with `--bag-dir`)
- "Start the bringup launch file of my_robot." (with `--allow-launch`)

## Tools

| Tool | What it does |
| --- | --- |
| `list_nodes` | The running nodes. |
| `list_topics` | Topics with their types and publisher and subscriber counts. |
| `list_services` | Services with their types, without every node's parameter services unless asked. |
| `list_actions` | Actions with their types. |
| `node_info` | What a node publishes, subscribes to, offers and uses. |
| `topic_info` | Who publishes and subscribes to a topic, with each one's QoS. |
| `view_graph` | The nodes and the topics between them, and optionally the services, as a Mermaid flowchart. |
| `describe_interface` | The fields of a message, service or action type. |
| `list_interfaces` | The installed message, service and action types. |
| `echo` | Waits for the next messages on one topic or several, or listens for a while; `field` picks part of each one. |
| `topic_hz` | Message rate, the spread of the time between messages, and bandwidth. |
| `view_image` | The next camera image, raw, compressed or depth, as an image the agent sees. |
| `view_map` | An occupancy grid, such as a SLAM map or a costmap, as an image, with its scale and origin. |
| `view_point_cloud` | A point cloud seen from above, colored by height. |
| `get_logs` | Messages the nodes logged to `/rosout`, filtered by level, node and text. |
| `doctor` | Looks for common problems at once: duplicate node names, QoS that keeps a subscription from hearing a publisher, clients without a server, separate or stale TF trees, inactive lifecycle nodes, diagnostics that are not ok, and errors logged while the server runs. |
| `get_diagnostics` | The newest status of each component on `/diagnostics_agg` or `/diagnostics`, most urgent first. |
| `lookup_transform` | A transform from `/tf` and `/tf_static`, with roll, pitch and yaw. |
| `tf_tree` | The coordinate frames as a tree: each frame's parent, and the rate and age of its transforms. |
| `get_parameters` | A node's parameters, their values, and their descriptions and ranges. |
| `lifecycle_state` | The state of lifecycle nodes and the transitions they can take. |
| `publish` | Publishes a message, once or several times at a rate. |
| `call_service` | Calls a service and returns its response. |
| `send_action_goal` | Sends a goal and waits for the result, reporting feedback as MCP progress. |
| `action_goal_status` | Follows a goal sent with `wait: false`: status, feedback, and the result. |
| `cancel_action_goal` | Cancels a goal sent with `wait: false`. |
| `set_parameters` | Sets a node's parameters. |
| `lifecycle_transition` | Asks a lifecycle node to configure, activate, deactivate, clean up or shut down. |

`publish`, `call_service`, `send_action_goal`, `cancel_action_goal`, `set_parameters` and
`lifecycle_transition` change the running system and can move a robot. Their tool annotations mark
them as destructive; `--read-only` leaves them out, and `--allow` and `--deny` limit the names they
may touch (see [Safety](#safety)).

With `--allow-launch`, the server also has tools that start and stop programs:

| Tool | What it does |
| --- | --- |
| `list_launchables` | The executables and launch files of the installed packages. |
| `launch` | Starts `ros2 launch` with a package's launch file and keeps it running. |
| `run` | Starts a package's executable, as `ros2 run` does, and keeps it running. |
| `list_processes` | The programs started: whether they still run, their exit code and their newest output. |
| `stop_process` | Stops a started program and the processes it started, as Ctrl-C does, then forcibly. |

With `--bag-dir=<dir>`, it can record bags there:

| Tool | What it does |
| --- | --- |
| `bag_record` | Records topics with `ros2 bag record`, for a while or until `stop_process` stops it. |
| `bag_info` | The bags in the directory, or what one of them holds. |

Long-running calls report progress, and a client can cancel them: a cancelled `echo` returns what
it received so far, and an action goal still running when its call is cancelled or times out is
cancelled on the action server. A goal that takes longer than a call should, such as a navigation
mission, can be sent with `wait: false`: the call returns a `goal_id` once the goal is accepted, the
goal runs on, and `action_goal_status` (which can wait for it) and `cancel_action_goal` take it from
there.

## Resources

- `ros://graph`: the nodes, topics, services and actions.
- `ros://topic/<name>`, such as `ros://topic/odom`: the newest message on a topic. A client that
  subscribes to it with `resources/subscribe` hears when new messages arrive, at most once a second.

## Prompts

Prompts start an agent on a common task with the tools that fit it:

- `diagnose_node`: find out why a node misbehaves.
- `why_no_messages`: find out why a topic has no messages, or not the expected ones.
- `check_tf`: check the TF tree, and optionally the transform between two frames.
- `robot_health`: an overview of what works and what does not.

Clients that offer completions complete the prompts' node, topic and frame arguments, and the topic
of `ros://topic/<name>`, from the running system.

## Messages as JSON

These calls, which an MCP client made with turtlesim running, send and receive messages, and
show an error:

```text
### echo {"topic": "/turtle1/pose"}
{
  "messages": [
    {"angular_velocity": 0.0, "linear_velocity": 0.0, "theta": 0.0, "x": 5.5444446, "y": 5.5444446}
  ],
  "topic": "/turtle1/pose",
  "type": "turtlesim/msg/Pose"
}
### send_action_goal {"action": "/turtle1/rotate_absolute", "goal": {"theta": 0.0}}
{
  "accepted": true,
  "action": "/turtle1/rotate_absolute",
  "feedback_count": 105,
  "last_feedback": {"remaining": -0.0064},
  "result": {"delta": 1.664},
  "status": "succeeded",
  "type": "turtlesim/action/RotateAbsolute"
}
### publish {"topic": "/turtle1/cmd_vel", "message": {"linear": {"x": "fast"}}}  ERROR
linear.x: expected a number, not "fast"
```

A message is a JSON object with the type's field names. Nested messages are objects and arrays are
JSON arrays; fields left out of a message you send keep their defaults. A
`builtin_interfaces/msg/Time` field, such as `header.stamp`, may be given as `"now"`. NaN and
infinity, which JSON lacks, are the strings `"nan"`, `"inf"` and `"-inf"`.

In messages the server returns, arrays longer than `--max-array` (64 by default; `echo` takes
`max_array` per call) come back as `{"length": n, "head": [the first values]}`, so a camera image
does not flood the agent's context.

When a message does not fit its type, the error names the field, as in the last call above or
`linear.q: geometry_msgs/msg/Vector3 has no such field; its fields are x, y, z`.

`echo` subscribes with a QoS that matches every publisher of the topic: reliable only when all of
them are, and transient-local only when all of them are. `topic_info` shows each side's QoS when
messages do not arrive.

## Options

| Option | Default | Meaning |
| --- | --- | --- |
| `--read-only` | off | Leave out the tools that change the system, and `action_goal_status`. |
| `--allow-launch` | off | Add the tools that start and stop programs (see [Safety](#safety)). |
| `--bag-dir=<dir>` | none | Add `bag_record` and `bag_info`, which record bags into this directory and describe them. |
| `--confirm` | off | Ask the user, through the client, before each call that starts or changes something (see [Safety](#safety)). |
| `--allow=<pattern>` | any name | Let the tools that act touch only matching names; repeatable. |
| `--deny=<pattern>` | none | Never let them touch matching names; repeatable. |
| `--node-name=<name>` | `mcp_ros2` | The server's node name. |
| `--max-array=<n>` | 64 | Shorten longer arrays in returned messages. |
| `--log-buffer=<n>` | 1000 | `/rosout` messages kept for `get_logs`; 0 leaves out `get_logs`. |
| `--discovery-wait=<s>` | 1.5 | Seconds after start that graph queries wait for discovery. |
| `--resource-wait=<s>` | 3 | Seconds a topic resource read waits for a message. |
| `--notify-interval=<s>` | 1 | Least seconds between notices of new messages on a subscribed topic. |
| `--transport=<stdio\|http>` | `stdio` | How clients connect. |
| `--host=<address>` | `127.0.0.1` | HTTP listen address. |
| `--port=<n>` | 9797 | HTTP listen port. |
| `--token=<token>` | `$MCP_ROS2_TOKEN` | Bearer token HTTP clients must send. |
| `--tls-cert=<file>` | none | Serve HTTPS with this PEM certificate chain. |
| `--tls-key=<file>` | none | The PEM private key of `--tls-cert`. |
| `--tls-client-ca=<file>` | none | Require client certificates from this PEM authority; repeatable. |

Discovery fills in the graph a moment after the server starts, so the first graph queries wait
`--discovery-wait` seconds from start; raise it for large graphs, slow networks or a remote Zenoh
router.

Arguments after `--ros-args` go to ROS, such as `--ros-args -r __ns:=/robot1` or
`--ros-args -p use_sim_time:=true`; with simulation time, `"now"` stamps follow `/clock`.

## Over HTTP

With `--transport=http` the server listens for MCP over HTTP instead, on 127.0.0.1:9797 by default.
Listening on another address needs a way to authenticate callers: a bearer token (`--token` or
`MCP_ROS2_TOKEN`), client certificates (`--tls-client-ca`), or both. `--tls-cert` and `--tls-key`
serve HTTPS, so the token does not cross the network in clear text:

```sh
ros2 run mcp_ros2 mcp_ros2 --transport=http --host=0.0.0.0 \
  --tls-cert=server.pem --tls-key=server-key.pem --token="$(cat token.txt)"
```

## Safety

An agent with this server can do what any node on the network can do: drive a robot, call any
service, and change parameters. Start with `--read-only` on real hardware, check the commands the
agent proposes, and keep the robot's own safety layers (velocity limits, emergency stops) in place.

`--allow` and `--deny` limit what the tools that act may touch: the topics `publish` publishes on,
the services `call_service` calls, the actions `send_action_goal` and `cancel_action_goal` use, the
nodes `set_parameters` and `lifecycle_transition` change, and the packages whose programs `launch`,
`run` and `stop_process` start and stop, named as `/<package>`. Patterns are fully qualified ROS
names, in which `*` matches within one part of a name and `**` across parts. A name may be used
when it matches an `--allow` pattern, or none is given, and no `--deny` pattern. Reading is not
limited. For example, to let an agent drive one robot's base and nothing else:

```sh
ros2 run mcp_ros2 mcp_ros2 --allow=/robot1/cmd_vel --allow=/robot1/navigate_to_pose
```

The server's instructions tell the agent the rules, and a call outside them fails with a message
that names them.

`--confirm` has the server ask the user before each call that starts or changes something, such
as "Publish on /cmd_vel (geometry_msgs/msg/Twist)" with the message, through the client's
elicitation form. The call goes ahead only when the user accepts. Stopping a program and cancelling
a goal never wait for an answer. It needs a client that supports elicitation; with others, these
calls fail.

`--allow-launch` lets an agent start programs: a launch file or an executable of an installed
package, by name, with the arguments the agent gives. These can do anything a program can, such as
start drivers and controllers, so the option is off by default and `--read-only` leaves these tools
out even with it; `--allow=/turtlesim`, for example, limits them to one package. A started program
runs in a process group of its own (a job object on Windows), so `stop_process` stops it together
with the nodes it started, and the server stops what is left when it exits.

`--bag-dir` lets an agent record topics into bags in that directory, under plain names such as
`drive_1`; `--read-only` leaves out `bag_record`.

## Troubleshooting

**The agent sees no nodes, or not all of them.** The server joins the ROS network as any node does,
so it needs the system's `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` and discovery settings
(`ROS_AUTOMATIC_DISCOVERY_RANGE`, `ROS_STATIC_PEERS`), and with `rmw_zenoh_cpp` a running Zenoh
router. A client started from a desktop launcher does not have the variables your shell sets, so set
them in the server's command. On a large graph or a slow network, raise `--discovery-wait`.

**A message, service or action type is unknown.** Source the workspace that holds its package in
the server's command (see [Connect an agent](#connect-an-agent)).

**A tool is missing.** `--read-only` leaves out the tools that act; the tools that start programs
need `--allow-launch`, the bag tools `--bag-dir`, and `get_logs` a `--log-buffer` above 0.

**A call is refused.** `--allow` and `--deny` limit what the tools that act may touch, and the error
names the rule. With `--confirm`, a call goes ahead only once you accept it in the client.

**The client cannot start the server.** Run the client's command in a terminal: the server waits
for MCP messages on its standard input and prints errors, such as an unknown option, on standard
error. The [MCP Inspector](https://github.com/modelcontextprotocol/inspector) can call its tools by
hand.

## How it works

The server is one node, spun on a thread of its own. Each tool runs as a coroutine on the MCP side
and waits for the node's thread without blocking other calls. Types come from each interface
package's type support libraries, loaded by name; generic publishers, subscriptions, service clients
and action clients carry the messages, and `rosidl_typesupport_introspection_cpp` layouts convert
them to and from JSON. The server encodes the pictures `view_image`, `view_map` and
`view_point_cloud` return as PNG itself, with zlib.

## License

Apache-2.0
