^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mcp_ros2
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Debian package builds, such as the ROS build farm's, require the installed MCP C++ SDK.

0.1.1 (2026-12-15)
------------------
* Uses the MCP C++ SDK 0.5.0.

0.1.0 (2026-12-05)
------------------
* An MCP server for ROS 2: list the graph, read and publish messages, call services, send and follow
  action goals, read and set parameters, and look up transforms, for any installed interface type.
* Camera images, maps and point clouds as images.
* Logs from ``/rosout``, lifecycle states and transitions, parameter descriptions, a list of
  interface types, and several topics or a time window in ``echo``.
* With ``--allow-launch``, tools that start launch files and executables and stop them.
* ``doctor``, which looks for common problems across the graph, transforms, lifecycle states,
  diagnostics and logs, and ``get_diagnostics``, ``tf_tree`` and ``view_graph``.
* With ``--bag-dir``, ``bag_record`` and ``bag_info``, which record topics into bags and describe
  them.
* ``--confirm``, which asks the user before each call that starts or changes something.
* Prompts for common checks, and completions of node, topic and frame names.
* A Docker demo with MoveIt's Panda arm, to try the server from any MCP client without installing ROS.
