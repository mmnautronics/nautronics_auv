"""Command & Control (K-K) bridge between the vehicle and the Foxglove/Lichtblick UI.

The modules ``geo``, ``plan``, ``monitor`` and ``detection`` are plain Python
(no ROS) so they can be unit-tested anywhere; ``c2_bridge_node`` wraps them.
"""
