# AUV Interfaces (auv_interfaces)

The `auv_interfaces` package defines the custom ROS 2 messages (`.msg`) and services (`.srv`) used throughout the Nautronics AUV project.

## Overview

This package ensures consistent communication types between different nodes, such as the control system, vision stack, and hardware drivers.

## Usage

To use these interfaces in your Python node:

```python
from auv_interfaces.msg import CustomMessage
from auv_interfaces.srv import CustomService
```

Ensure that your `package.xml` depends on `auv_interfaces`:

```xml
<depend>auv_interfaces</depend>
```

## Command & Control (K-K) interfaces

Used by [`auv_c2`](../auv_c2/README.md) and its Foxglove/Lichtblick panels
(TEKNOFEST 2027 Advanced Category, spec 7.2.3). All coordinates are WGS84
degrees; headings are compass degrees (0 = north, clockwise).

| Interface | Purpose |
|---|---|
| `msg/GeoWaypoint` | named lat/lon point (route point, start, finish) |
| `msg/MissionSquare` | Kare 1 / Kare 2: centre, side length, rotation |
| `msg/MissionPlan` | route + squares + start + finish, uploaded before the start |
| `msg/MissionStatus` | mission state, timer, square/surface/finish checklist |
| `msg/MissionEvent`, `msg/MissionEventLog` | timestamped event log (square entry, surfacing, detection, ...) |
| `msg/VehicleTelemetry` | vehicle-estimated position, heading, altitude, depth, speed |
| `msg/GeoTrail` | track since the start; `frozen` after the finish point |
| `msg/TargetDetection` | detection snapshot (JPEG) + bbox + time + estimated position + square |
| `srv/UploadMission` | upload a `MissionPlan`; refused while the mission runs |
