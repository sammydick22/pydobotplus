<!--
plan:
overview: Reference for driving a Dobot Magician with pydobotplus.
goal: Open the arm, queue a move, and read the serial trail.
audience: Python callers, including agents writing those callers.
contentType: Reference
open questions: The sample target was not run on a physical arm.
-->

# Control a Dobot Magician from Python

`pydobotplus` drives one Dobot Magician over a serial port.
Use this page to open the arm, queue a move, and read each frame.
The method bodies and byte layout live in `pydobotplus/dobotplus.py`.
This page is the caller contract. Read the file when you need a frame.

## Install the driver and the package

Install the [Silicon Labs USB-to-UART driver][silabs] before you open a port.
From a checkout of this repo, install the package in editable mode:

```sh
pip install -e .
```

`pip install pydobotplus` installs whatever release is on PyPI.
This checkout sets version `0.1.4` in `setup.py`.
Stop when `from pydobotplus import Dobot` imports with no error.

[silabs]: https://www.silabs.com/products/development-tools/software/usb-to-uart-bridge-vcp-drivers

## Open the arm and queue a move

Omit `port` and the constructor scans for USB vendor ID (VID) `4292` or `6790`.
`move_to` waits until the arm reports that command’s index.
The sample target is 200 mm, 50 mm, 50 mm on X, Y, and Z.
This change did not run that target on a physical arm.

```python
from pydobotplus import Dobot, CustomPosition

arm = Dobot(verbose=True)
target = CustomPosition(x=200, y=50, z=50)
arm.move_to(position=target)
arm.close()
```

You should see `pydobot: NAME open` before the move, then `pydobot: NAME closed`.
`NAME` is the port name from the serial driver.
Call `close` so the next process can open the same port.

Pass a device name when auto-detect picks the wrong port:

```python
from serial.tools import list_ports
from pydobotplus import Dobot

names = [item.device for item in list_ports.comports()]
arm = Dobot(port=names[0], verbose=True)
```

`names[0]` is the first port the OS listed, so check the list before you trust it.
Stop when `close` returns.

## Read the serial trail

`verbose=True` prints one line per serial event.
`verbose=False` prints none of these lines.
Clearing alarms still logs a warning on the logger named `pydobotplus`.

The trail uses these lines:

- `pydobot: NAME open` after the port opens
- `pydobot: failed to open serial port` when open fails
- `pydobot: >> MESSAGE` before each write
- `pydobot: << MESSAGE` after a framed read
- `pydobot: waiting for command N` when a wait starts
- `pydobot: command N executed` when the index matches
- `pydobot: x:1.0 y:2.0 z:3.0 r:4.0 j1:5.0 j2:6.0 j3:7.0 j4:8.0` after a pose read
- `pydobot: NAME closed` after `close`

`MESSAGE` is `Message.__str__`, uppercase hex in the form `AA AA:LEN:ID:CTRL:PARAMS:CHECKSUM`.
A failed open prints the failure line, then raises `DobotException`.
Stop when a verbose `pose()` prints a `>>` line, a `<<` line, and the pose line.

## Call a method

Names in this section are the public surface.
`PTPMode` is the same enum as `MODE_PTP`.
Import them from `pydobotplus`.

### Open and close the port

The constructor starts the queue, sets the default point-to-point (PTP) speeds, and clears alarms it finds.

Port calls:

- **`Dobot(port=None, verbose=False)`**: Opens the port. `verbose` selects the trail above.
- **`close()`**: Closes the port.

A missing Dobot raises `DobotException` with text `Device not found!`.
A port that does not answer raises `DobotException` with text `No response!`.

### Read the pose

The arm reports Cartesian millimeters and joint angles in degrees.

Pose calls:

- **`get_pose()`**: Returns a `Pose` of `Position(x, y, z, r)` and `Joints(j1, j2, j3, j4)`.
- **`pose()`**: Returns those eight floats in the same order.
- **`Joints.in_radians()`**: Returns a new `Joints` with each angle in radians.

`get_pose` prints the pose line when `verbose` is true.
`pose` calls `get_pose`, so you get that line once.

### Queue a move

`move_to` defaults to `wait=True` and `MODE_PTP.MOVJ_XYZ`.
Classic pydobot defaulted to `wait=False` and `MOVL_XYZ`.
Pass both arguments when you want the classic path.

Motion calls:

- **`move_to(x=None, y=None, z=None, r=0, wait=True, mode=None, position=None)`**: Queues a PTP move and returns the command index.
- **`move_rel(x=0, y=0, z=0, r=0, wait=True)`**: Adds the offsets to the current pose, then calls `move_to`.
- **`speed(velocity=100, acceleration=100)`**: Sets PTP velocity and acceleration, then waits.
- **`home()`**: Queues a home move and returns the command index.
- **`set_home(x, y, z, r=0)`**: Stores the home coordinate.
- **`go_arc(x, y, z, r, cir_x, cir_y, cir_z, cir_r)`**: Queues an arc through the circle point and returns the index.
- **`wait(ms)`**: Queues a delay of `ms` milliseconds and returns the reply. Python does not sleep for `ms`.
- **`wait_for_cmd(cmd_id)`**: Polls until the current index is no longer below `cmd_id`.
- **`jog_x(v)`**, **`jog_y(v)`**, **`jog_z(v)`**, **`jog_r(v)`**: Jog that axis, then wait. Positive and negative `v` pick opposite directions. `0` stops.

`move_to` copies any axis you omit from the current pose.
Pass `position` when you already have a `CustomPosition` or a `Position`.
If `position` is missing and `x`, `y`, and `z` are all missing, `move_to` raises `ValueError`.
The original notes mark `r` on `CustomPosition` unused by the Magician. The call still sends the value you set.

`wait=True` returns after the arm’s current index equals the queued index.
`wait=False` returns after the arm accepts the command.

`MODE_PTP` values, with the default first:

- `MOVJ_XYZ` (`1`): joint move in Cartesian coordinates. This is the default.
- `MOVL_XYZ` (`2`): linear move in Cartesian coordinates.
- `JUMP_XYZ` (`0`): jump in Cartesian coordinates.
- `JUMP_ANGLE` (`3`), `MOVJ_ANGLE` (`4`), `MOVL_ANGLE` (`5`): the same styles in joint angles.
- `MOVJ_INC` (`6`), `MOVL_INC` (`7`), `MOVJ_XYZ_INC` (`8`), `JUMP_MOVL_XYZ` (`9`): incremental and jump-linear modes.

Leave `mode` unset unless you chose one of those values.

### Run the end effector

End effector calls:

- **`suck(enable)`**: Sets the suction cup and returns the command index.
- **`grip(enable)`**: Sets the gripper and returns the command index.
- **`laze(power=0, enable=False)`**: Sets the laser and returns the command index. The method name is `laze`. `power` runs from `0` to `255`.
- **`engrave(image, pixel_size, low=0.0, high=40.0, velocity=5, acceleration=5, actual_acceleration=5)`**: Engraves from the current pose. `image` must provide `astype`, `min`, and `max`, as a NumPy array does. Pixels scale into `low` to `high`.

### Read and write IO

Extended input/output (EIO) and multipurpose IO both use protocol id `131`.
`set_io` uses a different control byte, and it waits until the index catches up.

Input and output calls:

- **`get_eio(address)`**: Reads the EIO level and returns the reply `Message`, not an int.
- **`set_eio(address, level)`**: Writes `level` and returns the reply `Message`.
- **`set_io(address, state)`**: Sets multipurpose IO. `address` must be from `1` to `22`, or the call raises `DobotException`.
- **`set_hht_trig_output(state)`**: Sets the handheld teaching (HHT) trigger output.
- **`get_hht_trig_output()`**: Returns that output as a bool.

### Read sensors

`Dobot` defines `PORT_GP1` (`0`), `PORT_GP2` (`1`), `PORT_GP4` (`2`), and `PORT_GP5` (`3`).

Sensor calls:

- **`set_color(enable=True, port=PORT_GP2, version=1)`**: Enables the color sensor and returns the command index. The method name is `set_color`.
- **`get_color(port=PORT_GP2, version=1)`**: Returns `[red, green, blue]` as three booleans.
- **`set_ir(enable=True, port=PORT_GP4)`**: Enables the infrared (IR) sensor and returns the command index.
- **`get_ir(port=PORT_GP4)`**: Returns the IR state as a bool.

A comment in `set_color` maps `version` `0` to sensor version 1 and `1` to sensor version 2.
The default argument is `1`.

### Run the conveyor

Conveyor calls:

- **`conveyor_belt(speed, direction=1, interface=0)`**: Sets belt speed. `speed` must be from `0.0` to `1.0`. `direction` must be `1` or `-1`. Other values raise `DobotException`.
- **`conveyor_belt_distance(speed_mm_per_sec, distance_mm, direction=1, interface=0)`**: Moves a distance and returns the command index. `speed_mm_per_sec` above `100` raises `DobotException`.

`interface` `0` or `1` selects the stepper port.

### Read alarms

Alarm calls:

- **`get_alarms()`**: Returns a set of `Alarm` members that are currently set.
- **`clear_alarms()`**: Clears the alarm state.
- **`DobotException`**: The error for a missing device, a dead port, a bad argument, or no reply.

`Alarm` member names are the enum in `pydobotplus/dobotplus.py`.
On init, a non-empty alarm set is logged and then cleared.
