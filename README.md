# Pan Tilt Firmware

This repository contains the firmware that is intended to be used with the pan-tilt assembly of the Mobile Manipulation
Platform (MMP).

## 1 Getting Started

This repository and all of its submodules can be cloned with the following command:

`git clone --recurse-submodules git@git-st.inf.tu-dresden.de:robotics/mmp/pan_tilt_firmware.git`

### 1.1 Submodules

This repository uses the following repos as submodules:

## [dxl_msgs](https://git-st.inf.tu-dresden.de/robotics/mmp/dxl_msgs)

This repository contains ROS message types that are used by this repo and other components of the project.

## [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio)

This repository contains a version of micro-ROS that is compatible with PlatformIO (and therefore with this project). It
is included as a library dependency.

### 1.2 Additional Software Dependencies

This repository is provided as a PlatformIO project, which means it is necessary to have PlatformIO installed on your
system in order to use it. Installation instructions can be found [here](https://platformio.org/install/integration).
This repository was developed with PlatformIO Core and the PlatformIO plugin for CLion (which also needs to be
installed), but you should be able to use it with the PlatformIO IDE or a plugin for a different IDE if you prefer.

In addition to PlatformIO, the following two Arduino libraries are used by this project:

* Dynamixel2Arduino
* DynamixelShield

These libraries are included as dependencies in the `platformio.ini` file, so they don't need to be installed
separately. They will be included when the repo is built.

## 2 Setup

This project provides firmware that can be used to control Dynamixel motors. The firmware controller contains a
subscriber that moves a Dynamixel motor when a message is received on the `/dynamixel_cmd` topic. The default operating
mode of the motors is position-based, and the corresponding ROS node located in the
[pan_tilt_controller](https://git-st.inf.tu-dresden.de/robotics/mmp/pan_tilt_controller) repo expects the motors to be
set to that mode. Technically, it is possible to set the motors to different operating modes by sending a request to the
`/operating_mode` service, but the aforementioned `pan_tilt_controller` is not currently compatible with other operating
modes.

### 2.1 Hardware
The use of this firmware requires the following pieces of hardware:

* An Arduino board with an MKR series form factor, or an Arduino Uno.
* A compatible DynamixelShield. If you are using an MKR series Arduino board, this will be a
  [DYNAMIXEL Shield MKR](https://emanual.robotis.com/docs/en/parts/interface/mkr_shield/). Otherwise, you will need a
  regular [DYNAMIXEL Shield](https://emanual.robotis.com/docs/en/parts/interface/dynamixel_shield/).
* A Dynamixel motor, such as the XL330 or XL430. This project was developed with two XL430s.

Additional information on the necessary components, including how to assemble them, can be found
[here](https://emanual.robotis.com/docs/en/dxl/dxl-quick-start-guide/#dynamixelshield) and
[here](https://emanual.robotis.com/docs/en/reference/dxl-selection-guide/#dynamixel-shields).

### 2.2 Opening and Building the Project

If you are using the PlatformIO plugin for CLion, you can open the project with the following steps:

* Select `File | Open`
* Select the `platformio.ini` file that is located in the root of this project
* Click `Open as Project`

Once the project has been loaded, it can be built by clicking the hammer icon at the top right in CLion.
Alternatively, the PlatformIO toolbar on the right side of the CLion window provides this action and several other
options.

## 3 Flashing

After the environment has been set up, you are ready to flash the firmware onto the board. Connect the Arduino board to
your machine via micro USB and flash a sketch onto it with the `Upload` button in the PlatformIO toolbar in CLion.

## 4 Running

After flashing the sketch, `cd` into the workspace where you set up micro-ROS (probably
[mmp_ros2_ws](https://git-st.inf.tu-dresden.de/robotics/mmp/mmp_ros2_ws)) and run the micro-ROS agent with the following
command:

```
cd <YOUR_WORKSPACE>
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

This command will start the micro-ROS agent, which is responsible for handling communication between the microcontroller
and the host system.

Please be aware of the following two points regarding the micro-ROS agent:

1. Make sure the micro-ROS agent is **not** running whenever you want to re-upload the firmware. These two
functions use the same serial port, so only one of them can be active at a time.
2. After you start the micro-ROS agent, it might be necessary to disconnect and then reconnect the Arduino to your
computer in order to start the micro-ROS node. If the node has started successfully, messages will be logged to the
terminal indicating that the necessary publisher, subscriber, and so on have been created.

At this point, you can either send messages directly to the firmware using the ROS 2 CLI, or you can start the
`pan_tilt_controller` to control the motors. For information on the latter option, see the README of the
`pan_tilt_controller` repository.

To communicate directly with the firmware, open another terminal and source the environment with the following commands:

```
source /opt/ros/$ROS_DISTRO/setup.bash
source install/local_setup.bash
```

From this terminal, you can now run nodes and send commands to the micro-ROS node that is running on the Arduino.
Below are some examples:

Sending commands:

```
ros2 topic pub -1 /dynamixel_cmd dxl_pos_msgs/msg/DynamixelCmd "{id: [1, 2], position: [90.0, 151.0], velocity: [0.0, 0.0], current: [3.0, 3.0]}"
ros2 topic pub -1 /dynamixel_cmd dxl_pos_msgs/msg/DynamixelCmd "{id: [1, 2], position: [45.0, 151.0], velocity: [0.0, 0.0], current: [3.0, 3.0]}"
```

Changing the operating mode:

```shell
ros2 service call /operating_mode dxl_pos_msgs/srv/OpMode "{mode: 3}"
```
