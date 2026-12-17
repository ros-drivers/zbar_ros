# Zbar ROS

[![Build and Test (humble)](../../actions/workflows/build_and_test_humble.yaml/badge.svg?branch=humble)](../../actions/workflows/build_and_test_humble.yaml?query=branch:humble)
[![Build and Test (iron)](../../actions/workflows/build_and_test_iron.yaml/badge.svg?branch=iron)](../../actions/workflows/build_and_test_iron.yaml?query=branch:iron)
[![Build and Test (jazzy)](../../actions/workflows/build_and_test_jazzy.yaml/badge.svg?branch=jazzy)](../../actions/workflows/build_and_test_jazzy.yaml?query=branch:jazzy)
[![Build and Test (rolling)](../../actions/workflows/build_and_test_rolling.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_rolling.yaml?query=branch:rolling)

Basic ROS 2 wrapper for the zbar (http://zbar.sourceforge.net/) barcode reader library. Reads image stream from `image` topic, and outputs detected barcodes to `barcode` topic. Works with 1D and 2D barcodes.

![Usage](images/usage.gif)

## Installation

### Binary Installation

To perform a binary installation, source your ROS 2 installation, then simply run:

```sh
sudo apt install ros-${ROS_DISTRO}-zbar-ros
```

### Source Installation (Alternative)

Alternatively, you can build from source.

Make sure you are in a ROS 2 workspace.
Clone this repository into your workspace's ``src`` directory by running:

```sh
git clone git@github.com:ros-drivers/zbar_ros.git src/zbar_ros
```

Install the dependencies using rosdep:

```sh
rosdep install --from-paths src --ignore-src -r -y
```

Build the package:

```sh
colcon build
```

## Usage

You have to source your workspace, then run the node. In your workspace, run:

```
source install/local_setup.bash
ros2 run zbar_ros barcode_reader
```

### Topics

Subscriptions:
* `image` (`sensor_msgs/msg/Image`)

Publisher:
* `symbol` (`zbar_ros_interfaces/msg/Symbol`)
* `barcode` (`std_msgs/msg/String`) - **DEPRECATED**


## Debugging the barcode_reader node

To debug whether the node is
* receiving msgs on `image`
* detecting your 1d or 2d QT code
* publishing the result on `barcode`

run with debug logging enabled as below:

```
ros2 run zbar_ros barcode_reader --ros-args --log-level DEBUG
```

This package is a lightweight wrapper around the
[Zbar](http://zbar.sourceforge.net/) barcode processing library. It
provides a node and a nodelet with equivalent interface. The `image`
topic is a lazy subscription that is active only when the `barcode`
topic has a client.

## Node API

### barcode_reader_node

The `barcode_reader_node` listens to image data (camera or otherwise)
on the incoming topic, outputs the contents of any barcodes detected in
the images.

#### Subscribed Topics

- `image`
  ([sensor_msgs/msg/Image](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Image.html)):
  Image input to scan for barcodes.

#### Published Topics

- `barcode`
  ([std_msgs/msg/String](https://docs.ros.org/en/rolling/p/std_msgs/msg/String.html)):
  Barcodes detected in image input.

#### Parameters

- `~throttle_repeated_barcodes` (`double`): Time (s) to throttle any
  repeated barcode scans. If `0.0`, all detected barcodes will be
  output as fast as the node can process the incoming images.

## Nodelet API

Same API as node, available as `zbar_ros/barcode_reader_nodelet`.
