## 👋 Overview

The `QRB ROS Camera` is a ROS 2 package to publish images from Qualcomm **GMSL** and **RealSense** cameras. It provides:

- Camera backends as plugins: qmmf, qcarcam and realsense, loaded through [plugin_discovery](https://github.com/qualcomm-qrb-ros/plugin_discovery).
- Platform and customer config select backends; manual selection overrides config.
- Customers can add, reorder, disable, or replace backends.
- Concurrent multiple streams output support.
- Composable ROS node support.
- Zero-copy transport powered by `QRB ROS Transport`.
- NV12 output for QMMF/QCarCam; RGB/BGR, depth and monochrome output for RealSense.
- Optional RealSense motion, pose, metadata, point cloud, image alignment and depth filtering, subject to device capabilities.


<div align="center">
  <img src="./docs/assets/architecture.png" alt="architecture">
</div>

<br>

The `qrb_ros_camera` is a ROS 2 package. It creates an image publisher with qrb_ros_transport for zero-copy transport. It supports node composition, making it possible to improve performance using ROS intra-process communication.

The `qrb_camera` is a C++ library that provides camera APIs to `qrb_ros_camera`. It includes:
- The module `camera_interface`: the camera backend interface (`ICameraBackend`, `ICameraDevice`, camera domain interface 2.0).
- The module `camera_manager`: loads camera backends through [plugin_discovery](https://github.com/qualcomm-qrb-ros/plugin_discovery), manages camera streams and provides shared DMA-buffer ownership helpers.
- The backend `camera_backend_qmmf`: calls QMMF APIs.
- The backend `camera_backend_qcarcam`: calls QCarCam APIs and delivers frames via DMA-heap buffers.
- The backend `camera_backend_realsense`: calls librealsense2 APIs and copies SDK image data into leased DMA-heap buffers for ROS transport.

The manager selects backends through plugin_discovery configuration, without SoC-specific selection logic. The core library and ROS node do not link vendor SDKs; by default, each backend is built only when its SDK is found.

The `qrb_ros_transport` supports Linux DMA-buffer transport and ROS type adaptation. Composed nodes using its adapted types can share buffers without copying; ordinary ROS subscribers remain compatible through message conversion.

## 🔎 Table of contents
  * [APIs](#-apis)
     * [`qrb_ros_camera` APIs](#-qrb_ros_camera-apis)
     * [`qrb_camera` APIs](#-qrb_camera-apis)
  * [Supported targets](#-supported-targets)
  * [Usage](#-usage)
     * [Starting the camera node](#start-the-camera-node)
     * [Select the camera backend](#select-the-camera-backend)
     * [Enable multiple streams](#enable-multiple-streams)
     * [Enable zero copy transport](#enable-zero-copy-transport)
  * [Build from source](#-build-from-source)
  * [License](#-license)

## ⚓ APIs

### 🔹 `qrb_ros_camera` APIs

#### ROS interfaces

<table>
  <tr>
    <th>Interface</th>
    <th>Name</th>
    <th>Type</th>
    <th>Description</th>
  </tr>
  <tr>
    <td>Publisher</td>
    <td>/cam${camera_id}_${stream_name}</td>
    <td>qrb_ros::transport::type::Image</td>
    <td>output image (zero-copy DMA-buf)</td>
  </tr>
  <tr>
    <td></td>
    <td>/cam${camera_id}_${stream_name}_camera_info</td>
    <td>sensor_msgs/msg/CameraInfo</td>
    <td>camera information (per stream)</td>
  </tr>
</table>

RealSense adds topics with the same `/cam${camera_id}_` prefix: `device_info` and `metadata` (`std_msgs/msg/String`), and `${depth_stream}_depth_scale` (`std_msgs/msg/Float64`, metres per depth unit). It publishes static calibration transforms and, when enabled, `accel`/`gyro` (`sensor_msgs/msg/Imu`), pose outputs, `points` (`qrb_ros::transport::type::PointCloud2`), and aligned/filtered images with matching CameraInfo.

Each RealSense stream publishes a frame only when both its SDK frame number and its timestamp advance past the previous published frame of that stream. Repeated or older frames are dropped, and a colored point cloud is dropped when its color frame is not fresh.

#### ROS parameters

<table>
  <tr>
    <th>Name</th>
    <th>Type</th>
    <th>Description</th>
    <th>Node Default Value</th>
  </tr>
  <tr>
    <td>camera_backend</td>
    <td>string</td>
    <td>Backend name: qmmf, qcarcam or realsense. Empty: configured default</td>
    <td>""</td>
  </tr>
  <tr>
    <td>camera_id</td>
    <td>int64</td>
    <td>QMMF camera id, QCarCam inputId, or RealSense enumeration index; also sets the topic prefix</td>
    <td>Required for other backends; 0 for RealSense when unset</td>
  </tr>
  <tr>
    <td>serial_number</td>
    <td>string</td>
    <td>Backend device id (RealSense serial); overrides camera_id for device selection, not topic naming</td>
    <td>""</td>
  </tr>
  <tr>
    <td>stream_size</td>
    <td>int64</td>
    <td>Number of image streams; must match stream_name length</td>
    <td>1</td>
  </tr>
  <tr>
    <td>stream_name</td>
    <td>string[]</td>
    <td>Unique camera stream names</td>
    <td>[] (must be configured)</td>
  </tr>
  <tr>
    <td>${stream_name}.width</td>
    <td>int64</td>
    <td>Image width in pixels</td>
    <td>1920; 640 for RealSense</td>
  </tr>
  <tr>
    <td>${stream_name}.height</td>
    <td>int64</td>
    <td>Image height in pixels</td>
    <td>1080; 480 for RealSense</td>
  </tr>
  <tr>
    <td>${stream_name}.fps</td>
    <td>int64</td>
    <td>Output frame rate (Hz)</td>
    <td>30</td>
  </tr>
  <tr>
    <td>${stream_name}.source / ${stream_name}.format</td>
    <td>string</td>
    <td>RealSense source and encoding; QMMF/QCarCam use fixed nv12</td>
    <td>Source: stream name; format: rgb8 (color), 16UC1 (depth), mono8 (others)</td>
  </tr>
  <tr>
    <td>camera_info_path</td>
    <td>string</td>
    <td>Required calibration YAML for non-RealSense backends; RealSense uses SDK profile intrinsics</td>
    <td>""</td>
  </tr>
  <tr>
    <td>queue_depth</td>
    <td>int64</td>
    <td>Publisher queue depth (1..64)</td>
    <td>50; 4 for RealSense</td>
  </tr>
  <tr>
    <td>buffer_count / dma_heap</td>
    <td>int64 / string</td>
    <td>RealSense image buffer pool size per stream (1..64) and DMA heap path</td>
    <td>8 / /dev/dma_heap/system</td>
  </tr>
</table>

> [!Note]
> These are node defaults. The standard launch file supplies camera_id 0, stream1 at 1280 x 720 / 30 Hz, and the example OX03F10 calibration. The RealSense launch file supplies color and depth at 640 x 480 / 30 Hz. Set profiles and calibration according to the connected device.
>
> `enable_test_node` and `dump` are standard launch arguments, both defaulting to `false`; `dump` is a TestNode parameter, not a CameraNode parameter. TestNode prints fps and latency and is available only with `BUILD_TESTING=ON`.

### 🔹 `qrb_camera` APIs

<table>
  <tr>
    <th>Function</th>
    <th>Parameters</th>
    <th>Description</th>
  </tr>
  <tr>
    <td>int create_camera(uint32_t camera_id, const std::string & backend = "")</td>
    <td>camera_id: the backend's camera id, backend: backend name (empty: the default backend)</td>
    <td>Creates a camera and returns the camera index on success, -1 on failure. No fallback to another backend.</td>
  </tr>
  <tr>
    <td>int create_camera(const std::string & device_id, const std::string & backend = "")</td>
    <td>device_id: opaque backend device id, e.g. RealSense serial; backend: backend name</td>
    <td>Opens the exact device id, not an enumeration index; returns the camera index or -1.</td>
  </tr>
  <tr>
    <td>bool set_camera_parameter(int index, CameraConfigure & param)</td>
    <td>index: camera index, param: camera parameters</td>
    <td>Validates and stores parameters for the next start; returns false while the camera is started or if the configuration is invalid.</td>
  </tr>
  <tr>
    <td>bool start_camera(int index)</td>
    <td>index: camera index</td>
    <td>Starts the camera. Returns true when started successfully.</td>
  </tr>
  <tr>
    <td>void stop_camera(int index)</td>
    <td>index: camera index</td>
    <td>Stops the camera and removes callbacks after a successful stop.</td>
  </tr>
  <tr>
    <td>bool register_callback(int index, ImageCallback image_cb)</td>
    <td>index: camera index, image_cb: callback invoked for each new frame</td>
    <td>Registers the image callback before start. It receives a <code>std::unique_ptr&lt;CameraFrame&gt;</code> per frame.</td>
  </tr>
  <tr>
    <td>bool register_data_callbacks(int index, CameraDataCallbacks callbacks)</td>
    <td>index: camera index, callbacks: motion, pose, metadata, device info, point cloud and error handlers</td>
    <td>Registers non-image callbacks before start; returns false while the camera is started.</td>
  </tr>
  <tr>
    <td>bool destroy_camera(int index)</td>
    <td>index: camera index</td>
    <td>Stops and destroys the camera. Returns true on success.</td>
  </tr>
  <tr>
    <td>std::vector&lt;CameraEntry&gt; list_cameras() const</td>
    <td>-</td>
    <td>Returns cameras reported by loaded backends (backend name, string device id, description).</td>
  </tr>
  <tr>
    <td>int64_t device_now_ns(int index) const</td>
    <td>index: camera index</td>
    <td>Returns the current time of the clock used by the camera's frame timestamps, in ns; -1 for an invalid index.</td>
  </tr>
</table>

> [!Note]
> Configure parameters and register callbacks before starting. A successful stop removes callbacks, so register them again before restarting. Call lifecycle methods serially from a control thread, never from an acquisition callback.
>
> Frames with `buffer_owner` (RealSense) retain their buffer lease while the owner is held; legacy frames without an owner are not guaranteed to remain valid after the callback returns.

## 🎯 Supported targets

<table>
  <tr>
    <th>Development Hardware</th>
    <td>RRD</td>
  </tr>
  <tr>
    <th>GMSL Camera Support</th>
    <td><li>LI-VENUS-OX03F10-96717-120H</li></td>
  </tr>
</table>

The RealSense backend supports devices and stream profiles exposed by librealsense2. Color uses `rgb8`/`bgr8`, depth uses `16UC1`, infrared uses `mono8`/`mono16`, and fisheye/confidence use `mono8`; available streams depend on the device. It also requires access to the USB device and the configured Linux DMA heap.

---

## 🚀 Usage
### Check whether the camera devices have been detected and obtain the corresponding camera_id
The cameras each loaded backend reports are listed in the start-up log of the node:
```bash
[CameraManager]: camera backends (<selection>): <backend> [<device ids>]; default: <backend>
```
For the qcarcam backend, the inputIds can also be found in the system log:
```bash
journalctl -b | grep -i input_
```
For RealSense, the listed device ids are serial numbers. Set `serial_number` to select a specific device; otherwise `camera_id` is its enumeration index. An unknown serial or out-of-range index fails without falling back to another device.

### Start the camera node
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch qrb_ros_camera qrb_ros_camera_launch.py
```

When using this launch script, it will use the default parameters:

```py
parameters=[{
    'camera_backend': '',
    'camera_id': 0,
    'stream_size': 1,
    'stream_name': ['stream1'],
    'stream1.height': 720,
    'stream1.width':  1280,
    'stream1.fps':    30,
    'camera_info_path': os.path.join(
        get_package_share_directory('qrb_ros_camera'),
        'config', 'camera_info_OX03F10_yuv.yaml'),
}]
```

It opens camera `0` on the default backend of the plugin_discovery configuration, with `1` stream, using a resolution of `1280 x 720`, and outputs image at `30` Hz.

You can override defaults via launch arguments:

```bash
ros2 launch qrb_ros_camera qrb_ros_camera_launch.py camera_id:=6 width:=1824 height:=1536 fps:=30
```

The output for these commands:

```bash
[INFO] [launch]: All log files can be found below /home/ubuntu/.ros/log/...
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [component_container-1]: process started with pid [...]
[component_container-1] [INFO] [...] [camera_container]: Load Library: /opt/ros/jazzy/lib/libcamera_node.so
[component_container-1] [INFO] [...] [camera_node]: QRB Camera Node start
[component_container-1] [INFO] [CameraManager]: camera backends (config): qcarcam [6]; default: qcarcam
[component_container-1] [INFO] [CameraManager]: created camera 6 on backend 'qcarcam'
[component_container-1] [INFO] [...] [camera_node]: load camera intrinsic param
[component_container-1] [INFO] [...] [camera_node]: camera 6 on backend 'qcarcam'
[component_container-1] [INFO] [...] [camera_node]: camera clock: ... ros time: ... time offset: ... ns
[component_container-1] [INFO] [CameraManager]: started camera 6 on backend 'qcarcam'
[component_container-1] [INFO] [...] [camera_node]: QRB Camera Node init success
...
```

### Select the camera backend

Backend selection precedence is `camera_backend` > `PLUGIN_DISCOVERY_BACKEND_CAMERA` > plugin_discovery configuration. By default the node uses the first configured backend, with no fallback if it cannot be loaded. The platform configuration comes with the device (`/etc/plugin_discovery/platform.d/camera.config.yaml`); customer configuration in `/etc/plugin_discovery/config.d/` applies afterwards. Check the result with:

```bash
pluginlib-detect -d camera
```

To add, reorder or disable backends, put `NN-camera-<source>.config.yaml` into `/etc/plugin_discovery/config.d/`, for example:

```yaml
domains:
  camera:
    backends: [my_camera]
    disable: [qmmf]
```

`reset: true` replaces the whole list. A customer backend with the same backend name replaces the Qualcomm one. The rules are in `docs/TEMPLATES.md` of plugin_discovery.

To name the backend by hand (only this one is loaded, the configuration is ignored):

```bash
ros2 launch qrb_ros_camera qrb_ros_camera_launch.py camera_backend:=qcarcam camera_id:=6
PLUGIN_DISCOVERY_BACKEND_CAMERA=qcarcam ros2 launch qrb_ros_camera qrb_ros_camera_launch.py camera_id:=6
```

For RealSense, use the dedicated launch file (color and depth enabled by default):

```bash
ros2 launch qrb_ros_camera realsense_launch.py
ros2 launch qrb_ros_camera realsense_launch.py serial_number:=<serial> camera_id:=0
```

This publishes `/cam0_color` and `/cam0_depth` at 640 x 480 / 30 Hz, with SDK calibration and depth scale. Override common `width`, `height`, `fps` or per-stream arguments such as `color_width` and `depth_fps`. Optional features use `enable_accel`, `enable_gyro`, `enable_pose`, `enable_pointcloud`, `pointcloud_color`, `align_to` (`color` or `depth`), and depth filter flags (`depth_spatial_filter`, `depth_temporal_filter`, `depth_hole_filling`). Alignment and colored point clouds require both color and depth streams.

A customer backend implements camera domain interface 2.0:

```cmake
find_package(qrb_camera 4.0 REQUIRED)
add_library(my_camera SHARED my_camera.cpp)       # implements qrb_camera::ICameraBackend
target_link_libraries(my_camera PRIVATE qrb_camera::camera_interface)
plugin_discovery_add_plugin(TARGET my_camera DOMAIN camera NAME camera/MyCamera
  CLASS my::MyCamera BASE qrb_camera::ICameraBackend BACKEND my_camera)
```

Then you can check ROS topics or view image with the topic `/cam${camera_id}_${stream_name}` in RVIZ or RQT.

```bash
ros2 topic list
/cam0_stream1
/cam0_stream1_camera_info
```

### Enable multiple streams

The standard launch file configures one `stream1`. For multiple QMMF/QCarCam streams, set the CameraNode parameters in a custom composable launch description, for example:

```python
parameters=[{
    'camera_id': 0,
    'stream_size': 2,
    'stream_name': ['stream1', 'stream2'],
    'stream1.width': 1280, 'stream1.height': 720, 'stream1.fps': 30,
    'stream2.width': 640,  'stream2.height': 480, 'stream2.fps': 30,
    'camera_info_path': '/path/to/camera_info.yaml',
}]
```

Stream names must be unique and match `stream_size`; simultaneous profiles must be supported by the backend and camera hardware.

The RealSense launch file already enables color and depth. Use `enable_<stream>` to select color, depth, infrared1/2, fisheye1/2 or confidence, for example:

```bash
ros2 launch qrb_ros_camera realsense_launch.py enable_infrared1:=true enable_infrared2:=true
```

### Enable zero copy transport

Composed nodes using `qrb_ros::transport::type::Image` can share DMA buffers through ROS intra-process communication without copying image payloads. Ordinary `sensor_msgs/msg/Image` subscribers use message conversion; composing nodes alone does not make that path zero-copy. RealSense still copies SDK image data into DMA buffers during acquisition.

For detail about this feature, see https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Composition.html

We recommend using `launch` to compose multiple nodes:

```python
def generate_launch_description():
    container = ComposableNodeContainer(
        name='camera_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='qrb_ros_camera',
                plugin='qrb_ros::camera::CameraNode',
                name='camera_node',
                parameters=[{
                    # ...
                }]
            ),
            ComposableNode(
                package='qrb_ros_camera',
                plugin='qrb_ros::camera::TestNode',
                name='test',
                remappings=[
                    ('/image',       '/cam0_stream1'),
                    ('/camera_info', '/cam0_stream1_camera_info'),
                ],
            )
        ],
        output='screen',
    )

    return launch.LaunchDescription([container])
```

> [!Note]
> TestNode exists only in a build with tests (`BUILD_TESTING=ON`). With the shipped launch file, load it with `enable_test_node:=true`.

---

## 👨‍💻 Build from source

```bash
cd <workspace>
./build-utils/ubuntu/build.py --gen-debians --package ros-jazzy-qrb-camera
./build-utils/ubuntu/build.py --gen-debians --package ros-jazzy-qrb-ros-camera
```
Built `.deb` files are output to:
```bash
<workspace>/debian_packages/oss/ros-jazzy-qrb-camera
<workspace>/debian_packages/oss/ros-jazzy-qrb-ros-camera
```

The current Debian packaging builds three packages: `ros-jazzy-qrb-camera` (the interface, manager and DMA ownership helpers), `ros-jazzy-qrb-camera-backend-qmmf` and `ros-jazzy-qrb-camera-backend-qcarcam`. It requires `plugin-discovery` (>= 0.3.0) and both Qualcomm vendor SDKs; it does not define a separate RealSense backend `.deb`.

For a source workspace with `plugin_discovery`, `qrb_ros_transport` and ROS dependencies available, build a RealSense-only configuration with librealsense2 installed:

```bash
cd <workspace>
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to qrb_ros_camera --cmake-args \
  -DQRB_CAMERA_BACKEND_QMMF=OFF \
  -DQRB_CAMERA_BACKEND_QCARCAM=OFF \
  -DQRB_CAMERA_BACKEND_REALSENSE=ON
source install/setup.bash
```

The options `QRB_CAMERA_BACKEND_QMMF`, `QRB_CAMERA_BACKEND_QCARCAM` and `QRB_CAMERA_BACKEND_REALSENSE` accept `AUTO` (default: build if its SDK is found), `ON` (require the SDK), or `OFF`. The core and ROS node require no vendor SDK; the ROS node uses `qrb_camera` 4.x, image/point-cloud transport types, YAML and TF dependencies.

On the device, install `plugin-discovery`, `plugin-discovery-platform-config`, `ros-jazzy-qrb-camera`, the backend packages of the device's camera stack, and `ros-jazzy-qrb-ros-camera`:
```bash
sudo dpkg -i plugin-discovery_*.deb plugin-discovery-platform-config_*.deb
sudo dpkg -i ros-jazzy-qrb-camera_*.deb ros-jazzy-qrb-camera-backend-<backend>_*.deb ros-jazzy-qrb-ros-camera_*.deb
```

> [!Note]
> Install local debs with `dpkg -i`. After `apt install`, needrestart may restart platform services, and on some images the camera service does not come back. If apt is needed, use `NEEDRESTART_MODE=l`.

Check whether the camera devices have been detected and obtain the corresponding camera_id: see [Usage](#-usage).

Run and debug
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch qrb_ros_camera qrb_ros_camera_launch.py camera_id:=<camera_id> width:=<width> height:=<height> fps:=<fps>
```

## 📜 License

Project is licensed under the [BSD-3-Clause](https://spdx.org/licenses/BSD-3-Clause.html) License. See [LICENSE](./LICENSE) for the full license text.
