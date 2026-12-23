# ROS 2 C++ 桌面棋盘格标定功能包

适用：Ubuntu 22.04、ROS 2 Humble、OpenCV 4、C++17。固定相机（眼在手外），桌面平面定位。完全不依赖机器人型号、控制器、MoveIt 或机械臂 TF。

## 1. 实验原理及坐标约定

本功能包只完成相机与棋盘格的标定。机器人用户坐标系由机器人原厂标定工具建立，不属于本包。
默认棋盘格为 A4 纸上的 10×7 个方格，9×6 个内角点，方格边长 25 mm。打印选择实际大小/100%，实测相邻角点距离，不是 A4 纸边长。默认内角点区域 200×125 mm。

在四个最外侧的**内角点**中选定 O；+X 沿 9 个角点的长方向，+Y 沿 6 个角点的短方向；+Z 按右手定则确定。由于普通棋盘格对称，OpenCV 角点序号可能随相机视角改变。因此每次 inspect 都必须看标号图、确认物理原点。建议在棋盘格外的白边作永久记号，且不遮挡方格。若机器人要求 Z 向上，请选择图中 +X、+Y 的右手叉积朝上的原点。机器人侧建立同样的 O、+X、+Y（并考虑纸厚），坐标值即可直接对应；本包不发送任何机器人运动指令。

已知相机内参 K、畸变 D 后，对图像原始像素去畸变，再拟合单应矩阵 H：

    [X'; Y'; w] = H [u_corrected; v_corrected; 1]
    X = X'/w, Y = Y'/w, Z = 0

X、Y 使用米。标定文件也记录 solvePnP 求得的旋转 R 和平移 t，其方向为：
    P_camera = R_camera_from_board * P_board + t_camera_from_board

相机坐标系为 ROS 光学坐标系（右、下、前）。H 用于桌面坐标转换；R、t 为外参参考，不直接发布 TF，以免与机器人原厂用户坐标系冲突。相机和棋盘格必须固定在同一实验布置上。

## 2. 安装与编译

前提：虚拟机已经安装 ROS 2 Humble。如没有，请先依官方文档安装：
https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

在虚拟机终端执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y build-essential python3-colcon-common-extensions \
  libopencv-dev ros-humble-cv-bridge ros-humble-std-srvs \
  ros-humble-rosidl-default-generators ros-humble-rqt-image-view \
  ros-humble-camera-calibration
mkdir -p ~/ros2_ws/src
```

将 ZIP 解压得到的 table_calibration 文件夹复制到 ~/ros2_ws/src/，确保 package.xml
位于 ~/ros2_ws/src/table_calibration/package.xml。随后：

```bash
cd ~/ros2_ws
colcon build --packages-select table_calibration --symlink-install
source install/setup.bash
colcon test --packages-select table_calibration
colcon test-result --verbose
```

以下每个新终端均执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

## 3. 实验 A：模拟相机，先验证流程（建议 10 分钟）

终端 1：

```bash
ros2 run table_calibration demo_camera
```

终端 2：

```bash
ros2 run table_calibration table_calibrator --ros-args -p output_dir:=/tmp/table_demo -p overwrite:=true
```

终端 3（查看调试图；选择 /table_calibration/debug_image；也可直接打开输出 PNG）：

```bash
ros2 run rqt_image_view rqt_image_view
```

终端 4：

```bash
ros2 service call /table_calibration/inspect std_srvs/srv/Trigger "{}"
```

打开 /tmp/table_demo/board_inspection.png，找到图像左上方内角点的标号，假设为 0（必须实际看标号；若为其他数字则替换命令中的 origin_corner）。

```bash
ros2 service call /table_calibration/calibrate table_calibration/srv/CalibrateBoard "{origin_corner: 0}"
```

查看 /tmp/table_demo/board_calibrated.png，确认 O、+X、+Y；检查返回 success 和误差。
随后启动映射节点：

```bash
ros2 run table_calibration pixel_mapper --ros-args -p calibration_file:=/tmp/table_demo/calibration.yaml
```

另一个终端测试：

```bash
ros2 service call /table_calibration/pixel_to_board table_calibration/srv/PixelToBoard "{image_header: {frame_id: demo_camera_optical_frame}, image_width: 800, image_height: 600, u: 400.0, v: 270.0}"
```

如果采用模拟图左上侧内角点作原点，预期 X≈0.100 m，Y≈0.050 m，Z=0。
实际角点检测有亚像素偏差；若选择其他原点，XY 数值按轴翻转。

**快速独立测试**：不运行 demo_camera 或 table_calibrator，直接使用自带的理论模拟标定文件：

```bash
ros2 run table_calibration pixel_mapper --ros-args -p calibration_file:="$(ros2 pkg prefix --share table_calibration)/demo/calibration.yaml"
```

再调用同一个服务，预期精确到浮点误差：0.1、0.05、0。不要将模拟标定文件用于真实相机。

## 4. 实验 B：真实相机标定（建议 20 分钟）

1. 使用虚拟机 USB 透传将真实 USB 相机连接给 Ubuntu，启动已有 ROS 2 驱动。不同相机有不同启动命令。
2. 固定相机位置及镜头焦距，将棋盘格平铺在桌面。图像需要看到所有内角点，避免过曝、遮挡、反光。
3. 查看相机话题：

```bash
ros2 topic list
ros2 topic info /camera/image_raw
ros2 topic echo /camera/camera_info --once
```

默认使用 /camera/image_raw 和 /camera/camera_info。如果驱动名称不同，请用参数替换。CameraInfo 必须对应**原始图像**，K、D 有效、分辨率一致、frame_id 一致；仅支持普通针孔模型 plumb_bob / rational_polynomial，不支持 fisheye/equidistant，也不支持裁剪和 binning。不得把已校正图像再重复去畸变。

若相机内参尚未标定，先使用 ROS 2 camera_calibration 工具：
https://docs.ros.org/en/humble/p/camera_calibration/

```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

采集棋盘格多个位置和倾斜角度，完成内参标定，并按具体驱动的方法加载该相机的内参文件，使 camera_info 发布有效 K/D。内参标定是单独的一步；本功能包不估计内参。

4. 启动标定节点：

```bash
ros2 run table_calibration table_calibrator --ros-args \
  -p image_topic:=/camera/image_raw \
  -p camera_info_topic:=/camera/camera_info \
  -p cols:=9 -p rows:=6 -p square_size_m:=0.025 \
  -p output_dir:="$HOME/table_calibration_result"
```

5. 使用实验 A 的 inspect 服务拍照，打开 ~/table_calibration_result/board_inspection.png，选定与机器人用户坐标系一致的物理内角点原点。
6. 调 calibrate 服务，查看 ~/table_calibration_result/board_calibrated.png，确认箭头方向。每个小组保存自己的 calibration.yaml。
7. 退出标定节点，启动映射节点：

```bash
ros2 run table_calibration pixel_mapper --ros-args \
  -p calibration_file:="$HOME/table_calibration_result/calibration.yaml"
```

8. 通过 pixel_to_board 服务传入真实图像的 frame_id、宽高和像素。未检测到棋盘格、图像尺寸不一致或像素超出区域时返回 success=false。不得在失败时使用默认坐标。

**无内参临时课堂模式**：在标定节点启动时追加 `-p use_camera_info:=false`。这仅拟合原图像的近似平面映射，不计算真实 R/t，无法消除镜头畸变。只适用于教学演示；真实定位建议先做内参标定。

## 5. 与 YOLO ROS 2 C++ 节点连接

YOLO 节点检测出目标点后，使用原始图像上的像素坐标发送请求（不是 640×640 letterbox 坐标；先还原缩放和 padding）。服务响应 geometry_msgs/PointStamped 的坐标单位为 m。

```cpp
#include <table_calibration/srv/pixel_to_board.hpp>
using PixelToBoard = table_calibration::srv::PixelToBoard;

// 在已有 ROS 2 Node 中创建客户端。
auto client = create_client<PixelToBoard>(
    "/table_calibration/pixel_to_board");
// 在检测结果回调中，image 是产生该检测的原始 Image 消息。
auto request = std::make_shared<PixelToBoard::Request>();
request->image_header = image->header;
request->image_width = image->width;
request->image_height = image->height;
request->u = u_raw;
request->v = v_raw;
if (client->service_is_ready()) {
  client->async_send_request(request, [this](rclcpp::Client<PixelToBoard>::SharedFuture f){
    auto result = f.get();
    if (!result->success) {
      RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
      return;
    }
    auto p = result->board_point.point;
    RCLCPP_INFO(get_logger(), "table X=%.4f Y=%.4f m", p.x, p.y);
  });
}
```

上述是接入现有 Node 的片段，不是独立可编译程序。调用方 package.xml 加入
`<depend>table_calibration</depend>`（XML 标签），CMakeLists.txt 添加
`find_package(table_calibration REQUIRED)` 与
`ament_target_dependencies(你的目标 rclcpp table_calibration)`。

### 注意

- 映射的是图像射线与棋盘格平面的交点，并非任意三维物体的真实中心。
- 若检测框中心对应物体顶面而非桌面，存在高度造成的视差误差；较高物体应使用桌面接触点或独立深度/高度信息。不要把任意检测框中心直接当抓取位姿。
- 默认有效区为棋盘格最外内角点矩形，附 1 mm 数值容差。可以用 mapper 参数 max_extrapolation_m 增加区域，但外推精度未验证，必须实测。若需要更大桌面范围，优先使用更大标定板或独立测试点。
- 相机、镜头、图像分辨率、棋盘格/桌面对应关系变化后必须重新标定。映射节点不会自动重新加载 YAML。
- 机器人用户坐标系请按标定图设定相同 O、+X、+Y；如果机器人显示 mm，则 ROS m×1000。Z=0 代表标定板平面；它不是机械臂的目标高度。
- 误差是参与拟合角点的残差，并非独立精度指标。请在桌面选多个未参与计算的已知物理位置测量其 XY 并对比结果。实际机械臂运动前，须独立核对坐标、工作空间、安全高度和方向。

## 6. 参数及接口

| 节点 | 参数 | 默认 |
|---|---|---|
| table_calibrator | image_topic | /camera/image_raw |
| table_calibrator | camera_info_topic | /camera/camera_info |
| table_calibrator | cols, rows | 9, 6（内角点）|
| table_calibrator | square_size_m | 0.025 |
| table_calibrator | board_frame | table_frame |
| table_calibrator | use_camera_info | true |
| table_calibrator | output_dir | /tmp/table_calibration |
| table_calibrator | overwrite | false |
| table_calibrator | max_rms_mm, max_corner_error_mm | 2.0, 4.0 |
| pixel_mapper | calibration_file | /tmp/table_calibration/calibration.yaml |
| pixel_mapper | max_extrapolation_m | 0.0 |

所有参数均在节点启动时读取，修改后需重启。

| ROS 接口 | 类型 | 功能 |
|---|---|---|
| /table_calibration/inspect | std_srvs/srv/Trigger | 冻结最近图像、检测角点、生成编号图 |
| /table_calibration/calibrate | table_calibration/srv/CalibrateBoard | 选择原点、拟合 H、计算外参、保存 |
| /table_calibration/debug_image | sensor_msgs/msg/Image | 角点编号或轴向图 |
| /table_calibration/pixel_to_board | table_calibration/srv/PixelToBoard | 原始像素转换为板坐标 |

## 7. 交付与验证

独立 C++ 投影测试通过，涵盖模拟映射、非法输入、边界和四种原点。开发环境没有 ROS 2 Humble 和 OpenCV C++ 开发库，因此尚未执行 colcon 构建或连接实际相机测试。下一步在虚拟机中按实验 A 验证 ROS 接口，再执行实验 B。

参考：OpenCV calib3d https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html
ROS 2 Humble https://docs.ros.org/en/humble/
