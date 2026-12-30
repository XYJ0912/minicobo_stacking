# MiniCobo 四方块堆叠 ROS 2 协作工作空间

> 堆叠顺序（由下到上）：`QR` → `ARM` → `CHIP` → `LOGO`  
> 详细分工与接口定义见 [docs/开发手册.md](docs/开发手册.md)。

## 目录结构

```text
minicobo_stacking/
├── docs/开发手册.md             # 四人分工与 ROS 2 接口手册
├── records/                     # 九格定位、抓放明细、模拟考核 CSV 模板
├── scripts/
│   ├── fix_jaka_gazebo.py       # ROS 2 Humble + Gazebo Classic 兼容性补丁
│   └── check_integration.py     # A/B/C/D 现场联调一键体检脚本
└── src/
    ├── stacking_interfaces/     # 全组共用消息与 Action 定义（修改前须群内同步）
    ├── stacking_manager/        # D（调度）：7 状态机、固定点模式、Mock 仿真与总 launch
    ├── robot_control/           # C（控制）：PickPlace 动作服务端核心与仿真测试包
    ├── yolo_detector/           # 课程 6.1 YOLO 检测基础包（A 参考/扩展）
    ├── table_calibration/       # 课程 6.3 桌面标定基础包（B 参考/扩展）
    └── jaka_ros2/               # Git Submodule：JAKA 官方 ROS 2 仓库（C 机械臂驱动）
```

## 首次拉取与编译（ROS 2 Humble）

```bash
# 1. 克隆仓库及 jaka_ros2 子模块
git clone --recursive <你的仓库地址> minicobo_stacking
cd minicobo_stacking

# 如果已经普通 clone，补拉子模块：
# git submodule update --init --recursive

# 2. 为 jaka_ros2 应用 Gazebo/真机兼容性补丁（仅需执行一次）
python3 scripts/fix_jaka_gazebo.py

# 3. 编译工作空间
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> 仅修改单个业务包时，可快速增量编译，例如：
> `colcon build --symlink-install --packages-select stacking_manager`

## 角色 D 离线模拟运行

```bash
# 终端 1：启动 Mock B+C 与 D（默认在 INIT 待命，不自动运动）
ros2 launch stacking_manager mock_sim.launch.py scenario:=no_pick_then_ok round_id:=R01

# 终端 2：查看状态并手动触发开始
ros2 topic echo /stacking_manager/status
ros2 service call /stacking_manager/start std_srvs/srv/Trigger "{}"
```

支持场景：`normal` | `no_pick_then_ok` | `dropped` | `occlusion` | `unstable_stack`。  
与 C 联调 M1/M2 固定点堆叠时切换 `mode:=fixed`：
```bash
# 三个终端先统一隔离域（robot_control 模拟服务端要求 domain 63 + localhost）
export ROS_DOMAIN_ID=63 ROS_LOCALHOST_ONLY=1

# 终端 1：启动 C 的模拟服务端（或真机控制节点）
ros2 run robot_control c_server

# 终端 2：启动 D（对齐 C 默认模拟参数 C_MOCK_01 与 place_y_m=0.055）
ros2 run stacking_manager stacking_manager_node --ros-args \
  --params-file src/stacking_manager/config/stacking_params.yaml \
  -p mode:=fixed -p calibration_id:=C_MOCK_01 -p place_y_m:=0.055 -p round_id:=M2_01

# 终端 3：一键接口体检后手动触发开始
python3 scripts/check_integration.py --mode fixed --calibration-id C_MOCK_01
ros2 service call /stacking_manager/start std_srvs/srv/Trigger "{}"
```

## 团队协作约定

- **`main` 分支**：保持随时可编译通过；每个里程碑（M0–M5）打 Tag。
- **个人分支**：`feat/a-vision`、`feat/b-localization`、`feat/c-control`、`feat/d-manager`，自测通过后合并回 `main`。
- **公共接口**：`src/stacking_interfaces` 修改前需全组确认，合并后全员执行 `git pull && colcon build --packages-select stacking_interfaces`。
- **不提交产物**：`build/`、`install/`、`log/`、`.pt`/`.onnx` 大权重、临时 `stacking_logs/` 已在 `.gitignore` 中忽略。
