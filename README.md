# 四旋翼无人机预设性能轨迹跟踪控制

基于障碍 Lyapunov 函数与自适应补偿的四旋翼无人机预设性能轨迹跟踪控制。项目包含报告 LaTeX 源码、MATLAB 数值仿真、PX4/Gazebo/ROS 2 软件在环（SITL）控制节点以及四次飞行的原始日志。

完整技术报告见 [report.pdf](report.pdf)（33 页）。报告正文不再设置 MATLAB 和 PX4 SITL 代码附录，完整实现说明移至本文档与 `docs/reproduction.md`。

## 方法概要

- **等效模型**：将推力效率变化写成乘性不确定项，将重力补偿偏差、姿态残差和风扰写成加性不确定项，得到
  \[
  \dot p_i=v_i,\qquad \dot v_i=g_i(t)u_i+d_i(t).
  \]
- **位置外环**：采用障碍 Lyapunov 预设性能控制（BLF-PPC），约束归一化跟踪误差 \(|\xi_i|<1\)。
- **速度内环**：在未知时变增益 \(0<\underline g_i\le g_i(t)\) 下，用 \(\operatorname{sgn}\) 鲁棒项和自适应参数 \(\hat b_i\) 补偿扰动上界。
- **策略对照**：同一章中比较鲁棒阻尼补偿、常值增益参数吸收和有限时间速度内环扩展，并明确各自的适用条件。
- **理想结论与工程实现分离**：主定理针对无饱和、无内环滞后、无投影的实现；工程版本加入 \(\tanh\) 连续化、加速度/推力/倾角约束和投影，只给出基于残差的 UUB 解释。
- **有限时间结论**只适用于速度内环，不外推到完整位置—速度级联系统。

## 仓库结构

```text
.
├── main.tex                 # 报告主文件（摘要、目录、版式）
├── sections/                # 前言、建模、控制器、稳定性、仿真、SITL、结论
├── figures/                 # MATLAB 导出的 SVG 图
├── simulation/              # MATLAB 脚本、公共仿真函数和计算结果
├── sitl/
│   ├── quad_ppc/            # ROS 2 控制节点包
│   ├── data/                # 四次 SITL 飞行的 CSV/JSON 原始日志
│   ├── set_px4_params.py    # PX4 参数设置
│   └── gcs_heartbeat.py     # 地面站心跳
├── docs/reproduction.md      # MATLAB/PX4 SITL 复现、参数与四次飞行命令
├── LICENSE                  # MIT License
├── tools/inkscape-wrapper.py
├── report.pdf               # 去除个人信息后重新编译的报告
└── README.md
```

## 编译报告

需要 XeLaTeX、`ctex`、`svg` 宏包和 Python 的 `cairosvg`。在仓库根目录执行：

```bash
xelatex --shell-escape main.tex
xelatex --shell-escape main.tex
```

生成的 PDF 为 `main.pdf`。仓库中的 [report.pdf](report.pdf) 是排版完成的版本；如需重新提交，可按 `main.tex` 封面预留字段填写个人信息后编译。

## 复现 MATLAB 仿真

在 MATLAB 中进入 `simulation/`：

```bash
cd simulation
matlab -batch "sim_main_ppc"
matlab -batch "sim_chatter_sensitivity"
matlab -batch "sim_scalar_methods"
matlab -batch "sim_sitl_plots"
```

- `sim_main_ppc.m` 同时运行理论条件验证（理想符号、无饱和、无内环滞后，60 s）和工程化实现（`tanh` 连续化、一阶内环滞后、限幅，30 s）。
- `sim_chatter_sensitivity.m` 生成边界层宽度、采样步长和自适应滤波的诊断结果。
- `sim_ppc_case.m` 是公共仿真函数。
- `sim_scalar_methods.m` 生成鲁棒阻尼、常值增益参数吸收与自适应上界估计的标量对比。
- `sim_sitl_plots.m` 读取 `../sitl/data/`，生成统一 0–20 s / 0–30 s 窗口的 SITL 指标和图。

脚本会覆盖 `figures/` 中对应的 SVG 和 `simulation/` 中的 `.mat` 结果文件。

## 复现 PX4 SITL

详见报告第 6 节、`docs/reproduction.md` 和 `sitl/` 下的节点与日志。简要流程：

```bash
# 1. 启动 PX4 与 Gazebo
cd ~/PX4-1.18
HEADLESS=1 PX4_SIM_MODEL=gz_x500 PX4_SIMULATOR=gz ./build/px4_sitl_default/bin/px4

# 2. 另一个终端启动 uXRCE-DDS Agent 和地面站心跳
MicroXRCEAgent udp4 -p 8888
python3 sitl/gcs_heartbeat.py

# 3. 设置 PX4 参数
python3 sitl/set_px4_params.py

# 4. 编译并运行控制节点
source /opt/ros/humble/setup.bash
colcon build --packages-select quad_ppc --symlink-install
source install/setup.bash
ros2 run quad_ppc ppc_quad_node --ros-args -p controller:=ppc -p run_id:=ppc_gain_ramp
```

`quad_ppc` 包需要复制或软链到 ROS 2 工作区的 `src/` 下再编译。具体参数、话题和四次运行命令见 `docs/reproduction.md`。

## 验证口径与边界

- **MATLAB 理论条件验证**：\(\operatorname{sgn}\)、无饱和、无内环滞后，60 s；工程化实现为 \(\tanh\)、\(\varepsilon=0.05\)、约 0.06 s 内环滞后、\(\pm 8\,\mathrm{m/s^2}\) 加速度限幅。
- **SITL 激励**：20% 工况是**等效推力指令比例缩放**，不是 Gazebo 中的电机或螺旋桨故障注入。
- **SITL 数据**：共四次运行，无故障组统一统计 0–20 s，推力缩放组统一统计 0–30 s；均为单次运行，没有蒙特卡洛统计。
- **SITL 初始条件**：RUN 阶段从零初始误差起飞；非零初始误差仅在 MATLAB 中验证。
- **无故障对比**：标称工况下 PID 基线在最大归一化误差、最大位置误差和最大轴 RMSE 上优于所提方法；所提方法的优势体现在推力缩放工况下的包络保持。
- 归档的 `ppc_gain_ramp.json` 中 `u_saturation_ticks` 是早期版本的阈值计数；节点代码已修正为分别检查非对称 \(z\) 轴上下限，该字段不影响控制结果，`docs/reproduction.md` 中已说明。

## 说明

公开版本删除了封面中的姓名、学号、专业及班级，并删去学校名称、课程名称和页眉中的课程信息；ROS 包维护者字段中的个人信息已替换，报告源文件中的本地用户主目录路径已改为通用路径。仓库不包含第三方讲义、参考论文和模板等资料。

## 许可证

本仓库的 MATLAB 代码、ROS 2 节点、LaTeX 源码、图表、数据与文档均采用 [MIT License](LICENSE) 授权。ROS 2 包 `package.xml` 与 `setup.py` 中的许可证字段与此保持一致。文中引用的第三方文献版权归原作者所有。
