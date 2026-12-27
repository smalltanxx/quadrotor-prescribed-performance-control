# 复现指南

本文的代码与数据均在仓库内。报告正文只保留模型、控制器、稳定性证明和验证结果；逐文件的说明、运行命令和四次 SITL 飞行的参数统一放在本文档中。

## 1. 文件与输出对应关系

图 1 和图 8 由 LaTeX/TikZ 绘制，其余数据图为 MATLAB 导出的 SVG。

| 脚本 | 作用 | 主要输出 |
|---|---|---|
| `simulation/sim_main_ppc.m` | 理论条件验证（理想符号、无饱和、无内环滞后，60 s）和工程化实现（`tanh`、一阶内环滞后、限幅，30 s） | 图 2--4、表 2--3、`main_data.mat`、`main_metrics.mat` |
| `simulation/sim_ppc_case.m` | 主仿真和边界层诊断共用的公共仿真函数 | 由上述脚本调用 |
| `simulation/sim_chatter_sensitivity.m` | 边界层宽度、采样步长和自适应滤波诊断 | 图 5、表 4、`chatter_metrics.mat` |
| `simulation/sim_scalar_methods.m` | 鲁棒阻尼、常值增益参数吸收、自适应上界估计及有限时间扩展的标量对比 | 图 6--7 |
| `simulation/sim_sitl_plots.m` | 读取四次 SITL 的 CSV 日志并计算统一窗口指标 | 图 9--10、表 5、`sitl_metrics.mat` |

`main_data.mat` 中的 `Re` 是工程化实现的 30 s 时间序列，字段包括 `t`、`p`、`v`、`a`、`pd`、`e`、`xi`、`u`、`bhat`、`g`、`Vp`、`Vv` 等；`Pe` 保存对应的参考量。`main_metrics.mat` 保存工程化指标 `metrics` 和理论验证指标 `metrics_theory`。理论验证的 60 s 完整时间序列不单独保存，可由 `sim_main_ppc.m` 重新生成。

## 2. MATLAB 仿真

在仓库的 `simulation/` 目录中运行（MATLAB R2025b）：

```bash
cd simulation
matlab -batch "sim_main_ppc"
matlab -batch "sim_chatter_sensitivity"
matlab -batch "sim_scalar_methods"
matlab -batch "sim_sitl_plots"
```

说明：

- `sim_main_ppc.m` 同时运行理论条件验证和工程化实现，并将工程化结果写入 `main_data.mat`、两类指标写入 `main_metrics.mat`。
- `sim_chatter_sensitivity.m` 比较五组边界层/步长/滤波设置；`sim_ppc_case.m` 通过字段控制符号项、内环、限幅、自适应滤波和步长。
- `sim_sitl_plots.m` 默认读取 `../sitl/data/`；若该目录不存在，会尝试回退到 `/tmp/quad_ppc/`。
- 主仿真和标量仿真使用 `exportgraphics` 的向量模式导出 SVG。图中中文字体为 Noto Sans CJK SC；系统没有该字体时 MATLAB 会自动回退，图形内容不受影响。
- 运行 MATLAB 脚本会覆盖 `figures/` 下对应的 SVG 和 `simulation/` 下对应的 `.mat` 结果文件。

## 3. 报告编译

需要 XeLaTeX、`ctex`、`svg` 宏包和 Python 的 `cairosvg`。图表保存在 `figures/`，由 `main.tex` 通过 `svg` 宏包引用；`tools/inkscape-wrapper.py` 是供 `svg` 宏包使用的 CairoSVG 包装脚本。

```bash
xelatex --shell-escape main.tex
xelatex --shell-escape main.tex
```

生成的 `main.pdf` 为当前报告。仓库附带的 `report.pdf` 是清空封面个人信息字段后的最终版本。若只需插入 PDF 图，也可将 MATLAB `exportgraphics` 的扩展名改为 `.pdf` 后用 `\includegraphics` 引用；本仓库按“MATLAB 导出 SVG、LaTeX 插入 SVG”的方式实现。

## 4. PX4 SITL 节点

节点位于 `sitl/quad_ppc/`，是 `ament_python` 包：

```text
quad_ppc/
  package.xml
  setup.py
  setup.cfg
  quad_ppc/
    __init__.py
    ppc_node.py
```

`ppc_node.py` 包含参数声明、PX4 话题订阅/发布、消息版本后缀辅助函数、状态机、控制器、推力/姿态映射、CSV/JSON 日志和安全监控。节点入口为 `ppc_quad_node`。

编译与运行：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
# 将仓库的 sitl/quad_ppc 复制或软链到 src/quad_ppc
colcon build --packages-select quad_ppc --symlink-install
source install/setup.bash
```

PX4 1.18 的 SITL 二进制位于 `~/PX4-1.18/build/px4_sitl_default/bin/px4`。无界面启动 Gazebo 与 PX4：

```bash
cd ~/PX4-1.18
HEADLESS=1 PX4_SIM_MODEL=gz_x500 PX4_SIMULATOR=gz \
  ./build/px4_sitl_default/bin/px4
```

也可以使用 `HEADLESS=1 make px4_sitl gz_x500`，但直接启动二进制可避免 make 的交互式提示。Gazebo Harmonic 8.15、x500 模型和 `default` 世界由 PX4 自带的仿真资源提供。PX4 的 `uxrce_dds_client` 默认连接 UDP 8888，在另一个终端启动：

```bash
MicroXRCEAgent udp4 -p 8888
```

在 PX4 控制台或启动脚本中确认 `uxrce_dds_client` 已连接。SITL 使用 `COM_RC_IN_MODE=4`、`NAV_DLL_ACT=0`、`COM_ARM_MIS_REQ=0`，可在 PX4 启动后写入：

```bash
python3 sitl/set_px4_params.py
```

该脚本通过 MAVLink 发送 `PARAM_SET`，不参与控制。如果 PX4 仍报告 GCS 连接健康检查失败，可运行：

```bash
python3 sitl/gcs_heartbeat.py
```

## 5. 四次 SITL 飞行命令

以下命令在已 source ROS 2 和 `quad_ppc` 工作空间的终端中执行。`run_id` 与 `out_dir` 可按需修改；四组参数与报告第 6.3 节一致。

### 所提方法，无故障

```bash
ros2 run quad_ppc ppc_quad_node --ros-args \
  -p controller:=ppc -p run_id:=ppc_nominal -p out_dir:=/tmp/quad_ppc \
  -p run_duration:=30.0 -p gain_drop_time:=999.0 -p u_up_max:=6.0 \
  -p kp:=0.45 -p kv:=5.0 -p gamma:=1.0 -p eps:=0.3 \
  -p adapt_deadzone:=0.1 -p adapt_tau:=0.1 -p bhat0:=0.0 \
  -p bhat_max:=3.0 -p rho_inf:=0.3
```

### 所提方法，20% 推力指令缩放

```bash
ros2 run quad_ppc ppc_quad_node --ros-args \
  -p controller:=ppc -p run_id:=ppc_gain_ramp -p out_dir:=/tmp/quad_ppc \
  -p run_duration:=30.0 -p gain_drop_time:=18.0 -p gain_drop_scale:=0.8 \
  -p gain_drop_ramp:=3.0 -p u_up_max:=6.0 -p kp:=0.45 -p kv:=5.0 \
  -p gamma:=1.0 -p eps:=0.3 -p adapt_deadzone:=0.1 -p adapt_tau:=0.1 \
  -p bhat0:=0.0 -p bhat_max:=3.0 -p rho_inf:=0.3
```

### PID 基线，无故障

```bash
ros2 run quad_ppc ppc_quad_node --ros-args \
  -p controller:=pid -p run_id:=pid_nominal -p out_dir:=/tmp/quad_ppc \
  -p run_duration:=20.0 -p gain_drop_time:=999.0 -p kp:=1.2 -p kv:=5.0 \
  -p pid_ki_p:=0.2 -p pid_ki_v:=0.5 -p pid_i_limit:=1.0 -p rho_inf:=0.3
```

### PID 基线，20% 推力指令缩放

```bash
ros2 run quad_ppc ppc_quad_node --ros-args \
  -p controller:=pid -p run_id:=pid_gain_ramp -p out_dir:=/tmp/quad_ppc \
  -p run_duration:=30.0 -p gain_drop_time:=18.0 -p gain_drop_scale:=0.8 \
  -p gain_drop_ramp:=3.0 -p u_up_max:=6.0 -p kp:=1.2 -p kv:=5.0 \
  -p pid_ki_p:=0.2 -p pid_ki_v:=0.5 -p pid_i_limit:=1.0 -p rho_inf:=0.3
```

节点在 RUN 阶段以 100 Hz 记录 CSV，结束后写同名 JSON。原始日志在 `sitl/data/`；`simulation/sim_sitl_plots.m` 从这些 CSV 生成报告图 9--10 和表 5。无故障的所提方法运行 30 s、PID 运行 20 s，而报告统一取前 20 s 比较；推力缩放两组均取 0--30 s。所提方法的 `bhat_z` 在无故障运行的第 28.07 s 到达投影上限 3，在推力缩放运行的第 21.07 s 到达上限。

## 6. 数据字段的两个注意点

1. 20% 工况是**推力指令比例缩放**，不是 Gazebo 中电机或螺旋桨动力学的直接故障注入。节点在姿态映射后按 `g(t)` 缩放推力大小，推力方向不变，因此等效模型中的乘性增益和重力补偿偏差会同时出现。
2. CSV 中的 `ux`、`uy`、`uz` 是限幅后的记录，报告中的饱和判断和最大控制量均据此计算。归档 JSON 中的 `u_saturation_ticks` 字段由早期节点版本按 `|uz| > u_down_max` 统计，没有区分 `z` 轴不对称的上下限；因此它不能解释为实际执行器饱和次数。当前仓库中的节点代码已改为分别检查上下限；归档日志未重跑。

节点参数 `MPC_THR_HOVER=0.6` 是 PX4 x500 的悬停推力参数。报告第 6 节的悬停高度偏差和 `bhat_z` 到达投影上限，来自该参数与实际推力映射之间的偏差、姿态内环延迟、`tanh` 边界层和自适应死区的共同影响；`bhat_z` 应理解为闭环等效不确定性的补偿幅值，而不是推力效率的在线辨识值。
