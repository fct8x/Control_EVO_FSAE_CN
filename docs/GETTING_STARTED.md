# DYC 新手完全上手指南

> 写给你：刚接手四电机直驱 FSAE 赛车控制项目，学过 Simulink 但对 DYC/整车控制一窍不通。

---

## 0. 先理解：DYC 是什么？为什么你的四电机车需要它？

### 0.1 直白的比喻

想象你在冰面上推一个超市购物车——后轮可以自由旋转，前轮固定方向。如果你只推左边把手，购物车会向右转。四轮独立驱动的赛车也是一样：**给左右轮不同的扭矩，车就会产生一个"旋转力矩"**。

DYC（Direct Yaw Moment Control，直接横摆力矩控制）就是利用这个原理：

- 过弯时如果车推头（转向不足，转不过去）→ 给外侧后轮更多扭矩、内侧后轮更少（甚至反向制动）→ 帮车转进去
- 过弯时如果甩尾（转向过度，转太多了）→ 反向操作，把车拉回来

你的四电机直驱车天然具备 DYC 的硬件条件——四个电机可以独立控制扭矩输出。这个仓库就是把"怎么算各轮扭矩"这件事做成了一套算法。

### 0.2 核心概念速查

| 概念 | 通俗解释 |
|---|---|
| **横摆角速度 (Yaw Rate, ω)** | 车绕竖直轴旋转的速度。方向盘打多少度，车就应该转多快 |
| **质心侧偏角 (Sideslip, β)** | 车前进方向和车身朝向的夹角。β 大了 = 失控漂移 |
| **附加横摆力矩 (Mz)** | 通过左右轮扭矩差主动施加在车身上的旋转力 |
| **不足转向 (Understeer)** | 前轮抓不住地，打了方向车不转 → 俗称"推头" |
| **过度转向 (Oversteer)** | 后轮抓不住地，车尾甩出去 → 俗称"甩尾" |

### 0.3 四电机直驱车的优势

你的车每个轮子都有独立电机，这意味着你不需要刹车、不需要差速器就能实现横摆控制——只需要调整四个电机的扭矩分配。这比传统赛车用刹车做 ESP 的方案响应更快、损耗更小。

---

## 1. 这张图是理解一切的关键

```
┌─────────────────────────────────────────────────────────────────┐
│                       CarSim 整车模型                             │
│                  (仿真环境里的虚拟赛车)                             │
│   输出：车速、横摆角速度、方向盘转角、侧向加速度等传感器信号          │
└──────────────────────┬──────────────────────────────────────────┘
                       │ sensor_bus
                       ▼
┌──────────────────────────────────────────────────────────────────┐
│ ① VehicleStateInput ─ 整理车辆状态（统一单位、做必要处理）          │
├──────────────────────────────────────────────────────────────────┤
│              │                        │                         │
│              ▼                        ▼                         │
│  ② ControlTargetGeneration   ③ TorqueRequest                   │
│  计算"理想横摆响应"            根据油门生成基础扭矩请求             │
│  (车应该转多快)                (四个轮子各需要多少基本驱动力)       │
│              │                        │                         │
│              ▼                        │                         │
│  ④ YawMomentControl (PID/MPC)         │                         │
│  比较"实际"和"理想"，算出需要           │                         │
│  施加多少附加横摆力矩 Mz                │                         │
│              │                        │                         │
│              └────────┬───────────────┘                         │
│                       ▼                                         │
│  ⑤ TorqueAllocation ─ 把 Mz + 基础扭矩分配到四个轮子              │
│     方法：载荷比例法（简单快速）或 QP 优化（更精确）                │
│                       │                                         │
│                       ▼                                         │
│  ⑥ ActuatorOutputLimiter ─ 电机限扭、功率限幅、扭矩变化率限制      │
│                       │                                         │
└───────────────────────┼─────────────────────────────────────────┘
                        │ T (4个轮端扭矩)
                        ▼
              ┌─────────────────┐
              │  CarSim 整车模型  │ ← 回到车辆，形成闭环
              └─────────────────┘
```

**理解要点**：
- ①~③ 是"理解当前状态"和"设定目标"
- ④ 是"做决策"——需要多少 Mz
- ⑤ 是"分配"——把 Mz 和驱动扭矩一起变成四个轮子的扭矩
- ⑥ 是"安全检查"——确保发出的扭矩指令电机能执行、不超过功率限制

---

## 2. 第一周：跑通仿真（不需要理解全部代码）

### 2.1 你需要安装什么

| 软件 | 说明 |
|---|---|
| MATLAB/Simulink R2026a（或更新） | 控制算法运行环境 |
| CarSim 2024 | 车辆动力学仿真软件（商业授权，车队的） |
| CarSim MATLAB Solver | 在 CarSim 安装目录 `Programs/solvers/Matlab` 下 |

> ⚠️ **CarSim 是商业软件，必须通过车队获取许可证。这个仓库只包含控制算法代码，不包含 CarSim 程序。**

### 2.2 第一次跑仿真（Step by Step）

**第 1 步**：克隆仓库
```
git clone <仓库地址>
cd Control_EVO
git checkout dev
```

**第 2 步**：导入 CarSim 示例数据库
- 解压 `carsim_models/E_example.zip`
- 在 CarSim 中导入该数据库

**第 3 步**：从 CarSim 发送到 Simulink（这是正确入口！）
- 在 CarSim 中打开对应的 Run
- 进入 `Models → Simulink` 配置页
- 将 Simulink Model 指向 `control_EVO/DYC_1_9_test.slx`
- 点击 **Send to Simulink**

> 🔑 **极其重要**：必须从 CarSim 侧 `Send to Simulink` 来打开模型，不要自己在 MATLAB 里 `open_system()`。因为 CarSim 会把数据库、求解器路径、S-Function 上下文一起带过来。

**第 4 步**：加入 MATLAB 路径
在 CarSim 打开的 MATLAB 命令行里执行：
```matlab
repo = '<你的仓库路径>';
addpath(fullfile(repo, 'control_EVO'));
addpath(fullfile(repo, 'control_EVO', 'tire_modeling'));
addpath(fullfile(repo, 'control_EVO', 'round9_pacejka_engineering_package', 'matlab'));
```

**第 5 步**：验证连接
```matlab
which vs_sf  % 应该显示CarSim S-Function路径
veh = DYC_vehicle_params()  % 应该能打印出车辆参数
```

**第 6 步**：运行仿真
- 在 CarSim 拉起的 Simulink 窗口中点击 Run
- 观察 Scope 和 CarSim 输出

### 2.3 第一次跑完仿真后你应该看到什么

1. 模型没有报错（红色、黄色的 block 都正常）
2. CarSim 侧有仿真结果输出
3. Simulink 的 Scope 里能看到信号曲线
4. `control_EVO/tire_modeling/tests` 的测试能跑通

---

## 3. 第二周：理解控制链路（逐个模块搞清楚）

按这个顺序阅读代码，每个模块我都标注了新手应该关注什么：

### 3.1 ⭐ `control_EVO/DYC_vehicle_params.m` — 第一优先级

```matlab
m = 300;         % ⚠️ 整车质量，改成你的车重
Iz = 89.99;      % ⚠️ 横摆转动惯量，改成你的 Iz
lf = 0.77;       % ⚠️ 质心到前轴距离
lr = 0.77;       % ⚠️ 质心到后轴距离
tf = 1.21;       % ⚠️ 前轮距
tr = 1.20;       % ⚠️ 后轮距
r = 0.260;       % ⚠️ 轮胎有效滚动半径
Cf = -43214*2;   % ⚠️ 前后轴侧偏刚度（TTC轮胎数据算出来的）
Cr = -43214*2;   % ⚠️ 你需要根据你的轮胎重新算
```

**这个文件是"唯一真源"**。所有控制模块都从这里取参数。适配你的车时，这是第一个要改的文件。

### 3.2 `VehicleStateInput`（Simulink 子系统）

作用：把 CarSim 输出的原始信号整理成标准 Bus
- 单位换算、信号重命名
- **新手重点**：理解 CarSim 输出了哪些信号，以及你的实车能提供哪些信号

### 3.3 `ControlTargetGeneration`（Simulink 子系统）

作用：计算"理想横摆响应"
- 输入：车速、方向盘转角（前轮转角）
- 输出：理想横摆角速度 ω_d、理想质心侧偏角 β_d
- 公式：[二自由度车辆稳态响应模型](docs/control_evo_technical_design.md#33-理想横摆角速度与质心侧偏角)
- **新手重点**：稳态横摆角速度公式 ω_d = u·δ / [L(1+Kf·u²)]，这是最基础的车辆动力学公式之一

### 3.4 `YawMomentControl`（Simulink 子系统，含 PID 和 MPC）

作用：比较"实际"和"理想"，输出附加横摆力矩 Mz

**PID 分支（当前默认，推荐新手先用这个）**：
- 输入误差 = 理想横摆角速度 - 实际横摆角速度
- 输出 Mz = Kp × 误差 + Ki × ∫误差 + Kd × 误差变化率
- 调参入口：`optimize_dyc_pid_laptime()`

**MPC 分支（进阶，答辩用）**：
- 用车辆模型预测未来状态，在约束下求最优 Mz
- 需要 MPC Toolbox
- 对算力要求高，仿真效果好但上车更难

### 3.5 `TorqueRequest + DYC_torque_request_manager.m`

作用：根据油门开度生成"基础驱动扭矩"
- `DYC_base_motor_torque.m`：油门 → 轮端扭矩的映射
- **新手重点**：`maxMotorTorqueNm`（电机峰值扭矩）、`motorToWheelGearRatio`（减速比）是你的车最关键的两个参数

### 3.6 `TorqueAllocation`（Simulink 子系统）

作用：把 Mz 和基础驱动扭矩转化成四个轮子的具体扭矩值

**载荷比例法** (`DYC_simple_load_transfer_distribution.m`)：
- 按各轮垂向载荷比例分配扭矩
- 简单、快速、可解释
- **推荐新手先用这个理解分配逻辑**

**QP 优化法** (`qp_torque_distribution_core.m`)：
- 在轮胎附着极限、电机扭矩限制等约束下求解最优分配
- 需要 `quadprog`（Optimization Toolbox）
- 效果更好但更复杂

### 3.7 `ActuatorOutputLimiter`（Simulink 子系统）

作用：最后的安全检查
- `DYC_motor_wheel_torque_limit.m`：电机转速-扭矩外特性限制
- `DYC_apply_motor_limits.m`：总功率限制 + 扭矩变化率限制
- **新手重点**：电机外特性曲线是你必须提供的

---

## 4. 适配你的车：改什么？顺序是什么？

### 4.1 适配优先级

```
第一优先（不改仿不了）：
  ⭐ DYC_vehicle_params.m       — 整车参数
  ⭐ DYC_base_motor_torque.m    — 电机参数
  ⭐ DYC_motor_wheel_torque_limit.m — 电机外特性

第二优先（影响控制效果）：
  ⭐⭐ ControlTargetGeneration   — 理想响应公式用的是你的轮胎参数 Cf/Cr
  ⭐⭐ DYC_tire_lookup_config.m  — 轮胎查表（用你的轮胎数据重新生成）

第三优先（进阶调优）：
  ⭐⭐⭐ PID 参数调优             — 跑 optimize_dyc_pid_laptime()
  ⭐⭐⭐ QP 分配权重调优          — 改 qp_torque_distribution_core.m 里的权重
```

### 4.2 各参数如何获取

| 参数 | 获取方法 |
|---|---|
| m（质量） | 称重 / CAD 估算 |
| lf, lr（质心位置） | 四轮称重法：lf = L × rear_weight/total_weight |
| tf, tr（轮距） | CAD 直接测量 |
| Iz（横摆惯量） | CAD 估算 / 三线摆实验 |
| Cf, Cr（侧偏刚度） | TTC 轮胎数据拟合 / 轮胎模型查表 |
| r（滚动半径） | 轮胎规格查表 / 实际测量 |
| 电机外特性 | 电机数据手册 / 台架测试 |

### 4.3 改轮胎数据

你的车用的轮胎大概率不是 Hoosier 43075。需要：

**方案 A**：如果你有 TTC（Tire Test Consortium）轮胎数据
1. 参考 `control_EVO/tire_modeling/build_hoosier43075_model.m` 的流程
2. 用你的 TTC 数据拟合 Pacejka 模型
3. 运行 `build_pacejka_control_lookup(repo)` 生成新的控制查表

**方案 B**：如果你没有 TTC 数据（大多数车队的情况）
1. 先使用默认的 Pacejka 查表（CF 和 CR 调成匹配你的车）
2. 把 `DYC_tire_lookup_config.m` 中的 `cfg.mode` 保持为 `'pacejka'`
3. 后续拿到数据再重新生成

**方案 C**：简单粗暴（起步阶段）
- 把 `controlMuCeiling` 调低一些（如 0.8），保守使用
- 拿到实测轮胎数据后再精确化

---

## 5. PID 调参：如何让你的控制效果变好

### 5.1 理解 PID 的三个参数

| 参数 | 作用 | 调太大 → | 调太小 → |
|---|---|---|---|
| Kp | 对当前误差的反应强度 | 震荡、不稳定 | 响应慢、跟不上 |
| Ki | 对累积误差的反应强度 | 超调、震荡 | 有稳态误差 |
| Kd | 对误差变化趋势的预判 | 对噪声敏感、抖动 | 阻尼不足 |

### 5.2 调参方法

**方法一：自动化优化（推荐先用这个看看参数范围）**
```matlab
repo = '<你的仓库路径>';
addpath(fullfile(repo, 'control_EVO', 'optimization'));
cfg = dyc_pid_optimization_config();
report = run_dyc_pid_preflight(cfg)
result = optimize_dyc_pid_laptime();
```
这条命令会自动在给定工况下搜索最优 Kp、Ki、Kd。

**方法二：手动调参（理解控制行为后建议用这个）**
1. 先 Ki=0, Kd=0，从小的 Kp 开始，逐渐增大直到有轻微震荡
2. 把 Kp 降到震荡值的 60-70%
3. 加 Ki 消除稳态误差，直到有轻微震荡
4. 加 Kd 增加阻尼，抑制震荡
5. 在不同工况下测试（定圆、变道、双移线）

> ⚠️ PID 优化只说明在当前固定工况下哪个参数好。到 DIL 和实车后需要重新调。

---

## 6. 常见踩坑与解决方案

### 6.1 环境问题

| 症状 | 原因 | 解决方法 |
|---|---|---|
| `Undefined function 'DYC_vehicle_params'` | MATLAB 路径没加 | 重新跑 `addpath` 那几行 |
| `Solver_SF` 或 `vs_sf` 找不到 | CarSim solver 路径没加 | `addpath('<CarSim安装>\Programs\solvers\Matlab')` |
| 模型打开报一堆错 | 版本不兼容 | 确认 MATLAB ≥ R2026a，不要从旧版本保存模型 |
| CarSim 侧没反应 | 数据库没导入 | 解压 `carsim_models/E_example.zip` 并导入 |

### 6.2 理解问题

| 症状 | 可能原因 |
|---|---|
| 车转不过弯（推头） | Mz 方向对了但不够 → Kp 太小 / 分配有问题 |
| 车甩尾 | Mz 方向反了或太大 → 检查信号符号 / Kp 太大 |
| 直道左右摇晃 | PID 过调振荡 → 调小 Kp / 加大 Kd |
| 扭矩输出总是 0 | driveEnable 被刹车切断了 → 检查 `DYC_torque_request_manager.m` |
| QP 求解失败 | 约束冲突（轮胎力上限太低、电机扭矩不够）→ 放宽约束 |

### 6.3 新手最大的坑

> 🚨 **仿真效果好 ≠ 实车效果好**

这个项目目前还处于仿真阶段。仿真里 CarSim 可以提供 17 路传感器信号，但你的实车可能只有 5-6 路实际传感器。

**你必须提前想清楚**：
- 你的实车有横摆角速度传感器吗？没有 → 需要加装或考虑状态估计
- 你的实车有侧向加速度传感器吗？没有 → 质心侧偏角基本算不出来
- 你的实车能获取准确车速吗？不能 → 理想横摆角速度公式没法直接用
- 你的实车电机能回传转速和扭矩吗？不能 → 限扭和分配都要降级

---

## 7. 学习路线图（从零到实车）

```
第 1 周：环境搭建，跑通示例仿真
  ├── 安装 MATLAB/Simulink R2026a
  ├── 拿到车队 CarSim 许可证
  ├── 导入示例数据库，Send to Simulink
  └── 跑通一次完整的联合仿真

第 2 周：理解控制链路
  ├── 读 DYC_vehicle_params.m —— 搞清楚每个参数的含义
  ├── 读 docs/control_evo_technical_design.md —— 理解所有公式
  ├── 用 Simulink Scope 观察每个模块的输入输出
  └── 跑通 tire_modeling/tests 的测试

第 3 周：适配你的车
  ├── 收集你车辆的所有参数（质量、轴距、轮距、质心位置）
  ├── 修改 DYC_vehicle_params.m
  ├── 修改 DYC_base_motor_torque.m 中的电机参数
  ├── 修改 DYC_motor_wheel_torque_limit.m 中的外特性曲线
  └── 在 CarSim 里调整整车模型参数，重新跑仿真

第 4 周：调参和验证
  ├── 用优化工具跑一次 PID 优化
  ├── 手动微调 PID 参数
  ├── 在不同工况下验证（定圆、变道、双移线）
  └── 对比控制开/关的效果差异

第 5-8 周：深入学习（按需选择）
  ├── 理解载荷比例分配 vs QP 分配的区别
  ├── 理解 MPC 的原理和模型（如果答辩需要）
  ├── 学习 DIL（驾驶员在环）的设置
  └── 开始考虑嵌入式移植的可行性

长期目标：
  └── MATLAB 算法 → C 代码转写 → 嵌入式部署 → 实车测试
```

---

## 8. 需要读的关键文档

| 文档 | 什么时候读 | 为什么重要 |
|---|---|---|
| `DYC_设计流程说明.md` | **现在就读** | 理解整个项目的设计思路和路线图 |
| `docs/control_evo_technical_design.md` | 第 2 周 | 所有公式和架构细节 |
| `docs/project_structure.md` | 查文件时翻一翻 | 知道每个文件是干嘛的 |
| `control_EVO/tire_modeling/README.md` | 改轮胎数据前 | 轮胎查表的生成和配置方法 |
| `control_EVO/optimization/README.md` | 调 PID 前 | 优化工具的使用方法 |
| `AGENTS.md` | 用 AI 辅助开发时 | AI 助手的操作手册 |

---

## 9. 推荐你自己做的一个"练习题"

1. 正常运行一次仿真，记录最终圈速（或定圆时间）
2. 把 DYC 关掉（把 Mz 输出强制设为 0），再跑一次
3. 对比两次结果，观察：
   - 横摆角速度跟踪效果差了多少
   - 方向盘输入和实际横摆响应的相位差
   - 质心侧偏角有没有显著变大

**你能理解这两次仿真的区别，就基本理解了 DYC 的价值。**

---

## 10. 常用 MATLAB 命令速查

```matlab
% 路径和参数
repo = '<你的仓库路径>';
addpath(fullfile(repo, 'control_EVO'));
addpath(fullfile(repo, 'control_EVO', 'tire_modeling'));
veh = DYC_vehicle_params()

% 测试
results = runtests(fullfile(repo, 'control_EVO', 'tire_modeling', 'tests'));
table(results)

% 轮胎查表
cfg = DYC_tire_lookup_config()
model = build_pacejka_control_lookup(repo);

% PID 优化
addpath(fullfile(repo, 'control_EVO', 'optimization'));
cfg = dyc_pid_optimization_config();
report = run_dyc_pid_preflight(cfg)
result = optimize_dyc_pid_laptime();

% 脚本化仿真（验证用，不替代 CarSim Send to Simulink）
mdl = 'DYC_1_9_test';
open_system(fullfile(repo, 'control_EVO', [mdl '.slx']));
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', '10');
out = sim(in);
```

---

## 11. 你可以问队友的问题

接手车队项目时，下面这些信息需要尽快搞清楚：

**车辆硬件**：
- 四个电机的型号和峰值扭矩是多少？有减速器吗？减速比多少？
- 电池电压和最大放电功率是多少？
- 车上实际有哪些传感器？（横摆角速度？加速度？轮速？方向盘转角？）
- 轮胎型号和规格是什么？有没有 TTC 数据？

**软件/电控环境**：
- 主控是什么芯片？（决定了你 MATLAB 转 C 后要适配到什么平台）
- 当前车队用的主程序框架是什么？（决定了 DYC 应该用 Subsystem 模式还是主程序模式）
- ECU 的控制周期是多少？（决定了采样频率对齐的基准）
- CAN 总线的波特率和负载率是多少？

---

> 这个项目是开源的，有问题可以在 QQ 群（1094455126）里问。DYC 这部分我已经踩过不少坑，希望你别再重踩一遍。加油！
