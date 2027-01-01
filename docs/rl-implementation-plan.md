# RL 实现计划

> 来源：基于 `docs/control-scheme.md` 的全 9 维 RL 控制方案。
>
> 目标：先建立可训练、可回归、可诊断的仿真与训练管线；真机微调和复杂扰动必须等台架辨识与安全回退闭合后再进入。

## 1. 总体原则

- RL 不直接处理相机帧，只接收状态估计器输出的低维状态。
- 动作空间固定为全 9 维：3 个风扇 ×（推力 + 双轴倾角）。
- PPO 是仿真主训算法，SAC 仅作为真机少量微调候选。
- PID / LUT / 局部 Jacobian 控制器只用于安全回退、数据采集和失败诊断。
- 辨识完成前，不把 L2 / L3 / L4 随机化范围写死进训练代码。
- 训练、评估、可视化解耦；训练只产生日志，验证时单独回放。

## 2. 接口边界

状态估计器接口：

```python
estimator.update(frame, t) -> {
    "p_hat": np.ndarray,   # shape: (3,)
    "v_hat": np.ndarray,   # shape: (3,)
    "P_cov": np.ndarray,   # shape: (6, 6)
    "valid": bool,
}
```

基础观测：

- `p_hat - p_target`：3 维
- `v_hat`：3 维
- `previous_action`：9 维
- `p_target`：3 维
- 可选：估计协方差摘要或 z 不确定度

动作：

```text
a_t = [
  F1, alpha1, beta1,
  F2, alpha2, beta2,
  F3, alpha3, beta3,
]
```

动作后处理：

- 推力映射到 `[F_min, F_max]`
- 倾角映射到 `[-45 deg, +45 deg]`
- 硬限幅
- 低通滤波
- 变化率限制
- 推力 / 倾角耦合约束

## 3. 推荐项目结构

```text
src/fan_robot_rl/
  pyproject.toml
  configs/
    env/
    train/
    randomization/
    safety/
  fan_robot_rl_train/
    aero/          # 气动力模型、后验参数、扰动模型
    envs/          # JAX 仿真环境；必要时后续提供 Gymnasium adapter
    estimation/    # 状态估计接口与仿真 stub
    policies/      # PPO / SAC 策略封装
    safety/        # 动作限幅、低通、回退触发
    cli/
      train_ppo.py
      export_policy.py
  fan_robot_rl_eval/
    cli/           # 策略评估、实时仿真和 rollout 回放入口
      eval_policy.py
      eval_sim.py
      replay_rollout.py
    logging/       # rollout 记录、指标汇总
    visualization/ # 3D 回放、视频导出
```

## 4. 仿真后端选择

主线推荐：

```text
JAX/Optax + 自研 aero dynamics
```

第一版：

- 使用 JAX + `jax.numpy` 实现函数式单球 3D 仿真环境。
- 使用 `jax.vmap` / `jax.lax.scan` 跑通 batched rollout。
- 使用 Optax 实现 PPO，训练代码直接接内部 JAX 环境。
- 快速跑通环境、奖励、终止条件、安全限幅、PPO、评估和 rollout 记录。
- 不强制接 Stable-Baselines3；如果后续需要算法对比，再补 Gymnasium adapter。

第二版：

- 保持动力学、气动力、随机化为可批量 JAX 函数。
- 扩展 vectorized env，提高 PPO rollout 吞吐。
- 增加标准评估场景、指标汇总和回归报告。
- 如需对接 SB3、Gymnasium wrapper 或第三方 benchmark，再提供薄适配层；该适配层不作为主训练后端。

不建议作为当前主后端：

- Isaac Lab：适合复杂机器人和 GPU 刚体仿真，但本项目核心是自定义气动力，当前过重。
- PyBullet：刚体接触能力有用，但本项目收益有限。
- 纯 Brax：JAX 并行强，但本项目更适合直接写自定义 6D ODE，而不是套刚体框架。
- MuJoCo：可作为后期验证 / 可视化 / 执行器结构建模环境，不作为第一版主后端。

## 5. 最小可训练环境

先实现单球 3D 平移动力学：

```text
state = {
  p: R^3,
  v: R^3,
}
```

动力学：

```text
dp/dt = v
m dv/dt = F_aero(p, v, action) + m g
```

第一版气动力可以是明确标记的 placeholder：

- 三个风扇位置固定为 120 deg 环绕。
- 每个风扇由推力和双轴倾角得到喷流方向。
- 合力由简化拖曳 / 指向场生成。
- 后续替换为台架后验 `F0(u), J_p(u), J_v(u)` 和残差场。

终止条件：

- 球位置超出工作空间。
- 观测模拟连续无效超过 N 帧。
- episode 超时。
- safety wrapper 判定动作异常。

## 6. 奖励函数

基础奖励：

```text
r =
  - w_p        * ||p - p_target||^2
  - w_v        * ||v||^2
  - w_u        * ||action||^2
  - w_delta_u  * ||action - previous_action||^2
  + alive_bonus
  - terminal_penalty
```

注意：

- 不加入姿态奖励，乒乓球没有姿态控制目标。
- 动作正则和变化率惩罚必须保留，避免 9 维过驱动导致抖动和伺服磨损。
- 奖励权重应进入配置文件，并在回归报告中记录。

## 7. PPO 训练课程

阶段 1：中心悬浮

- 固定目标点。
- 小范围随机初始位置。
- 不启用复杂扰动。

阶段 2：随机初始高度和水平偏移

- 扩大初始状态分布。
- 验证策略能回到中心。

阶段 3：随机目标点

- 覆盖中心附近 xyz 工作空间。
- 先静态目标，再慢速变化目标。

阶段 4：轨迹跟踪

- 阶跃目标。
- 线性慢速轨迹。
- 小幅周期轨迹。

阶段 5：校准后扰动训练

- 加入台架后验的 L3 刚度 / 阻尼采样。
- 加入 L4 semi-Markov / 滞回附着模型。
- L2 改为辨识后的低维残差场，不使用未校准随机符号噪声。
- 加入执行器时延、观测噪声、丢帧、外部风扰。

阶段 6：真机软启动

- 小动作限幅。
- PID / LUT 只在越界、观测丢失或动作异常时回退。
- 先中心悬浮，再小阶跃，再慢速轨迹。

## 8. 评估与验收

标准评估场景：

- 中心悬浮 30s。
- 随机初始位置回中心。
- xyz 阶跃响应。
- 慢速轨迹跟踪。
- 外部风扰恢复。
- 观测丢失恢复。
- 附着阈值附近命令扫描。

输出指标：

- 位置 RMSE，xy 和 z 分开统计。
- 掉球率。
- episode 成功率。
- 上升时间、超调、稳态误差。
- 平均总推力。
- 动作变化率和饱和比例。
- AprilTag 模拟丢失率 / 估计器 valid=false 占比。
- safety 回退触发次数和原因。

## 9. 可视化方案

### 9.1 先做 rollout 记录器

每个 episode 记录：

```text
t
p
v
p_target
action_raw
action_filtered
fan_force
fan_angle
F_aero_total
reward_terms
done
done_reason
estimator_valid
safety_state
```

建议保存为 `npz`、`parquet` 或 `jsonl`。

### 9.2 离线 3D 回放

第一版使用 `matplotlib` 3D 或 `plotly`：

- 球的位置轨迹。
- 当前球位置。
- 目标点。
- 三个风扇位置。
- 喷流方向箭头或锥体。
- 合气动力箭头。
- 安全边界 / 工作空间。
- 掉球点和终止点标红。

### 9.3 渲染与回放接口

第一版不要求环境提供 Gymnasium `render()`。训练和评估默认只产生日志、指标和 rollout 文件，渲染通过离线 replay 完成。

使用方式：

```bash
fan-robot-eval --checkpoint runs/ppo_xxx/latest_policy.npz --rollout runs/ppo_xxx/eval_rollout.npz
fan-robot-replay --rollout runs/ppo_xxx/eval_rollout.npz --output runs/ppo_xxx/replay.png
```

如果后续需要交互式或第三方算法接口，可新增可选适配器：

```python
env.render(mode="human")
env.render(mode="rgb_array")
```

训练时默认不渲染，只记录必要日志。

### 9.4 可视化诊断重点

- 球是否悬浮在目标附近。
- 球偏离目标时，合气动力是否大致指向恢复方向。
- 三个风扇动作是否长期饱和。
- 三个风扇动作是否出现高频抖动。
- 策略是否利用不合理的仿真漏洞。
- L3 / L4 扰动触发后，轨迹偏置是否符合预期。
- 失败 episode 的终止原因是否清晰。

## 10. 安全回退层

RL 输出永远先进入 safety wrapper。

回退触发：

- `estimator_valid == false`
- 位置超出安全边界
- 速度过大
- 动作连续饱和
- 动作变化率过大
- 估计协方差过大
- 策略输出 NaN / inf

回退动作：

- 降低策略动作权重。
- 切 PID / LUT 保护控制。
- 必要时执行急停 / 安全落球。

## 11. 真机前门槛

进入真机软启动前至少满足：

- 中心悬浮仿真成功率稳定。
- 标准轨迹跟踪不依赖动作饱和。
- 观测丢失能触发回退。
- 后验扰动内策略仍可恢复。
- 动作变化率符合 ESC / 伺服带宽限制。
- 所有失败 episode 都能归因到明确 done reason。
