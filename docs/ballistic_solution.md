# 弹道解算实验（features/Ballistic_solution）

## 模型

二维竖直面内的低伸弹道，二次空气阻力：

```
dx/dt = vx
dz/dt = vz
dvx/dt = -k * |v| * vx
dvz/dt = -g - k * |v| * vz
```

- `g = 9.7833 m/s²`
- 阻力系数 `k = ρ * Cd * A / (2m) = ρ * Cd * π * D² / (8m)`，单位 `1/m`
- 求解：固定俯仰角用固定步长 RK4 积分（`N = 64`，单步上限 20 ms），
  对俯仰角从真空低伸解向上扫描 + 二分（24 次，容差 `1e-6 rad`）求低伸根。
- 不建模：自旋/马格努斯、横风、三维风场、弹丸姿态。yaw 仍为 `atan2(y, x) + yaw_offset`。

## 不同大小弹丸

只改 `ballistic` 配置节，算法本身与口径无关：

| 弹丸 | mass_kg | diameter_m | Cd（可标定） | rho | k |
|---|---|---|---|---|---|
| 17mm | 0.0032 | 0.017 | 0.50 | 1.225 | 0.02172 1/m |
| 42mm | 0.041 | 0.042 | 0.50 | 1.225 | 0.01035 1/m |

以上为参考值；`Cd` 是最主要的标定量，可用实车落点把 `k` 调准（可同时改 `drag_coefficient`）。

## 配置

```yaml
ballistic:
  model: quadratic_drag   # vacuum | quadratic_drag
  mass_kg: 0.0032
  diameter_m: 0.017
  drag_coefficient: 0.50
  air_density_kg_m3: 1.225
```

- 整节缺省：保持旧 `vacuum` 抛物线（旧配置兼容）。
- `model: vacuum`：显式使用旧模型，不要求其它字段。
- 当前仓库的 `configs/{hero,sentry_example,soldier,soldier_debug}.yaml` 均按 17mm 启用了
  `quadratic_drag`。`hero.yaml` 的 `bullet_speed=28 m/s` 是按 17mm 填写的；若实车是 42mm 慢速弹，
  需要同时改 `bullet_speed` 与 `mass_kg/diameter_m`。
- `Aimer` 只有在 `bullet_speed` 非有限或 `< 1.0 m/s` 时才回退到默认 23 m/s；旧代码
  `bullet_speed < 14 -> 23` 会误伤 42mm 低弹速，已移除。

## 精度与测试

独立测试在 `tests/ballistic/`（不依赖 OpenCV/ROS）：

```bash
cmake -S tests/ballistic -B /tmp/ballistic_build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/ballistic_build -j
ctest --test-dir /tmp/ballistic_build --output-on-failure
```

测试覆盖：旧真空接口回归、17mm/42mm 参数与参考解对照（误差 < 0.002°）、
相同速度下不同弹丸差异、低伸解选择、不可达/非法输入。

示例（平射 h=0，17mm/23 m/s）：5m 需 2.857°（真空 2.653°），8m 需 4.799°（真空 4.255°），
10m 需 6.208°（真空 5.329°）。42mm/12 m/s 打 10m 需 23.48°，飞行约 0.96s。
