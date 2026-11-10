# A 的货物识别、抓取与指示灯

当前实现可以在电脑上接入主状态机测试；没有启用 GPIO，也没有向控制板上传。抓手机构尚未确定，因此动作目标使用逻辑名称，不预设舵机角度、直线执行器行程、引脚或运动方向。所有示例数值和反馈均为合成数据。

## 代码入口

| 文件 / 类 | 职责 |
| --- | --- |
| `cargo.PolarityBands` | 用实测、已标注 N/S 的读数建立不重叠识别区间 |
| `cargo.CargoRecognizer` | 区分 N / S / EMPTY / UNKNOWN，并连续确认读数 |
| `cargo.ActionStep` / `CargoController` | 按到位反馈执行可配置抓取、放下动作；每步有超时 |
| `cargo.PackageVerifier` | 动作结束后重新采样，确认货物已可靠夹持或已释放 |
| `indicators.StateIndicators` | 红 N、绿 S、显式黄灯策略及非阻塞闪烁 |
| `drivers.ports` | 包装已经创建的 ADC、数字输入和隔离灯输出对象；不分配引脚 |
| `tools.simulate_cargo` | 将上述控制逻辑接到 Mission，使用合成底层输入完整演示 |

## 识别规则与标定

传感器端口每次 `sample()` 返回 `(present, hall)`。`present` 必须为 `True`、`False` 或 `None`：分别表示确认有货、确认无货、无法确定。`hall` 是与标定区间相同单位的原始数值。

- 只有确认有货、且 Hall 读数落在标定的 N/S 区间，才识别为相应极性。
- 确认无货才能返回 EMPTY；Hall 中性值、弱磁场、区间之外、NaN 或缺失值均不能证明空位。
- 没有有无货物的有效证据时返回 UNKNOWN，不猜测、不抓取。presence 证据可来自已验证的检测方法，不指定必须购买哪种传感器。
- 默认连续两次一致才确认 N/S 或 EMPTY。噪声与极性变化会打断连续记录；每次确认后消费这组记录。
- Mission 到达每个取货点后调用新增的 `cargo.begin_inspection()`，清空上一站的部分记录及抓取许可。B 的导航接口没有变化。

使用 `PolarityBands.from_samples(north_samples, south_samples, margin)` 建立区间。已知 N/S 的样品、采样位置/方向、噪声余量必须来自实际安装状态；代码不假设 N 对应更高或更低电压。区间重叠会拒绝配置。无货状态也要采集验证，但不能直接把它的平均值当作 EMPTY 判据。

`CargoRecognizer.confirmations` 必须不大于 Mission 的 `Limits.inspect_attempts`，并留出噪声重试余量；取样间隔由 `Limits.inspect_interval_ms` 控制。默认两次确认、最多三次尝试是软件初值。采样端口必须提供当前观测，不能把传感器缓存的同一旧样本当成多次独立证据。

## 抓取控制：机构确定后只替换动作与端口

配置分别传入非空 `pick_steps`、`drop_steps`，每项为 `ActionStep("逻辑目标", timeout_ms)`。例如演示使用 close → carry 和 place → open；这不是已经确认的真实动作顺序。机构定案后由 A 与机械负责人约定动作目标的含义、安全范围和运输高度。

| 端口方法 | 必须保证 |
| --- | --- |
| `actuator.command(target)` | 发起一个动作并立即返回；目标到具体执行器输出的映射由机构适配器实现 |
| `actuator.poll(target)` | 由实际到位反馈返回 RUNNING / DONE / ERROR；DONE 包括安全保持，不能仅因为已发指令或时间到了 |
| `actuator.stop()` | 立即取消运动并采用机械确认的保持/支撑方案；不得默认张开或释放货物，也不能一概用零 PWM 代替保持 |
| `verifier.begin(action)` | 所有动作到位后清空旧的货物状态确认记录 |
| `verifier.verify(action)` | 根据货物已可靠夹持 / 已释放的证据返回 RUNNING / DONE / ERROR |
| `verifier.read_secured()` | 读取当前持货证据，供运输中监测和卸货前复核，独立于抓放动作的确认计数 |

内置 `PackageVerifier` 接收 `inputs.secured()`。True 表示确认货物被夹持，False 表示确认夹具中无货，None 表示反馈不确定或不可用。动作结束后默认需要两次连续匹配。夹爪闭合或舵机角度只证明机构状态，持货反馈需要实测能区分夹住货物和空夹。抓放动作缺少完成反馈时会超时报错。

PICK 需要新鲜且确认的 N/S 识别和空载状态。运输中，Mission 在每次导航更新前调用 `cargo.check_holding()` 读取当前夹持证据。确认失货立即停车，反馈不确定或无效也会进入故障。到达仓位后，`start(DROP)` 在首个执行器命令前再取一次样本，只有确认仍持货才会卸货。失败的这一件不计数，已完成的交付保留。控制器每次 `update()` 最多推进一个阶段。

`holding` 记录已验证的货物状态。动作中或反馈不确定时为 None，确认失货后为 False。`initially_holding` 必须显式声明，实际启动前要核对货物状态。停止和故障会锁存，检查机构和货物后创建新控制器并从已知导航位置重新开始。

每步和货物确认各自有 deadline；时间只触发错误，不触发成功。Mission 还有整个 PICK/DROP 的 `cargo_timeout_ms`，必须覆盖所有步骤与确认的总耗时并留出轮询余量。所有计时使用 `clock.diff_ms`，配置时限需小于板上 ticks 周期的一半，并保持及时轮询。

## 指示灯

`StateIndicators(outputs, clock, policy, blink_half_period_ms)` 接收 `AmberPolicy(waiting, active, stopped)`。waiting 和 active 必须显式选择 OFF / ON / BLINK；stopped 只能 ON / OFF，因为主循环在终止后不再刷新。课程关于黄灯起点区的冲突仍待澄清，代码没有默认实机策略。演示的 OFF / BLINK / OFF 仅用于测试。

N 对应常亮红灯，S 对应常亮绿灯，未识别时两者关闭；停止时保留已识别的极性。`set_state()` 立即应用，`update()` 根据时钟刷新黄灯，重复相同输出不会重复写入。停止会锁存，写入异常交给 Mission 处理，并允许停止路径重试。

`IsolatedIndicatorOutputs` 按先关旧色、再开新色的顺序写输出，接收显式的三个有效电平配置。构造函数不写引脚；上电初始电平、实际光耦隔离和输出失效状态仍由电子负责人确认，软件不能证明电路安全。

## 本地验证

```console
python -m unittest discover -s tests -v
python -m tools.simulate_cargo
python -m tools.simulate_cargo --scenario noise
python -m tools.simulate_cargo --scenario empty
python -m tools.simulate_cargo --scenario unknown
python -m tools.simulate_cargo --scenario stop
python -m tools.simulate_cargo --scenario stalled
python -m tools.simulate_cargo --scenario no_feedback
python -m tools.simulate_cargo --scenario release_failed
```

最后三个场景应 FAULT、退出码 1；没有确认的抓取不会去仓库，没有确认的释放不会增加交付计数。测试还覆盖动作各阶段停止、输入/输出异常、跨站读数重置、超时和 tick 回绕。这些均是电脑合成反馈，不能当作实车夹持成功、物理交付、灯光合规或固件兼容证据。

## 机构确认后的下一步

1. 与机械/电子负责人确定机构类型、动作范围、可靠夹持/释放证据和停止保持方式。
2. 核对接线/隔离；实现上述执行器端口，不导入学校会立即运动的演示脚本。
3. 采集真实 Hall / presence / 夹持数据，填入标定和动作配置；演示值不能直接上车。
4. 分别验证空位、两种极性、不同方块、卡住/未抓稳/未释放、每阶段停止，以及带货运输高度与稳定性。
5. 与 B 联调：ARRIVED 必须代表停稳对齐，PICK/DONE 后才能发车；DROP/DONE 后才计数。无需填写场地尺寸。
