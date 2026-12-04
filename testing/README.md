# 反比增益回归检查

`tgo_gain_test.c` 使用当前 `dart_config.h`，调用工程中的制导、角速度控制与舵面分配代码，检查：

- `t_go` 减半后的指令比例、原分档边界连续性和两轴各自的最大增益。
- 两轴分别使用各自的参考时间和增益上限，修改某轴参数不串到另一轴。
- 零时间、无效时间与最终角速度限幅。
- 丢帧保持历史不累乘增益，衰减结束和预测超时后指令归零。
- 距离 0.3 m、速度 5 m/s 时，新帧估计为 0.06 s，普通保持和预测保持不会将其抬回 0.30 s；预测退出分支也使用相同时间范围。
- 新帧估计、模型兜底和保持共用 `DART_GUIDANCE_TGO_EST_MIN_S/EST_MAX_S`，达到下限后不继续递减。
- 同一视觉偏差和速度下，仅改变距离时，指令与未饱和舵偏的变化。

最后一项以捕获项不衰减的配置为基准，按两轴各自参数检查指令比例，不要求在 `T_go=0.20 s` 时就达到最大倍率。近距回放以估计时间下限 0.03 s 为基准；改变时间范围或捕获项方案后应同步调整测试场景。验证两轴独立性时，应额外使用两轴参考时间和上限不相同的临时配置运行测试。

在已安装宿主机 GCC 的 PowerShell 中，从工程根目录执行：

```powershell
$tgo_test_exe = Join-Path ([System.IO.Path]::GetTempPath()) 'guided_dart_tgo_gain_test.exe'
gcc -std=c11 -Wall -Wextra -Werror -Icomponent testing/tgo_gain_test.c component/guidance.c component/ab_filter.c component/rate_control.c component/control_allocation.c -lm -o $tgo_test_exe
if ($LASTEXITCODE -ne 0) { throw '测试编译失败' }
& $tgo_test_exe
if ($LASTEXITCODE -ne 0) { throw '回归检查失败' }
```

固件编译仍使用 `cmake --build build -j 4`。以上检查验证软件行为，实际响应需按台架与飞行数据整定。
