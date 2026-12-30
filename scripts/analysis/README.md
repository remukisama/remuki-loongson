# 转向日志与弯道诊断

在仓库根目录使用 Python 3.10 或更高版本，无需第三方库。工具仅读取日志或接收 UDP，不向车发包，不修改 PID。

## 回放

```bash
python scripts/analysis/analyze_t06_curve_log.py debug/captures/remote_logs/race_continuous_diff_v1_10s.log
```

可传多个文件。同一格式的记录会合并统计，建议分开分析不同车速或不同参数的场次。不要同时传入同一轮的终端日志和 UDP 日志，否则同一帧可能统计两次。

- `dev` 对应当前终端的 `[steer]` 和 UDP 的 `steer,`。两者均使用 `dRaw`、`dCmd`、`dLim`。
- `legacy` 对应历史 `[steer]`，使用 `d0`、`diff`、`cap`。
- `T06` 对应旧 Demo 33 的 `[T06] Raw:...` 逐帧输出。只有 `[T06_SUMMARY]` 的文件不能用于逐帧统计。

## 实时接收

当前竞赛配置默认关闭转向遥测。仅在需要采集的调试版本中，检查 [car_config.hpp](../../user_app/include/car_config.hpp) 的 `kSteerDebugPrintEnable`、`kRaceTelemetryUdpHost` 和 `kRaceTelemetryUdpPort`。开发板上实际运行的程序必须已启用该输出，目标地址需与上位机接收网卡匹配。无需恢复旧版 `--mode=tune`。

以下示例采用当前源码中的上位机目标地址和端口。接收前请按实际网卡调整。可用 `--source` 加开发板 IPv4 地址筛选来源，特别是同一网络有多辆车时。

```bash
python scripts/analysis/analyze_t06_curve_log.py --udp 192.168.145.22 --port 8080 --seconds 30 --save steer-run.log
```

每 5 秒打印一次累计统计，到时或按 Ctrl+C 输出最终结果。只保存解析成功的原始转向记录，已有同名文件时拒绝覆盖。省略 `--save` 则不写文件。UDP 无序号，统计只覆盖实际收到的记录，无法判断网络丢包数。

## 判读

下列阈值用于筛选复查样本，不能证明控制故障。它们不影响车端参数。

1. 原始或处理后视觉偏差绝对值达到 5 px 即记为转弯候选，可用 `--turn-px` 调整。每种格式不足 10 条候选时不输出比例。候选数量按采样行计算，一个弯道通常对应多行。
2. 各比例以同一格式下全部转弯候选为分母。先复查 IMU 无效和 `off ≥ 35` 的记录。十字或环岛也可能出现丢线。IMU 无效帧不计入角速度误差大于 20°/s 的分子。
3. 当前格式中，任一侧轮速误差绝对值超过 0.20 m/s 时计数。旧格式按原始数值比较，单位及精度可能不同，请勿跨版本直接比较。
4. 当前格式中，若 `|dRaw| - |dCmd| > 0.08 m/s`，记录差速缩小。若同时 `dLim > 0` 且 `|dCmd|` 与 `dLim` 相差不超过 0.0011 m/s，则记录触顶。其他情况须结合换向、变化率、死区和环岛保护判断。仅凭此项不能断定最低内轮速度限制。旧格式直接统计原始 Cap 标志。

退出码 0 表示存在有效记录，1 表示无有效记录，2 表示参数或文件、套接字错误。运行回归测试可用 `python -B -m unittest discover -s scripts/analysis -v`。
