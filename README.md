# 特殊天气骑手补助的班次边界与授予确认

用于新型就业形态服务权益终端的数字硬件工程。

`protocol.md` 说明接口信息和合成来件。`samples` 中的输入为本地合成事件，可替换为其他号码、时序及有效范围。环境需 Icarus Verilog 11.0、Yosys 0.23 和 POSIX shell。

## 目录

| 路径 | 内容 |
|---|---|
| `rtl/cdc_packet.v` | 单字电平准确的跨时钟域四相握手（toggle/ack，两级同步） |
| `rtl/subsidy_control.v` | 补助控制顶层：班次表、告警表、限额表、待更正队列、8 拍轮询 FSM |
| `tb/subsidy_tb.v` | 三时钟域自检测试台（两组场景 + 节拍测试，30 项断言） |
| `tb/replay_tb.v` | 用协议编码 ROM 输入实际驱动 DUT 的回放测试台 |
| `tb/gen_inputs.py` | 生成两组协议格式输入（`tb/inputs/*.hex` 与 `*.csv`） |
| `fixture/` | 原有输入 ROM 与回放脚手架 |

## 一键运行

```sh
sh run.sh all          # 生成输入 -> 自检 -> 两组 ROM 回放 -> Yosys 综合
```

分步入口：

```sh
sh run.sh gen-inputs              # 生成 tb/inputs/subsidy_{a,b}.hex/.csv
sh run.sh test                    # 三时钟域自检（ALL CHECKS PASSED）
sh run.sh replay-subsidy a        # ROM 回放场景 A
sh run.sh replay-subsidy b        # ROM 回放场景 B
sh run.sh synth subsidy_control rtl/cdc_packet.v rtl/subsidy_control.v
sh run.sh replay normal|boundary  # 原有脚手架回归
sh run.sh synth-fixture           # 仅综合输入 ROM
```

## 设计如何落实业务规则

- **业务日由退出时刻决定**：离站事件按其业务时刻经 `bdate_of` 归到退出时刻所在业务日；跨午夜班次（时刻跨过 `DAY_TICKS` 边界）不会被电路收件日期误分到次日。
- **重叠判定**：圆环区间 `interval_overlap` 支持跨 0 刻度（跨午夜）告警；只有「进站+离站均已核实」且与同站点有效告警时段重叠的班次才合格。
- **限额语义**：已展示 `CLAIM`/`LOCKED`/`REDEEM` 计入承诺数，限额收紧不取消既有授权；`PENDING`/`FULL` 每轮按当前剩余名额重新判断，放松后可转 `CLAIM`。
- **号码次序**：phase 7 仲裁在合格的未展示班次中取骑手号码最小者，每轮授予一名，多轮收敛。
- **去重**：闸机按 `(站点,骑手,班次)` 匹配，同一沿只处理一次；气象按 `(站点,告警编号)` 去重，重发不重复入表。
- **迟到更正**：指向已结账（`closed`）上一日清单时只在班次挂 `corr` 标志并入待更正队列，不原地改写；下一次核对（`rc_valid`）才办理并出队。
- **断电恢复**：`warm_rst_n` 仅复位节拍与流水线，授权/告警/限额/更正表全部保留，查询端口可区分已兑现、未领取（`LOCKED`）与待更正（`q_corr`）。
- **8 拍一轮**：`phase` 自由运行，phase 0..6 扫描槽位、phase 7 统一提交；气象输入连续变化只进入暂存/CDC，不阻塞节拍，节拍测试验证相邻 `round_tick` 恒隔 8 个时钟。
- **授权查询**：`N_SLOTS=8`（≥4）个班次槽全部可经 `q_index` 组合读回。

## 两组输入场景

- **场景 A（`subsidy_a`）**：跨午夜班次、告警迟到、限额先收紧到 0 再放松、闸机/告警重发去重、已兑现授权保护、上一日清单待更正与核对。
- **场景 B（`subsidy_b`）**：同站多人同时合格的号码次序授予、限额放松再收紧、断电恢复后续办未领取授权、跨午夜业务日、待更正在下一次核对时清除。

## 综合

`sh run.sh synth ...` 经 Yosys 完成 `hierarchy -check`、`proc` 后的锁存器断言（`select -assert-none t:$dlatch t:$adlatch`）、`synth` 与 `check -assert`，网表写入 `build/netlist.json`。当前结果：零推断锁存器、`check` 报告 0 问题。
