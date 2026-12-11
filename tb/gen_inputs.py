#!/usr/bin/env python3 -I
# 生成 ROM 回放输入（32 字 x 64 位），字格式遵循 protocol.md:
#   [63:56] 延迟拍数 [47:40] 类型 [39:24] 参数A [23:8] 参数B [7:0] 保留
#
# 回放专用字段约定（与 tb/replay_tb.v 对应）:
#   1 闸机   A=骑手
#            B[15:9]=班次编号 B[8]=沿(1进/0离) B[7:0]=业务时刻(低8位)
#   2 气象   相邻两条: (A=开始,B=告警编号) (A=结束,B=严重级)
#   3 边界   A=新业务日；第二次同值出现解释为"核对"
#   4 额度   A=业务日 B=名额
#   5/6      A=骑手
#   7 更正   相邻两条: (A=骑手,B=班次) (A=引用告警编号,B=0)
import csv
import os

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "inputs"))


def word(delay, etype, a, b):
    return ((delay & 0xFF) << 56) | ((etype & 0xFF) << 40) | \
           ((a & 0xFFFF) << 24) | ((b & 0xFFFF) << 8)


def gate(d, rider, shift, mark, edge_in):
    b = ((shift & 0x7F) << 9) | ((1 if edge_in else 0) << 8) | (mark & 0xFF)
    return word(d, 1, rider, b)


def weather(d1, d2, start, finish, aid, sev):
    return [word(d1, 2, start, aid), word(d2, 2, finish, sev)]


def corr(d1, d2, rider, shift, aid):
    return [word(d1, 7, rider, shift), word(d2, 7, aid, 0)]


# 站点1：时刻 [0,100)=业务日100，[100,200)=业务日101
# 班次编号：骑手10=1，骑手20=2，骑手30=3
scenario_a = [
    gate(4, 10, 1, 90, 1),   gate(2, 10, 1, 110, 0),   # 跨午夜 -> 101
    gate(2, 20, 2, 20, 1),   gate(2, 20, 2, 40, 0),    # 业务日100
    gate(2, 20, 2, 40, 0),                            # 重发同一离站沿
    word(3, 4, 100, 1), word(2, 4, 101, 1),
] + weather(3, 1, 20, 60, 101, 1) + weather(1, 1, 20, 60, 101, 1) + [
    word(3, 5, 20, 0), word(2, 6, 20, 0),
    word(3, 4, 100, 0),                               # 收紧到 0
] + weather(3, 1, 95, 110, 102, 2) + [
    gate(2, 30, 3, 100, 1), gate(2, 30, 3, 105, 0),   # 业务日101
    word(4, 4, 101, 2),                               # 放松到 2
    word(3, 3, 101, 0),                               # 边界：冻结 day100
] + corr(3, 1, 20, 2, 201) + [
    word(3, 3, 101, 0),                               # 核对
]

# 站点2（独立全新 DUT，基准业务日100）：
# 时刻 [0,100)=业务日100，[100,200)=业务日101
# 班次编号：骑手40=0x10，骑手30=0x11，骑手50=0x12
scenario_b = [
    gate(4, 40, 0x10, 20, 1), gate(2, 40, 0x10, 30, 0),
    gate(2, 30, 0x11, 25, 1), gate(2, 30, 0x11, 35, 0),
    gate(2, 50, 0x12, 90, 1), gate(2, 50, 0x12, 110, 0),  # 跨午夜 ->101
    word(3, 4, 100, 1), word(2, 4, 101, 1),
] + weather(3, 1, 10, 115, 301, 1) + [
    word(6, 4, 100, 2), word(4, 4, 100, 1),
    word(3, 5, 30, 0), word(2, 6, 30, 0),
    word(2, 5, 50, 0),
    word(6, 6, 50, 0),                                # 断电恢复后续办领取
    word(3, 3, 101, 0),                               # 边界：冻结 day100
] + corr(3, 1, 40, 0x10, 401) + [
    word(3, 3, 101, 0),                               # 核对
]


def emit(name, records, station):
    assert len(records) <= 32, name
    with open(os.path.join(OUT, name + ".hex"), "w") as f:
        for w in records:
            f.write("%016x\n" % w)
        for _ in range(32 - len(records)):
            f.write("0" * 16 + "\n")
    with open(os.path.join(OUT, name + ".csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["record", "delay_ticks", "type", "arg_a", "arg_b",
                     "station", "decoded"])
        for i, w in enumerate(records):
            etype = (w >> 40) & 0xFF
            a = (w >> 24) & 0xFFFF
            b = (w >> 8) & 0xFFFF
            if etype == 1:
                decoded = "rider=%d shift=%d edge=%s mark=%d" % (
                    a, (b >> 9) & 0x7F,
                    "IN" if b & 0x100 else "OUT", b & 0xFF)
            elif etype == 2:
                decoded = "start/end=%d id_or_sev=%d" % (a, b)
            elif etype == 4:
                decoded = "business_day=%d quota=%d" % (a, b)
            elif etype == 7:
                decoded = "rider_or_aid=%d shift_or_0=%d" % (a, b)
            elif etype == 3:
                decoded = "boundary/reconcile day=%d" % a
            else:
                decoded = "rider=%d" % a
            wr.writerow([i, (w >> 56) & 0xFF, etype, a, b, station, decoded])
    print("%s: %0d records" % (name, len(records)))


emit("subsidy_a", scenario_a, 1)
emit("subsidy_b", scenario_b, 2)
