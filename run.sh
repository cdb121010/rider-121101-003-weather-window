#!/bin/sh
set -eu
mkdir -p build
SCRIPT=$(readlink -f "$0")
case "${1:-}" in
    replay)
        case_name=${2:-normal}
        case "$case_name" in normal|boundary) ;; *) exit 2 ;; esac
        iverilog -g2005 -s trace_tb -P "trace_tb.FILE=\"samples/$case_name.hex\"" -o build/trace.vvp fixture/trace_rom.v fixture/trace_tb.v
        vvp build/trace.vvp
        test -s build/input.vcd
        ;;
    gen-inputs)
        python3 -I tb/gen_inputs.py
        ;;
    test)
        # 三时钟域自检：跨午夜/迟到告警/限额变化/去重/断电恢复/待更正/节拍
        iverilog -g2005 -o build/subsidy.vvp rtl/cdc_packet.v rtl/subsidy_control.v tb/subsidy_tb.v
        vvp build/subsidy.vvp
        ;;
    replay-subsidy)
        # 用协议编码的 ROM 输入实际驱动 DUT（a|b 两组场景）
        case_name=${2:-a}
        case "$case_name" in a|b) ;; *) echo "case must be a or b" >&2; exit 2 ;; esac
        station=1; [ "$case_name" = "b" ] && station=2
        iverilog -g2005 -o build/replay_$case_name.vvp fixture/trace_rom.v \
            rtl/cdc_packet.v rtl/subsidy_control.v tb/replay_tb.v \
            -P "replay_tb.FILE=\"tb/inputs/subsidy_$case_name.hex\"" \
            -P "replay_tb.STATION=$station"
        vvp build/replay_$case_name.vvp
        ;;
    synth-fixture)
        yosys -Q -p 'read_verilog fixture/trace_rom.v; hierarchy -check -top trace_rom; proc; select -assert-none t:$dlatch t:$adlatch; synth -top trace_rom; check -assert; write_json build/fixture.json' > build/fixture-synth.log
        test -s build/fixture.json
        ;;
    synth)
        shift
        top=${1:?top module required}
        shift
        test "$#" -ge 1
        yosys -Q -p "read_verilog $*; hierarchy -check -top $top; proc; select -assert-none t:\$dlatch t:\$adlatch; synth -top $top; check -assert; write_json build/netlist.json" > build/synth.log
        test -s build/netlist.json
        ;;
    all)
        sh "$SCRIPT" gen-inputs
        sh "$SCRIPT" test
        sh "$SCRIPT" replay-subsidy a
        sh "$SCRIPT" replay-subsidy b
        sh "$SCRIPT" synth subsidy_control rtl/cdc_packet.v rtl/subsidy_control.v
        ;;
    *) echo 'Usage:' >&2
       echo '  sh run.sh replay normal|boundary' >&2
       echo '  sh run.sh gen-inputs' >&2
       echo '  sh run.sh test' >&2
       echo '  sh run.sh replay-subsidy a|b' >&2
       echo '  sh run.sh synth-fixture' >&2
       echo '  sh run.sh synth TOP RTL...' >&2
       echo '  sh run.sh all' >&2
       exit 2 ;;
esac
