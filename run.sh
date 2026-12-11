#!/bin/sh
set -eu
mkdir -p build
case "${1:-}" in
    replay)
        case_name=${2:-normal}
        case "$case_name" in normal|boundary) ;; *) echo "Unknown case" >&2; exit 2 ;; esac
        iverilog -g2005 -s trace_tb -P "trace_tb.FILE=\"samples/$case_name.hex\"" -o build/trace.vvp fixture/trace_rom.v fixture/trace_tb.v
        vvp build/trace.vvp
        test -s build/input.vcd
        ;;
    pins)
        case "${2:-normal}" in normal) boundary=0 ;; boundary) boundary=1 ;; *) exit 2 ;; esac
        iverilog -g2005 -s pin_tb -P pin_tb.BOUNDARY=$boundary -o build/pin.vvp fixture/pin_tb.v
        vvp build/pin.vvp
        test -s build/pins.vcd
        ;;
    environment)
        case "${2:-normal}" in normal) boundary=0 ;; boundary) boundary=1 ;; *) exit 2 ;; esac
        iverilog -g2005 -s environment_tb -P environment_tb.BOUNDARY=$boundary -o build/environment.vvp fixture/environment_tb.v
        vvp build/environment.vvp
        test -s build/environment.vcd
        ;;
    synth-fixture)
        yosys -Q -p 'read_verilog fixture/trace_rom.v; hierarchy -check -top trace_rom; proc; select -assert-none t:$dlatch t:$adlatch; synth -top trace_rom; check -assert; write_json build/fixture.json' > build/fixture-synth.log
        test -s build/fixture.json
        tail -n 28 build/fixture-synth.log
        ;;
    test)
        # 产品 RTL 的三组波形自测（自检断言，失败返回非零）
        set -- meter sched cap overlap
        RTL="rtl/skid_fifo2.v rtl/meter_sync.v rtl/wash_engine.v rtl/pump_scheduler.v rtl/record_store.v rtl/wash_controller.v"
        fail=0
        for t in "$@"; do
            echo "==== testbench: $t ===="
            iverilog -g2005 -Irtl -Itb -o "build/tb_$t.vvp" $RTL "tb/tb_$t.v"
            if vvp "build/tb_$t.vvp"; then
                echo "---- $t PASSED"
            else
                echo "---- $t FAILED" >&2
                fail=1
            fi
        done
        exit "$fail"
        ;;
    synth)
        shift
        top=${1:?top module required}
        shift
        test "$#" -ge 1
        yosys -Q -p "read_verilog -Irtl $*; hierarchy -check -top $top; proc; select -assert-none t:\$dlatch t:\$adlatch; synth -top $top; check -assert; write_json build/netlist.json; stat" > build/synth.log
        test -s build/netlist.json
        tail -n 30 build/synth.log
        ;;
    *) echo 'Usage: sh run.sh replay normal|boundary; sh run.sh synth-fixture; sh run.sh test; sh run.sh synth TOP RTL...' >&2; exit 2 ;;
esac
