`timescale 1ns/1ps
// 测试组 D：压力复合工况。
// 一台高档占满两份能力且持续在役，期间三台设备的低档短窗、低档宽窗、后续高档
// 预约相互重叠。验证主机能据受理码区分：能力不足（等归属结束）、窗口未到、
// 错过期限；并验证高档显式结束释放能力后，重叠请求按窗口与能力正确启动、
// 已承诺低档不被后来的高档急单清退。
`include "tb_common.vh"

module tb_overlap;
    initial begin
        $dumpfile("build/tb_overlap.vcd");
        $dumpvars(0, top);
    end

    tb_top top();
    reg [3:0] st;
    reg [15:0] base;

    // 全局 MISSED 捕获：独立 always，避免任务级脉冲采样竞争
    reg ever_missed;
    initial ever_missed = 1'b0;
    always @(posedge top.clk) begin
        if (!top.rst_n)
            ever_missed <= 1'b0;
        else if (top.resp_valid && top.resp_status === `ST_MISSED)
            ever_missed <= 1'b1;
    end

    // negedge 驱动申请并等待该流水回执
    task submit_wait;
        input [1:0]  dev;
        input [15:0] sn;
        input [15:0] lim;
        input [1:0]  gear;
        input [15:0] early;
        input [15:0] late;
        input [15:0] maxlen;
        begin
            @(negedge top.clk);
            top.cmd_valid = 1'b1; top.cmd_op = `CMD_SUBMIT; top.cmd_dev = dev;
            top.cmd_sn = sn; top.cmd_arg0 = lim; top.cmd_arg1 = gear;
            top.cmd_arg2 = early; top.cmd_arg3 = late; top.cmd_arg4 = maxlen;
            @(negedge top.clk);
            top.cmd_valid = 1'b0; top.cmd_op = 4'd0;
            top.expect_resp(sn);
        end
    endtask

    task drain_responses;
        input integer quiet;
        integer idle;
        begin
            idle = 0;
            while (idle < quiet) begin
                @(posedge top.clk);
                if (top.got_resp) idle = 0;
                else idle = idle + 1;
            end
        end
    endtask

    initial begin
        top.do_reset;

        // ======================================================
        // D1 高档 C 占满两份能力并持续在役（maxlen 足够大，覆盖整个测试前段）
        // ======================================================
        $display("[D1] overlapping reservations while high gear occupies pump");
        base = top.tick_cnt;
        submit_wait(2'd0, 16'hC0, 16'd1000, 2'd2,
                    base, base + 16'd200, 16'd9000);
        st = top.last_resp_status;
        top.check("high C ready WAIT_GRANT", st === `ST_WAIT_GRANT);
        top.do_tick;
        drain_responses(4);
        top.check("high C permitted, full capacity",
                  top.permit[0] === 1'b1 && top.pump_usage === 2'd2);

        // dev1 低档短窗，窗口当前即开，但能力满 -> WAIT_CAP
        submit_wait(2'd1, 16'hA0, 16'd100, 2'd1,
                    base, base + 16'd6, 16'd6);
        st = top.last_resp_status;
        top.check("short-window low -> WAIT_CAP (capacity/attribution)",
                  st === `ST_WAIT_CAP);

        // dev2 低档宽窗，最早起始在未来 -> WAIT_WINDOW
        submit_wait(2'd2, 16'hB0, 16'd100, 2'd1,
                    base + 16'd30, base + 16'd60, 16'd24);
        st = top.last_resp_status;
        top.check("wide-window low future -> WAIT_WINDOW",
                  st === `ST_WAIT_WINDOW);

        // dev3 后续高档，窗口当前即开但能力满 -> WAIT_CAP
        submit_wait(2'd3, 16'hC1, 16'd100, 2'd2,
                    base, base + 16'd200, 16'd8);
        st = top.last_resp_status;
        top.check("follow-on high window-open -> WAIT_CAP",
                  st === `ST_WAIT_CAP);

        // ======================================================
        // D2 短窗在能力持续占用下到期 -> ST_MISSED（确定错过期限）
        // ======================================================
        $display("[D2] short-window request misses deadline while capacity held");
        ever_missed = 1'b0;
        // 高档 maxlen 很大，能力不释放；推进 tick 越过短窗 latest=base+6
        repeat (10) top.do_tick;
        top.clocks(4);
        top.check("short-window low yields MISSED", ever_missed === 1'b1);
        top.check("high C still holds capacity (no accidental release)",
                  top.permit[0] === 1'b1 && top.pump_usage === 2'd2);

        // ======================================================
        // D3 显式撤销高档并排水，能力释放后重叠请求按窗口/能力启动
        // ======================================================
        $display("[D3] capacity released after explicit cancel and drain");
        top.do_cancel(2'd0, 16'hC0);
        top.clocks(2);
        top.do_drain(2'd0);
        top.clocks(16); // 尾量窗口 + 排水闭锁
        top.check("high cycle released (dev0 idle)",
                  top.dut.busy_w[0] === 1'b0);

        // 推进 tick 到宽窗(dev2 earliest=base+30)与后续高档(dev3)窗口均打开
        repeat (24) top.do_tick;
        drain_responses(5);
        top.check("overlapping reservation started after capacity release",
                  (top.permit[2] === 1'b1) || (top.permit[3] === 1'b1));

        // ======================================================
        // D4 已承诺低档不被后来的高档急单清退
        // ======================================================
        $display("[D4] granted low gear is not preempted by urgent high");
        if (top.permit[2] !== 1'b1) begin
            repeat (8) top.do_tick;
            drain_responses(4);
        end
        top.check("wide-window low granted", top.permit[2] === 1'b1);
        // dev0 已空闲，提交高档急单；不能清退在役的 dev2 低档
        submit_wait(2'd0, 16'hC2, 16'd100, 2'd2,
                    top.tick_cnt, top.tick_cnt + 16'd20, 16'd9000);
        st = top.last_resp_status;
        top.check("urgent high cannot preempt (WAIT_CAP or WAIT_GRANT)",
                  (st === `ST_WAIT_CAP) || (st === `ST_WAIT_GRANT));
        top.do_tick;
        drain_responses(4);
        top.check("dev2 low still permitted after urgent high",
                  top.permit[2] === 1'b1);

        top.summary;
        $finish;
    end
endmodule
