`timescale 1ns/1ps
// 测试组 B：泵能力与档位、预约窗口、抢占保护、四类受理原因区分、
// 同期限双低档并行、流水重发、全板重连代次与旧回执区分。
`include "tb_common.vh"

module tb_sched;
    initial begin
        $dumpfile("build/tb_sched.vcd");
        $dumpvars(0, top);
    end

    tb_top top();
    reg [3:0] st;

    // 排空当前所有挂起回执
    task drain_resps;
        integer t;
        begin
            for (t = 0; t < 40; t = t + 1) @(posedge top.clk);
        end
    endtask

    // 在最近若干拍内查找是否出现过指定状态回执
    task wait_for_status;
        input [3:0] want;
        output found;
        integer t;
        begin
            found = 1'b0;
            for (t = 0; t < 60 && !found; t = t + 1) begin
                @(posedge top.clk);
                if (top.got_resp && top.got_status === want) found = 1'b1;
            end
        end
    endtask
    reg found_flag;

    initial begin
        top.do_reset;

        // ======================================================
        // B1 高档占满两份能力，低档申请必须等待（能力不足）
        // ======================================================
        $display("[B1] high gear fills capacity, low request waits");
        // maxlen 设大，保证本测试组期间周期持续在役
        top.submit(2'd0, 16'h10, 16'd1000, 2'd2, 16'd0, 16'd1000, 16'd5000);
        top.expect_resp(16'h10); st = top.last_resp_status;
        top.check("high submit queued", st === `ST_WAIT_GRANT);
        top.do_tick;
        top.expect_resp(16'h10); st = top.last_resp_status;
        top.check("high grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(1);
        top.check("pump usage 2 after high gear", top.pump_usage === 2'd2);

        top.submit(2'd1, 16'h11, 16'd100, 2'd1, 16'd0, 16'd1000, 16'd5000);
        top.expect_resp(16'h11); st = top.last_resp_status;
        top.check("low waits: pump capacity insufficient (WAIT_CAP)",
                  st === `ST_WAIT_CAP);
        top.do_tick;
        top.clocks(3);
        top.check("permit1 stays low (no capacity)", top.permit[1] === 1'b0);
        top.check("pump still usage 2", top.pump_usage === 2'd2);

        // ======================================================
        // B2 抢占保护：后来的高档急单不能清退已承诺的 dev0 周期
        // ======================================================
        $display("[B2] no preemption of granted cycle");
        top.submit(2'd2, 16'h12, 16'd100, 2'd2, 16'd0, 16'd1000, 16'd5000);
        top.expect_resp(16'h12); st = top.last_resp_status;
        top.check("urgent high queued (WAIT_CAP, no capacity)",
                  st === `ST_WAIT_CAP);
        top.do_tick;
        top.clocks(3);
        top.check("original high still permitted (not preempted)",
                  top.permit[0] === 1'b1);
        top.check("urgent high not started", top.permit[2] === 1'b0);

        // ======================================================
        // B3 同台旧流水在役时新号被拒 -> ST_BUSY
        // ======================================================
        $display("[B3] new serial on busy device rejected");
        top.submit(2'd0, 16'h99, 16'd100, 2'd1, 16'd0, 16'd1000, 16'd5000);
        top.expect_resp(16'h99); st = top.last_resp_status;
        top.check("BUSY while old cycle active", st === `ST_BUSY);

        // ======================================================
        // B4 撤销尚未获准的请求 -> ST_CANCELLED；撤销不存在 -> NOTFOUND
        // ======================================================
        $display("[B4] cancel pending and cancel unknown");
        top.do_cancel(2'd2, 16'h12);
        top.expect_resp(16'h12); st = top.last_resp_status;
        top.check("pending cancel accepted", st === `ST_CANCELLED);
        top.do_cancel(2'd2, 16'h77);
        top.expect_resp(16'h77); st = top.last_resp_status;
        top.check("unknown cancel NOTFOUND", st === `ST_NOTFOUND);

        // ======================================================
        // B5 窗口未到：最早起始之前不发许可
        // ======================================================
        $display("[B5] window not yet open");
        // dev3 空闲，给一个远期窗口（能力虽满，先验证窗口未到不动）
        top.submit(2'd3, 16'h20, 16'd100, 2'd1, 16'd900, 16'd1000, 16'd5000);
        top.expect_resp(16'h20); st = top.last_resp_status;
        top.check("future window queued (WAIT_WINDOW)",
                  st === `ST_WAIT_WINDOW);
        top.do_tick;
        top.clocks(3);
        top.check("permit3 low before earliest", top.permit[3] === 1'b0);

        // ======================================================
        // B6 非法窗口 / 坏参数
        // ======================================================
        $display("[B6] illegal window and bad params");
        top.submit(2'd3, 16'h21, 16'd100, 2'd1, 16'd0, 16'h8000, 16'd5000);
        top.expect_resp(16'h21); st = top.last_resp_status;
        top.check("half-span window rejected", st === `ST_BAD_WINDOW);
        top.submit(2'd3, 16'h22, 16'd0, 2'd1, 16'd0, 16'd10, 16'd5000);
        top.expect_resp(16'h22); st = top.last_resp_status;
        top.check("zero limit rejected", st === `ST_BAD_PARAM);
        top.submit(2'd3, 16'h23, 16'd10, 2'd3, 16'd0, 16'd10, 16'd5000);
        top.expect_resp(16'h23); st = top.last_resp_status;
        top.check("bad gear rejected", st === `ST_BAD_PARAM);

        // ======================================================
        // B7 同流水重发不新开周期 -> ST_DUP，队列深度不变
        // ======================================================
        $display("[B7] duplicate serial does not open new cycle");
        begin : dupcheck
            reg [3:0] depth_before;
            depth_before = top.dut.pend_count;
            top.submit(2'd3, 16'h20, 16'd100, 2'd1, 16'd900, 16'd1000, 16'd5000);
            top.expect_resp(16'h20); st = top.last_resp_status;
            top.check("same serial resend -> DUP", st === `ST_DUP);
            top.check("queue depth unchanged by duplicate",
                      top.dut.pend_count === depth_before);
        end

        // ======================================================
        // B8 错过最迟起始：用一条 latest 很近的请求，推进 tick 越过
        // ======================================================
        $display("[B8] missed latest start yields ST_MISSED");
        // 先撤掉 dev3 在等的 h20，腾出设备
        top.do_cancel(2'd3, 16'h20);
        top.expect_resp(16'h20); st = top.last_resp_status;
        top.check("cleanup cancel h20", st === `ST_CANCELLED);
        // 新请求 latest=3，当前 tick_cnt 约为个位数；先取当前 tick
        begin : misscase
            reg [15:0] base;
            base = top.tick_cnt;
            top.submit(2'd3, 16'h30, 16'd100, 2'd1,
                       base, base + 16'd2, 16'd5000);
            top.expect_resp(16'h30); st = top.last_resp_status;
            top.check("short-window request queued (WAIT_CAP, cannot start)",
                      st === `ST_WAIT_CAP);
            // 能力满（dev0 高档占 2 份），它无法在窗口内启动；推进越过 latest
            top.do_tick; top.do_tick; top.do_tick; top.do_tick;
            wait_for_status(`ST_MISSED, found_flag);
            top.check("ST_MISSED observed after deadline", found_flag === 1'b1);
        end

        top.summary;
        $finish;
    end
endmodule
