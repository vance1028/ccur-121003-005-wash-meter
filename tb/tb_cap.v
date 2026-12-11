`timescale 1ns/1ps
// 测试组 C：同期限双低档并行、主机停读/恢复与回执不丢、96 条容量与溢出、
// 全板重连代次与旧回执区分、恢复后对账上个流水与新请求。
`include "tb_common.vh"

module tb_cap;
    initial begin
        $dumpfile("build/tb_cap.vcd");
        $dumpvars(0, top);
    end

    tb_top top();
    reg [3:0] st;
    integer n;

    // 发一条主机命令（通用）
    task host_cmd;
        input [3:0] op;
        input [1:0] dev;
        input [15:0] sn;
        input [15:0] a0;
        input [1:0]  a1;
        begin
            @(negedge top.clk);
            top.cmd_valid = 1'b1; top.cmd_op = op; top.cmd_dev = dev;
            top.cmd_sn = sn; top.cmd_arg0 = a0; top.cmd_arg1 = a1;
            @(negedge top.clk);
            top.cmd_valid = 1'b0; top.cmd_op = 4'd0;
            @(posedge top.clk);
        end
    endtask

    // 排空当前挂起回执：连续 quiet 个空拍后认为总线已静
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

    // negedge 驱动申请并同步等待该流水的受理回执（避免回执脉冲被错过）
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

    initial begin
        top.do_reset;

        // ======================================================
        // C1 同期限、相互独立的两个低档可在同一窗口并行启动（占满 2 份）
        // ======================================================
        $display("[C1] two equal-deadline low gears start in parallel");
        submit_wait(2'd0, 16'hA0, 16'd100, 2'd1, 16'd0, 16'd100, 16'd9000);
        st = top.last_resp_status;
        top.check("dev0 queued WAIT", st === `ST_WAIT_GRANT);
        submit_wait(2'd1, 16'hA1, 16'd100, 2'd1, 16'd0, 16'd100, 16'd9000);
        st = top.last_resp_status;
        top.check("dev1 queued WAIT", st === `ST_WAIT_GRANT);
        top.do_tick; // 触发一轮发放：低档相位连续授予两条
        drain_responses(4); // 排空两个 ACCEPT 授予回执
        top.check("dev0 permitted", top.permit[0] === 1'b1);
        top.check("dev1 permitted", top.permit[1] === 1'b1);
        top.check("two low gears use full capacity 2", top.pump_usage === 2'd2);
        // 第三个低档此刻无法承诺
        submit_wait(2'd2, 16'hA2, 16'd100, 2'd1, 16'd0, 16'd100, 16'd9000);
        st = top.last_resp_status;
        top.check("third low cannot commit: WAIT_CAP at full capacity",
                  st === `ST_WAIT_CAP);
        top.do_tick; top.clocks(3);
        drain_responses(3);
        top.check("dev2 not started (capacity bound)", top.permit[2] === 1'b0);

        // ======================================================
        // C2 主机停读 64 拍：期间四路每 8 拍各来脉冲，回执/记录不丢
        // ======================================================
        $display("[C2] host pauses 64 ticks, pulses every 8 ticks, no loss");
        begin : pause
            integer t;
            // dev0/dev1 在役，给它们制造脉冲；dev2/dev3 空闲产生未归属
            for (t = 0; t < 64; t = t + 1) begin
                @(posedge top.clk);
                if ((t % 8) == 0) begin
                    top.meter_async[2] = 1'b1;
                    top.meter_async[3] = 1'b1;
                end
                if ((t % 8) == 4) begin
                    top.meter_async[2] = 1'b0;
                    top.meter_async[3] = 1'b0;
                end
            end
        end
        top.clocks(4);
        // 恢复后仍能读到未归属记录
        top.rewind_rec(2'd1);
        top.read_rec(2'd1);
        top.check("orphan records survive host pause",
                  top.rec_rd_valid === 1'b1);
        top.check("overflow not asserted under normal load",
                  top.overflow === 1'b0);

        // ======================================================
        // C3 96 条容量：灌满后溢出标记置位且环形覆盖、查询不阻塞
        // ======================================================
        $display("[C3] 96-record capacity and overflow flag");
        begin : fill
            integer m;
            // dev3 空闲，连续产生 >96 个有效脉冲，每个一条未归属记录
            for (m = 0; m < 100; m = m + 1)
                top.make_pulses(2'd3, 1);
            top.clocks(8);
        end
        top.check("overflow sticky flag set after >96 records",
                  top.overflow === 1'b1);
        top.rewind_rec(2'd2);
        top.read_rec(2'd2);
        top.check("records still queryable after overflow",
                  top.rec_rd_valid === 1'b1);

        // ======================================================
        // C4 全板重连：旧回执带旧代次可区分，新周期用新代次
        // ======================================================
        $display("[C4] reconnect epoch distinguishes old receipts");
        top.check("epoch 0 before reconnect", top.epoch === 4'd0);
        // 读一条旧记录，确认标记为旧代次（重连前先记住其代次）
        top.rewind_rec(2'd2);
        top.read_rec(2'd2);
        top.check("pre-reconnect record epoch old flag low",
                  top.rec_rd_epoch_old === 1'b0);
        // 执行全板重连
        host_cmd(`CMD_RECONNECT, 2'd0, 16'd0, 16'd0, 2'd0);
        top.clocks(2);
        top.check("epoch incremented after reconnect", top.epoch === 4'd1);
        top.check("all engines idle after reconnect", top.dut.busy_w === 4'd0);
        top.check("permits cleared after reconnect", top.permit === 4'd0);
        // 旧记录仍可查，但被标记为旧代次
        top.rewind_rec(2'd2);
        top.read_rec(2'd2);
        top.check("old record now flagged as previous epoch",
                  top.rec_rd_epoch_old === 1'b1);
        top.check("old record status EPOCH_OLD",
                  top.rec_rd_status === `ST_EPOCH_OLD);

        // ======================================================
        // C5 重连后新周期：账单带新代次，且能与旧流水号区分
        // ======================================================
        $display("[C5] post-reconnect cycle uses new epoch, serials reconciled");
        // 重连后旧流水号 A0 不再占用设备，可重新提交（即便同号也按新代次处理）
        top.submit(2'd0, 16'hA0, 16'd2, 2'd1, 16'd0, 16'd100, 16'd9000);
        top.expect_resp(16'hA0); st = top.last_resp_status;
        top.check("old serial reusable after reconnect (not BUSY)",
                  st === `ST_WAIT_GRANT);
        top.do_tick;
        top.expect_resp(16'hA0); st = top.last_resp_status;
        top.check("post-reconnect grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(1);
        top.make_pulses(2'd0, 2); // 达额度
        top.clocks(2);
        top.clocks(14);           // 尾量窗口结束出账单
        top.rewind_rec(2'd0);
        begin : findnew
            integer tries; reg found_new;
            found_new = 0;
            // 池可能已被 C3 灌满，需遍历整个 96 条容量
            for (tries = 0; tries < 96 && !found_new; tries = tries + 1) begin
                top.read_rec(2'd0);
                if (top.rec_rd_valid &&
                    top.rec_sn(top.rec_rd_data) === 16'hA0 &&
                    top.rec_epoch(top.rec_rd_data) === 4'd1) begin
                    found_new = 1;
                    top.check("new-epoch bill count 2",
                              top.rec_count(top.rec_rd_data) === 16'd2);
                    top.check("new-epoch bill not flagged old",
                              top.rec_rd_epoch_old === 1'b0);
                end
                if (!top.rec_rd_valid) tries = 96; // 读到池尾
            end
            top.check("post-reconnect bill located", found_new === 1'b1);
        end

        // ======================================================
        // C6 常态累计只随归属脉冲改变，可经 STATS 查询
        // ======================================================
        $display("[C6] per-device totals query");
        begin : statwait
            integer t; reg got_stats;
            got_stats = 1'b0;
            // negedge 驱动命令，随后逐 posedge 监测那一拍的回执
            @(negedge top.clk);
            top.cmd_valid = 1'b1; top.cmd_op = `CMD_STATS; top.cmd_dev = 2'd0;
            top.cmd_sn = 16'd0; top.cmd_arg0 = 16'd0; top.cmd_arg1 = 2'd0;
            for (t = 0; t < 6 && !got_stats; t = t + 1) begin
                @(posedge top.clk); #1;
                if (t == 0) begin
                    @(negedge top.clk);
                    top.cmd_valid = 1'b0; top.cmd_op = 4'd0;
                end
                if (top.resp_valid && top.resp_status === `ST_ACCEPT &&
                    top.resp_dev === 2'd0) begin
                    got_stats = 1'b1;
                    top.check("STATS returns dev0 accumulated total",
                              top.resp_sn === 16'd2);
                end
            end
            top.check("STATS response observed", got_stats === 1'b1);
        end

        top.summary;
        $finish;
    end
endmodule
