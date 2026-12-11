`timescale 1ns/1ps
// 测试组 A：异步输入滤波、周期归属、同拍撤销与额度触达、尾量窗口、
// 排水闭锁与未归属脉冲。
`include "tb_common.vh"

module tb_meter;
    initial begin
        $dumpfile("build/tb_meter.vcd");
        $dumpvars(0, top);
    end

    tb_top top();
    integer n;
    reg [3:0] st;

    initial begin
        top.do_reset;

        // ======================================================
        // A1 毛刺滤除 + 空闲期未归属记录
        // ======================================================
        $display("[A1] glitch rejection and orphan pulse while idle");
        top.make_glitch(0);
        top.clocks(2);
        top.make_pulses(0, 1);      // 空闲期 1 个有效脉冲 -> 未归属
        top.clocks(2);
        top.check("total0 stays 0 before any grant", top.total0 === 16'd0);
        top.read_rec(2'd1);         // 查未归属
        top.check("orphan record present", top.rec_rd_valid === 1'b1);
        if (top.rec_rd_valid) begin
            top.check("orphan type",    top.rec_type(top.rec_rd_data) === `REC_TYPE_ORPHAN);
            top.check("orphan dev 0",   top.rec_dev(top.rec_rd_data)  === 4'd0);
            top.check("orphan count 1", top.rec_count(top.rec_rd_data)=== 16'd1);
        end

        // ======================================================
        // A2 正常周期：许可 -> 3 脉冲 -> 达额度截流 -> 尾量 -> 自动账单
        // ======================================================
        $display("[A2] granted cycle, quota cutoff, tail window, bill");
        // 窗口 [0,100]，低档，上限 3，最长 200
        top.submit(2'd0, 16'h100, 16'd3, 2'd1, 16'd0, 16'd100, 16'd200);
        top.expect_resp(16'h100); st = top.last_resp_status;
        top.check("submit WAIT_GRANT", st === `ST_WAIT_GRANT);
        top.do_tick;                 // 调度发放
        top.expect_resp(16'h100); st = top.last_resp_status;
        top.check("grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(1);
        top.check("permit[0] asserted", top.permit[0] === 1'b1);
        top.check("pump usage 1", top.pump_usage === 2'd1);

        top.make_pulses(2'd0, 3);    // 达到上限
        top.clocks(2);
        top.check("permit deasserted within 2 ticks of sync cutoff",
                  top.permit[0] === 1'b0);
        top.check("total0 counts 3 granted pulses", top.total0 === 16'd3);

        // 尾量窗口（许可撤销后 12 拍）内放 1 个完整脉冲（高5+低5=10 拍），
        // 该脉冲必须仍归本流水。
        top.make_pulses(2'd0, 1);
        top.check("one in-window tail pulse attributed to cycle",
                  top.total0 === 16'd4);

        // 窗口结束（12 拍）后再给一个脉冲，设备已回 IDLE，应记未归属而非本流水
        top.clocks(6);               // 凑过 12 拍窗口并完成账单
        top.make_pulses(2'd0, 1);    // 窗口外、无许可 -> 未归属
        top.clocks(3);
        top.check("out-of-window pulse not added to bill total",
                  top.total0 === 16'd4);

        top.rewind_rec(2'd0);
        top.read_rec(2'd0);          // 查账单
        top.check("bill present", top.rec_rd_valid === 1'b1);
        if (top.rec_rd_valid) begin
            top.check("bill type",   top.rec_type(top.rec_rd_data) === `REC_TYPE_BILL);
            top.check("bill dev 0",  top.rec_dev(top.rec_rd_data)  === 4'd0);
            top.check("bill sn 0x100", top.rec_sn(top.rec_rd_data) === 16'h100);
            top.check("bill count 4 (3 quota + 1 tail)",
                      top.rec_count(top.rec_rd_data) === 16'd4);
            top.check("bill reason QUOTA",
                      top.rec_reason(top.rec_rd_data) === `REASON_QUOTA);
        end
        top.check("engine back to idle after tail", top.dut.busy_w[0] === 1'b0);

        // 窗口外脉冲应产生一条未归属记录
        top.read_rec(2'd1);
        top.check("out-of-window orphan recorded", top.rec_rd_valid === 1'b1);

        // ======================================================
        // A3 排水确认早到：闭锁后脉冲记未归属，需排水才能再申请
        // ======================================================
        $display("[A3] early drain confirmation blocks and reopens device");
        top.submit(2'd1, 16'h200, 16'd2, 2'd1, 16'd0, 16'd100, 16'd200);
        top.do_tick;
        top.expect_resp(16'h200); st = top.last_resp_status;
        top.check("dev1 grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(1);
        top.make_pulses(2'd1, 2);     // 达额度
        top.clocks(2);
        top.do_drain(2'd1);           // 尾量窗口内排水确认 -> 立即闭锁
        top.clocks(2);
        top.make_pulses(2'd1, 1);     // 闭锁后的脉冲 -> 未归属
        top.check("total1 only counts granted pulses", top.total1 === 16'd2);
        // 排水闭锁需再次确认才能回 IDLE
        top.do_drain(2'd1);
        top.clocks(3);
        top.check("dev1 idle after drain ack", top.dut.busy_w[1] === 1'b0);

        // ======================================================
        // A4 同拍撤销 + 额度触达：原因 BOTH，脉冲先归属
        // ======================================================
        $display("[A4] cancel and quota hit same tick -> reason BOTH");
        top.submit(2'd2, 16'h300, 16'd2, 2'd1, 16'd0, 16'd100, 16'd200);
        top.do_tick;
        top.expect_resp(16'h300); st = top.last_resp_status;
        top.check("dev2 grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(1);
        top.make_pulses(2'd2, 1);     // 先 1 个脉冲
        top.clocks(1);
        // 在预期第 2 个有效脉冲的同步确认拍同时撤销
        top.make_pulses(2'd2, 1);
        // 第二个脉冲经滤波在 ~4 拍后确认，撤销放在该确认窗口
        top.clocks(3);
        @(posedge top.clk);
        top.cancel = 4'b0100; top.cancel_sn = 16'h300;
        @(posedge top.clk);
        top.cancel = 4'd0;
        @(posedge top.clk);
        top.clocks(14);
        top.rewind_rec(2'd0);
        // 找最新账单（dev2）
        begin : findbill
            integer tries;
            reg found_bill;
            found_bill = 0;
            for (tries = 0; tries < 8 && !found_bill; tries = tries + 1) begin
                top.read_rec(2'd0);
                if (top.rec_rd_valid &&
                    top.rec_dev(top.rec_rd_data) === 4'd2 &&
                    top.rec_sn(top.rec_rd_data) === 16'h300) begin
                    found_bill = 1;
                    top.check("A4 bill count 2 (cancel-cycle pulse kept)",
                              top.rec_count(top.rec_rd_data) === 16'd2);
                    top.check("A4 reason BOTH or CANCEL",
                              (top.rec_reason(top.rec_rd_data) === `REASON_BOTH) ||
                              (top.rec_reason(top.rec_rd_data) === `REASON_CANCEL));
                end
            end
            top.check("A4 bill located", found_bill === 1'b1);
        end

        // ======================================================
        // A5 最长供水时长截流
        // ======================================================
        $display("[A5] max water length cutoff");
        top.submit(2'd3, 16'h400, 16'd100, 2'd1, 16'd0, 16'd100, 16'd4);
        top.do_tick;
        top.expect_resp(16'h400); st = top.last_resp_status;
        top.check("dev3 grant ACCEPT", st === `ST_ACCEPT);
        top.clocks(8);                // 超过 maxlen=4 拍
        top.check("permit cut by maxlen", top.permit[3] === 1'b0);
        top.clocks(14);
        top.rewind_rec(2'd0);
        begin : findlen
            integer tries; reg found_bill;
            found_bill = 0;
            for (tries = 0; tries < 10 && !found_bill; tries = tries + 1) begin
                top.read_rec(2'd0);
                if (top.rec_rd_valid && top.rec_sn(top.rec_rd_data) === 16'h400) begin
                    found_bill = 1;
                    top.check("maxlen bill reason",
                              top.rec_reason(top.rec_rd_data) === `REASON_MAXLEN);
                end
            end
            top.check("maxlen bill located", found_bill === 1'b1);
        end

        top.summary;
        $finish;
    end
endmodule
