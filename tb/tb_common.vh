// 自测平台公共任务与 DUT 实例（IEEE 1364-2005，iverilog 可综合仿真）。
`ifndef TB_COMMON_VH
`define TB_COMMON_VH
`include "wash_def.vh"

`define CLK_HALF 5 // 10ns 周期

module tb_top;
    reg         clk = 1'b0;
    reg         rst_n;
    reg  [3:0]  meter_async;
    reg  [3:0]  drain;
    reg  [3:0]  cancel;
    reg  [15:0] cancel_sn;
    reg         tick;
    reg         cmd_valid;
    reg  [3:0]  cmd_op;
    reg  [1:0]  cmd_dev;
    reg  [15:0] cmd_sn, cmd_arg0, cmd_arg2, cmd_arg3, cmd_arg4;
    reg  [1:0]  cmd_arg1;
    wire [3:0]  permit;
    wire [1:0]  pump_usage;
    wire [15:0] tick_cnt;
    wire [3:0]  epoch;
    wire        resp_valid;
    wire [3:0]  resp_status;
    wire [1:0]  resp_dev;
    wire [15:0] resp_sn;
    wire [63:0] rec_rd_data;
    wire        rec_rd_valid;
    wire [3:0]  rec_rd_status;
    wire        rec_rd_epoch_old;
    wire        overflow;
    wire [15:0] total0, total1, total2, total3;

    integer errors = 0;
    integer checks = 0;

    wash_controller dut (
        .clk(clk), .rst_n(rst_n),
        .meter_async_i(meter_async),
        .drain_i(drain), .cancel_i(cancel), .cancel_sn_i(cancel_sn),
        .tick_i(tick),
        .cmd_valid_i(cmd_valid), .cmd_op_i(cmd_op), .cmd_dev_i(cmd_dev),
        .cmd_sn_i(cmd_sn), .cmd_arg0_i(cmd_arg0), .cmd_arg1_i(cmd_arg1),
        .cmd_arg2_i(cmd_arg2), .cmd_arg3_i(cmd_arg3), .cmd_arg4_i(cmd_arg4),
        .permit_o(permit), .pump_usage_o(pump_usage),
        .tick_cnt_o(tick_cnt), .epoch_o(epoch),
        .resp_valid_o(resp_valid), .resp_status_o(resp_status),
        .resp_dev_o(resp_dev), .resp_sn_o(resp_sn),
        .rec_rd_data_o(rec_rd_data), .rec_rd_valid_o(rec_rd_valid),
        .rec_rd_status_o(rec_rd_status), .rec_rd_epoch_old_o(rec_rd_epoch_old),
        .overflow_o(overflow),
        .total0_o(total0), .total1_o(total1), .total2_o(total2), .total3_o(total3)
    );

    always #`CLK_HALF clk = ~clk;

    // 最近一次回执捕获
    reg         got_resp;
    reg [3:0]   got_status;
    reg [1:0]   got_dev;
    reg [15:0]  got_sn;
    always @(posedge clk) begin
        if (resp_valid) begin
            got_resp   <= 1'b1;
            got_status <= resp_status;
            got_dev    <= resp_dev;
            got_sn     <= resp_sn;
        end else begin
            got_resp <= 1'b0;
        end
    end

    task check;
        input [8*40-1:0] name;
        input cond;
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("  FAIL: %0s (t=%0t)", name, $time);
            end else begin
                $display("  ok  : %0s", name);
            end
        end
    endtask

    task do_reset;
        begin
            rst_n = 1'b0; meter_async = 4'd0; drain = 4'd0; cancel = 4'd0;
            cancel_sn = 16'd0; tick = 1'b0; cmd_valid = 1'b0; cmd_op = 4'd0;
            cmd_dev = 2'd0; cmd_sn = 16'd0; cmd_arg0 = 16'd0; cmd_arg1 = 2'd0;
            cmd_arg2 = 16'd0; cmd_arg3 = 16'd0; cmd_arg4 = 16'd0;
            repeat (4) @(posedge clk);
            rst_n = 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    // 推进 n 个时钟
    task clocks;
        input integer n;
        integer j;
        begin for (j = 0; j < n; j = j + 1) @(posedge clk); end
    endtask

    // 预约 tick 一拍：negedge 驱动，确保下一个 posedge 稳定采样
    task do_tick;
        begin
            @(negedge clk);
            tick = 1'b1;
            @(negedge clk);
            tick = 1'b0;
            @(posedge clk);
        end
    endtask

    // 提交申请
    task submit;
        input [1:0]  dev;
        input [15:0] sn;
        input [15:0] limitv;
        input [1:0]  gear;
        input [15:0] early;
        input [15:0] late;
        input [15:0] maxlen;
        begin
            @(posedge clk);
            cmd_valid = 1'b1; cmd_op = `CMD_SUBMIT; cmd_dev = dev; cmd_sn = sn;
            cmd_arg0 = limitv; cmd_arg1 = gear;
            cmd_arg2 = early; cmd_arg3 = late; cmd_arg4 = maxlen;
            @(posedge clk);
            cmd_valid = 1'b0; cmd_op = 4'd0;
            @(posedge clk);
        end
    endtask

    // 同步单拍事件：在时钟沿后驱动，保持恰好一个完整时钟周期。
    task do_cancel;
        input [1:0]  dev;
        input [15:0] sn;
        begin
            @(negedge clk);
            cancel    = 4'd0;
            cancel[dev] = 1'b1;
            cancel_sn = sn;
            @(negedge clk);
            cancel    = 4'd0;
            cancel_sn = 16'd0;
            @(posedge clk);
        end
    endtask

    task do_drain;
        input [1:0] dev;
        begin
            @(negedge clk);
            drain    = 4'd0;
            drain[dev] = 1'b1;
            @(negedge clk);
            drain    = 4'd0;
            @(posedge clk);
        end
    endtask

    // 等待并取回下一条回执（最多 64 拍），状态写入 last_resp_status
    reg [3:0] last_resp_status;
    task expect_resp;
        input [15:0] want_sn;
        integer tmo;
        reg got;
        begin
            got = 1'b0; tmo = 0; last_resp_status = 4'hF;
            while (!got && tmo < 64) begin
                @(posedge clk);
                if (got_resp) begin
                    got = 1'b1;
                    last_resp_status = got_status;
                    if (got_sn != want_sn && want_sn != 16'hFFFF) begin
                        errors = errors + 1;
                        $display("  FAIL: resp sn=%0d want=%0d (t=%0t)",
                                 got_sn, want_sn, $time);
                    end
                end
                tmo = tmo + 1;
            end
            if (!got) begin
                errors = errors + 1;
                $display("  FAIL: no response for sn=%0d within 64 ticks (t=%0t)",
                         want_sn, $time);
            end
        end
    endtask

    // 在某水表上产生 cnt 个合法单位脉冲：每个脉冲高 5 拍、低 5 拍
    task make_pulses;
        input [1:0] dev;
        input integer cnt;
        integer p;
        begin
            for (p = 0; p < cnt; p = p + 1) begin
                meter_async[dev] = 1'b1; clocks(5);
                meter_async[dev] = 1'b0; clocks(5);
            end
        end
    endtask

    // 短毛刺（2 拍 < 4 拍稳定门限），必须被滤除
    task make_glitch;
        input [1:0] dev;
        begin
            meter_async[dev] = 1'b1; clocks(2);
            meter_async[dev] = 1'b0; clocks(5);
        end
    endtask

    // 读记录（filter: 0 账单 1 未归属 2 全部）。
    // store 寄存 1 拍 + 顶层转发 1 拍，共 2 拍延迟，输出粘性保持。
    task read_rec;
        input [1:0] filter;
        begin
            @(posedge clk);
            cmd_valid = 1'b1; cmd_op = `CMD_READ; cmd_arg0 = filter;
            @(posedge clk);
            cmd_valid = 1'b0; cmd_arg0 = 16'd0;
            clocks(4);
        end
    endtask

    task rewind_rec;
        input [1:0] filter;
        begin
            @(posedge clk);
            cmd_valid = 1'b1; cmd_op = `CMD_REWIND; cmd_arg0 = filter;
            @(posedge clk);
            cmd_valid = 1'b0; cmd_arg0 = 16'd0;
            @(posedge clk);
        end
    endtask

    // 记录字段解码
    function [3:0]  rec_type;   input [63:0] w; rec_type   = w[63:60]; endfunction
    function [3:0]  rec_dev;    input [63:0] w; rec_dev    = w[59:56]; endfunction
    function [3:0]  rec_reason; input [63:0] w; rec_reason = w[55:52]; endfunction
    function [3:0]  rec_epoch;  input [63:0] w; rec_epoch  = w[51:48]; endfunction
    function [15:0] rec_sn;     input [63:0] w; rec_sn     = w[47:32]; endfunction
    function [15:0] rec_count;  input [63:0] w; rec_count  = w[31:16]; endfunction
    function [15:0] rec_tick;   input [63:0] w; rec_tick   = w[15:0];  endfunction

    task summary;
        begin
            $display("--------------------------------------------------");
            $display("CHECKS=%0d ERRORS=%0d", checks, errors);
            if (errors != 0) begin
                $display("TESTBENCH FAILED");
                $finish_and_return(1);
            end else begin
                $display("TESTBENCH PASSED");
            end
        end
    endtask
endmodule
`endif
