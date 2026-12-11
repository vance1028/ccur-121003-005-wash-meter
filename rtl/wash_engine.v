// 单台设备的用水周期引擎。
//
// 周期状态：
//   IDLE   无周期；水表脉冲 -> 未归属记录
//   ACTIVE 持有泵许可，脉冲计入当前流水，达到额度/被撤销/达到最长供水时长即截流
//   TAIL   许可已撤，12 个控制时钟的尾量窗口；脉冲仍归本流水；排水确认可提前闭锁
//   DRAIN  等待排水确认；脉冲不再归属本流水（作为未归属记录）
//
// 截流后许可最迟在同步确认的下一拍拉低（时序约束见 docs），尾量窗口固定 12 拍。
// 只有回到 IDLE 后，同设备的下一次申请才能被调度器授予。
`include "wash_def.vh"
module wash_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  dev_id_i,
    input  wire [3:0]  epoch_i,
    input  wire [15:0] tick_i,
    input  wire        meter_pulse_i,   // meter_sync 给出的已同步有效脉冲
    input  wire        grant_i,         // 调度器本拍授予
    input  wire [15:0] grant_sn_i,
    input  wire [15:0] grant_limit_i,
    input  wire [15:0] grant_maxlen_i,
    input  wire [1:0]  grant_gear_i,    // 1=低档(一份能力) 2=高档(两份)
    input  wire        cancel_i,        // 主机撤销本设备（同步事件，单拍）
    input  wire [15:0] cancel_sn_i,
    input  wire        drain_i,         // 排水确认（同步事件，单拍）
    input  wire        reconnect_i,     // 全板重连，清本设备一切在途状态
    input  wire        rec_pop_i,       // 顶层轮转取走一条记录
    output wire        busy_o,          // 非 IDLE：调度器不得再给该设备授周期
    output reg         permit_o,        // 该设备供水许可（独立有效高）
    output reg  [1:0]  gear_o,          // 获准时声明的档位
    output wire        rec_valid_o,
    output wire [63:0] rec_data_o,
    output wire        rec_full_o,
    output wire [15:0] total_o,         // 设备常态累计（全部已归属脉冲）
    output reg         resp_valid_o,
    output reg  [3:0]  resp_status_o
);
    localparam S_IDLE   = 2'd0,
               S_ACTIVE = 2'd1,
               S_TAIL   = 2'd2,
               S_DRAIN  = 2'd3;

    reg [1:0]  state;
    reg [15:0] sn_q, limit_q, count_q, total_q, len_q;
    reg [1:0]  gear_q;
    reg [3:0]  tail_cnt;
    reg [3:0]  reason_q;
    reg        drain_seen;

    function [63:0] pack_bill;
        input [3:0]  rsn;
        input [15:0] sn;
        input [15:0] cnt;
        input [15:0] tk;
        input [1:0]  dev;
        input [3:0]  ep;
        begin
            pack_bill = {`REC_TYPE_BILL, {2'b00, dev}, rsn, ep, sn, cnt, tk};
        end
    endfunction

    function [63:0] pack_orphan;
        input [15:0] tk;
        input [1:0]  dev;
        input [3:0]  ep;
        begin
            pack_orphan = {`REC_TYPE_ORPHAN, {2'b00, dev}, `ORPHAN_NO_GRANT, ep,
                           16'd0, 16'd1, tk};
        end
    endfunction

    reg        rec_push;
    reg [63:0] rec_push_data;

    skid_fifo2 u_recfifo (
        .clk(clk), .rst_n(rst_n),
        .push_i(rec_push), .push_data_i(rec_push_data),
        .pop_i(rec_pop_i),
        .valid_o(rec_valid_o), .data_o(rec_data_o), .full_o(rec_full_o)
    );

    assign busy_o  = (state != S_IDLE);
    assign total_o = total_q;

    wire cancel_match = cancel_i && (cancel_sn_i == sn_q) &&
                        (state == S_ACTIVE || state == S_TAIL || state == S_DRAIN);
    wire [15:0] next_count = (count_q == 16'hFFFF) ? 16'hFFFF : count_q + 16'd1;
    wire quota_hit = meter_pulse_i && (state == S_ACTIVE) && (next_count >= limit_q);
    wire len_hit   = (state == S_ACTIVE) && (grant_maxlen_i != 16'd0) &&
                     (len_q == grant_maxlen_i - 16'd1);
    wire cutoff    = quota_hit || cancel_match || len_hit;
    wire [3:0] cutoff_reason =
                   (quota_hit && cancel_match) ? `REASON_BOTH :
                   quota_hit                  ? `REASON_QUOTA :
                   cancel_match               ? `REASON_CANCEL :
                                                `REASON_MAXLEN;

    // 账单打包时刻的有效计数：若结束拍同时捕获到归属脉冲，须把它计入。
    // （count_q 的 NBA 更新本拍尚未生效，故在此组合并入。）
    wire [15:0] bill_count = (meter_pulse_i &&
                              (state == S_ACTIVE || state == S_TAIL))
                             ? next_count : count_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            sn_q         <= 16'd0; limit_q <= 16'd0; count_q <= 16'd0;
            total_q      <= 16'd0; len_q   <= 16'd0; gear_q  <= 2'd0;
            tail_cnt     <= 4'd0; reason_q<= 4'd0;   drain_seen <= 1'b0;
            permit_o     <= 1'b0; gear_o  <= 2'd0;
            rec_push     <= 1'b0; rec_push_data <= 64'd0;
            resp_valid_o <= 1'b0; resp_status_o <= 4'd0;
        end else begin
            rec_push     <= 1'b0;
            resp_valid_o <= 1'b0;

            if (reconnect_i) begin
                // 全板重连：在途周期全部作废；记录 RAM 与累计数由顶层保留，
                // 旧记录带旧代次，主机据此区分旧回执。
                state      <= S_IDLE;
                permit_o   <= 1'b0;
                gear_o     <= 2'd0;
                gear_q     <= 2'd0;
                tail_cnt   <= 4'd0;
                drain_seen <= 1'b0;
                reason_q   <= 4'd0;
                count_q    <= 16'd0;
                len_q      <= 16'd0;
            end else begin
                case (state)
                // ----------------------------------------------------------
                S_IDLE: begin
                    permit_o <= 1'b0;
                    if (grant_i) begin
                        state      <= S_ACTIVE;
                        sn_q       <= grant_sn_i;
                        limit_q    <= grant_limit_i;
                        count_q    <= 16'd0;
                        len_q      <= 16'd0;
                        gear_q     <= grant_gear_i;
                        gear_o     <= grant_gear_i;
                        reason_q   <= 4'd0;
                        drain_seen <= 1'b0;
                        tail_cnt   <= 4'd0;
                        permit_o   <= 1'b1;
                    end else if (meter_pulse_i) begin
                        rec_push      <= 1'b1;
                        rec_push_data <= pack_orphan(tick_i, dev_id_i, epoch_i);
                    end
                end
                // ----------------------------------------------------------
                S_ACTIVE: begin
                    len_q <= len_q + 16'd1;
                    if (drain_i) drain_seen <= 1'b1;
                    if (meter_pulse_i) begin
                        count_q <= next_count;
                        total_q <= (total_q == 16'hFFFF) ? 16'hFFFF : total_q + 16'd1;
                    end
                    if (cutoff) begin
                        // 截流：许可下一拍拉低；本拍脉冲已先归属本流水。
                        state    <= S_TAIL;
                        reason_q <= cutoff_reason;
                        permit_o <= 1'b0;
                        tail_cnt <= 4'd0;
                    end else begin
                        permit_o <= 1'b1;
                    end
                end
                // ----------------------------------------------------------
                S_TAIL: begin
                    permit_o <= 1'b0;
                    if (meter_pulse_i) begin
                        // 尾量窗口内脉冲仍归本流水
                        count_q <= next_count;
                        total_q <= (total_q == 16'hFFFF) ? 16'hFFFF : total_q + 16'd1;
                    end
                    if (drain_i) drain_seen <= 1'b1;
                    if (cancel_match) reason_q <= `REASON_CANCEL;
                    if (drain_seen || drain_i) begin
                        // 排水确认可早于末个尾量脉冲：立即闭锁并出账单
                        state         <= S_DRAIN;
                        tail_cnt      <= 4'd0;
                        rec_push      <= 1'b1;
                        rec_push_data <= pack_bill(reason_q, sn_q, bill_count, tick_i,
                                                   dev_id_i, epoch_i);
                    end else if (tail_cnt == 4'd11) begin
                        // 第 12 拍尾量窗口结束 -> IDLE，设备可接受下一周期
                        state         <= S_IDLE;
                        rec_push      <= 1'b1;
                        rec_push_data <= pack_bill(reason_q, sn_q, bill_count, tick_i,
                                                   dev_id_i, epoch_i);
                    end else begin
                        tail_cnt <= tail_cnt + 4'd1;
                    end
                end
                // ----------------------------------------------------------
                S_DRAIN: begin
                    permit_o <= 1'b0;
                    if (meter_pulse_i) begin
                        // 闭锁后的脉冲不属于刚结束的流水
                        rec_push      <= 1'b1;
                        rec_push_data <= pack_orphan(tick_i, dev_id_i, epoch_i);
                    end
                    if (drain_i || drain_seen) begin
                        state      <= S_IDLE;
                        drain_seen <= 1'b0;
                    end
                end
                default: begin
                    state    <= S_IDLE;
                    permit_o <= 1'b0;
                end
                endcase

                // 撤销回执：仅在役/在途命中时由引擎给 CANCELLED；
                // 等待队列中的命中由调度器回执，全无命中由顶层给 NOTFOUND。
                if (cancel_match) begin
                    resp_valid_o <= 1'b1;
                    resp_status_o<= `ST_CANCELLED;
                end
            end
        end
    end
endmodule
