// 社区洗衣站四设备共用变频泵的顶层控制器。
//
// 时钟域：全部产品逻辑同步于单个控制时钟 clk；四路水表异步电平先经 meter_sync
// 完成两级同步与 4 拍稳定滤波。撤销、排水确认、tick、主机命令均为同步输入。
module wash_controller (
    input  wire        clk,
    input  wire        rst_n,
    // 四路异步水表电平
    input  wire [3:0]  meter_async_i,
    // 同步外设事件（单拍）
    input  wire [3:0]  drain_i,
    input  wire [3:0]  cancel_i,
    input  wire [15:0] cancel_sn_i,      // 与 cancel_i 同拍的流水号
    input  wire        tick_i,           // 预约时间基准拍
    // 主机命令通道（单拍握手）
    input  wire        cmd_valid_i,
    input  wire [3:0]  cmd_op_i,
    input  wire [1:0]  cmd_dev_i,
    input  wire [15:0] cmd_sn_i,
    input  wire [15:0] cmd_arg0_i,       // 申请: 上限 / 读过滤
    input  wire [1:0]  cmd_arg1_i,       // 申请: 档位
    input  wire [15:0] cmd_arg2_i,       // 申请: 最早起始 tick
    input  wire [15:0] cmd_arg3_i,       // 申请: 最迟起始 tick
    input  wire [15:0] cmd_arg4_i,       // 申请: 最长供水时长
    // 泵许可与能力观测
    output wire [3:0]  permit_o,
    output wire [1:0]  pump_usage_o,     // 当前占用份数 0..2
    output wire [15:0] tick_cnt_o,
    output wire [3:0]  epoch_o,
    // 通用命令回执
    output reg         resp_valid_o,
    output reg  [3:0]  resp_status_o,
    output reg  [1:0]  resp_dev_o,
    output reg  [15:0] resp_sn_o,
    // 记录读出口
    output reg  [63:0] rec_rd_data_o,
    output reg         rec_rd_valid_o,
    output reg  [3:0]  rec_rd_status_o,
    output reg         rec_rd_epoch_old_o,
    output wire        overflow_o,
    // 四设备常态累计
    output wire [15:0] total0_o, total1_o, total2_o, total3_o
);
    `include "wash_def.vh"

    // ------------------------------------------------------------------
    // tick 与重连代次
    // ------------------------------------------------------------------
    reg [15:0] tick_cnt;
    reg [3:0]  epoch;
    reg        reconnect;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt  <= 16'd0;
            epoch     <= 4'd0;
            reconnect <= 1'b0;
        end else begin
            reconnect <= 1'b0;
            if (tick_i) tick_cnt <= tick_cnt + 16'd1;
            if (cmd_valid_i && cmd_op_i == `CMD_RECONNECT) begin
                epoch     <= epoch + 4'd1;
                reconnect <= 1'b1;
            end
        end
    end
    assign tick_cnt_o = tick_cnt;
    assign epoch_o    = epoch;

    // ------------------------------------------------------------------
    // 四路水表同步
    // ------------------------------------------------------------------
    wire [3:0] meter_pulse;
    wire [3:0] meter_level;
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_meter
            meter_sync u_meter (
                .clk(clk), .rst_n(rst_n),
                .async_i(meter_async_i[g]),
                .pulse_o(meter_pulse[g]),
                .level_o(meter_level[g])
            );
        end
    endgenerate

    // 撤销线的设备号选择（同拍至多一路撤销）
    function [1:0] cancel_dev_sel;
        input [3:0] c;
        begin
            casex (c)
                4'bxxx1: cancel_dev_sel = 2'd0;
                4'bxx1x: cancel_dev_sel = 2'd1;
                4'bx1xx: cancel_dev_sel = 2'd2;
                4'b1xxx: cancel_dev_sel = 2'd3;
                default: cancel_dev_sel = 2'd0;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------
    // 调度器
    // ------------------------------------------------------------------
    // 四台设备引擎的互连信号（先声明后实例化，避免隐式线网）
    wire [3:0]  busy_w;
    wire [3:0]  permit_w;
    wire [1:0]  gear_bus [0:3];
    wire [3:0]  eng_resp_valid_w;
    wire [3:0]  eng_resp_status_w [0:3];
    wire [3:0]  eng_rec_valid_w, eng_rec_full_w;
    wire [63:0] eng_rec_data_w [0:3];
    wire [15:0] total_w [0:3];

    wire        sched_resp_valid;
    wire [3:0]  sched_resp_status;
    wire [15:0] sched_resp_sn;
    wire [1:0]  sched_resp_dev;
    wire        grant_valid;
    wire [1:0]  grant_dev;
    wire [15:0] grant_sn, grant_limit, grant_maxlen;
    wire [1:0]  grant_gear;
    wire [3:0]  pend_count;

    wire sub_valid = cmd_valid_i && cmd_op_i == `CMD_SUBMIT;
    wire q_valid   = cmd_valid_i && cmd_op_i == `CMD_STATUS;

    pump_scheduler u_sched (
        .clk(clk), .rst_n(rst_n),
        .tick_i(tick_i), .tick_cnt_i(tick_cnt),
        .busy_i(busy_w), .busy_gear_i({gear_bus[3], gear_bus[2],
                                       gear_bus[1], gear_bus[0]}),
        .sub_valid_i(sub_valid), .sub_dev_i(cmd_dev_i), .sub_sn_i(cmd_sn_i),
        .sub_limit_i(cmd_arg0_i), .sub_gear_i(cmd_arg1_i),
        .sub_earliest_i(cmd_arg2_i), .sub_latest_i(cmd_arg3_i),
        .sub_maxlen_i(cmd_arg4_i),
        .cancel_i(|cancel_i), .cancel_dev_i(cancel_dev_sel(cancel_i)),
        .cancel_sn_i(cancel_sn_i),
        .q_valid_i(q_valid), .q_dev_i(cmd_dev_i), .q_sn_i(cmd_sn_i),
        .reconnect_i(reconnect),
        .grant_valid_o(grant_valid), .grant_dev_o(grant_dev),
        .grant_sn_o(grant_sn), .grant_limit_o(grant_limit),
        .grant_maxlen_o(grant_maxlen), .grant_gear_o(grant_gear),
        .resp_valid_o(sched_resp_valid), .resp_status_o(sched_resp_status),
        .resp_sn_o(sched_resp_sn), .resp_dev_o(sched_resp_dev),
        .pend_count_o(pend_count)
    );

    // ------------------------------------------------------------------
    // 四台设备引擎（线网数组，generate 索引连接）
    // ------------------------------------------------------------------
    assign permit_o = permit_w;
    assign total0_o = total_w[0]; assign total1_o = total_w[1];
    assign total2_o = total_w[2]; assign total3_o = total_w[3];

    generate
        for (g = 0; g < 4; g = g + 1) begin : g_eng
            wash_engine u_eng (
                .clk(clk), .rst_n(rst_n),
                .dev_id_i(g[1:0]), .epoch_i(epoch), .tick_i(tick_cnt),
                .meter_pulse_i(meter_pulse[g]),
                .grant_i(grant_valid && grant_dev == g[1:0]),
                .grant_sn_i(grant_sn), .grant_limit_i(grant_limit),
                .grant_maxlen_i(grant_maxlen), .grant_gear_i(grant_gear),
                .cancel_i(cancel_i[g]), .cancel_sn_i(cancel_sn_i),
                .drain_i(drain_i[g]), .reconnect_i(reconnect),
                .rec_pop_i(arb_pop_w[g]),
                .busy_o(busy_w[g]), .permit_o(permit_w[g]),
                .gear_o(gear_bus[g]),
                .rec_valid_o(eng_rec_valid_w[g]), .rec_data_o(eng_rec_data_w[g]),
                .rec_full_o(eng_rec_full_w[g]),
                .total_o(total_w[g]),
                .resp_valid_o(eng_resp_valid_w[g]),
                .resp_status_o(eng_resp_status_w[g])
            );
        end
    endgenerate

    // ------------------------------------------------------------------
    // 记录写仲裁：每拍轮转取一台引擎的队头，无饥饿
    // ------------------------------------------------------------------
    reg [1:0] arb_rr;
    reg [3:0] arb_pop_w;
    integer a;
    reg [1:0] arb_pick;
    reg       arb_any;
    always @(*) begin
        arb_any    = 1'b0;
        arb_pick   = 2'd0;
        arb_pop_w  = 4'd0;
        for (a = 0; a < 4; a = a + 1) begin
            if (!arb_any && eng_rec_valid_w[arb_rr + a[1:0]]) begin
                arb_any                             = 1'b1;
                arb_pick                            = arb_rr + a[1:0];
                arb_pop_w[arb_rr + a[1:0]]          = 1'b1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) arb_rr <= 2'd0;
        else if (arb_any) arb_rr <= arb_pick + 2'd1;
    end

    wire        store_wr    = arb_any;
    wire [63:0] store_wdata = eng_rec_data_w[arb_pick];

    // ------------------------------------------------------------------
    // 记录存储与读通道
    // ------------------------------------------------------------------
    wire rd_cmd     = cmd_valid_i && cmd_op_i == `CMD_READ;
    wire rewind_cmd = cmd_valid_i && cmd_op_i == `CMD_REWIND;
    wire [63:0] store_rdata;
    wire        store_rvalid;
    wire [3:0]  store_rstatus;
    wire        store_repoch;

    record_store u_store (
        .clk(clk), .rst_n(rst_n),
        .wr_i(store_wr), .wr_data_i(store_wdata), .epoch_i(epoch),
        .rd_i(rd_cmd), .rd_filter_i(cmd_arg0_i[1:0]),
        .rewind_i(rewind_cmd),
        .rd_data_o(store_rdata), .rd_valid_o(store_rvalid),
        .rd_status_o(store_rstatus), .rd_epoch_old_o(store_repoch),
        .overflow_o(overflow_o)
    );

    // 当前泵能力占用（在役引擎档位求和）
    reg [2:0] cap_sum;
    integer c;
    always @(*) begin
        cap_sum = 3'd0;
        for (c = 0; c < 4; c = c + 1)
            if (busy_w[c]) cap_sum = cap_sum + {1'b0, gear_bus[c]};
    end
    assign pump_usage_o = cap_sum[1:0];

    // ------------------------------------------------------------------
    // 回执聚合
    // ------------------------------------------------------------------
    integer e;
    reg [3:0] eng_status_mux;
    reg [1:0] eng_dev_mux;
    always @(*) begin
        eng_status_mux = 4'd0;
        eng_dev_mux    = 2'd0;
        for (e = 0; e < 4; e = e + 1)
            if (eng_resp_valid_w[e]) begin
                eng_status_mux = eng_resp_status_w[e];
                eng_dev_mux    = e[1:0];
            end
    end

    // 撤销兜底：cancel 是同步单拍事件。调度器/引擎对命中的撤销在本拍通过
    // NBA 产生回执，顶层同拍读不到，故延迟一拍，仅在确实无人应答时给 NOTFOUND。
    reg        cancel_pending;
    reg [1:0]  cancel_pend_dev;
    reg [15:0] cancel_pend_sn;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            resp_valid_o       <= 1'b0;
            resp_status_o      <= 4'd0;
            resp_dev_o         <= 2'd0;
            resp_sn_o          <= 16'd0;
            rec_rd_data_o      <= 64'd0;
            rec_rd_valid_o     <= 1'b0;
            rec_rd_status_o    <= 4'd0;
            rec_rd_epoch_old_o <= 1'b0;
            cancel_pending     <= 1'b0;
            cancel_pend_dev    <= 2'd0;
            cancel_pend_sn     <= 16'd0;
        end else begin
            resp_valid_o    <= 1'b0;

            // 登记本拍撤销事件，下一拍据应答情况决定是否兜底 NOTFOUND
            cancel_pending <= |cancel_i;
            if (|cancel_i) begin
                cancel_pend_dev <= cancel_dev_sel(cancel_i);
                cancel_pend_sn  <= cancel_sn_i;
            end

            // 记录读出：store 内寄存一拍，这里再寄存一拍透明转发
            // （读延迟共 2 拍：EMPTY/ACCEPT/EPOCH_OLD 状态均完整保留）。
            rec_rd_data_o      <= store_rdata;
            rec_rd_valid_o     <= store_rvalid;
            rec_rd_status_o    <= store_rstatus;
            rec_rd_epoch_old_o <= store_repoch;

            // 统计查询
            if (cmd_valid_i && cmd_op_i == `CMD_STATS) begin
                resp_valid_o  <= 1'b1;
                resp_dev_o    <= cmd_dev_i;
                resp_sn_o     <= total_w[cmd_dev_i]; // 复用 sn 字段回送累计数
                resp_status_o <= `ST_ACCEPT;
            end else if (sched_resp_valid) begin
                resp_valid_o <= 1'b1;
                resp_status_o<= sched_resp_status;
                resp_dev_o   <= sched_resp_dev;
                resp_sn_o    <= sched_resp_sn;
            end else if (|eng_resp_valid_w) begin
                resp_valid_o <= 1'b1;
                resp_status_o<= eng_status_mux;
                resp_dev_o   <= eng_dev_mux;
                resp_sn_o    <= cancel_sn_i;
            end else if (cancel_pending) begin
                // 上一拍的撤销在等待队列与在途引擎中均无命中
                resp_valid_o <= 1'b1;
                resp_status_o<= `ST_NOTFOUND;
                resp_dev_o   <= cancel_pend_dev;
                resp_sn_o    <= cancel_pend_sn;
            end
        end
    end
endmodule
