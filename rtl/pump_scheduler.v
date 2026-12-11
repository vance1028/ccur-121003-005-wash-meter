// 泵许可调度器。
//
// 能力模型：电源稳定可用能力为 2 份；低档占 1 份，高档占 2 份。
// 已获许可的周期不可被后来的申请抢停；能力只随引擎周期结束（busy 拉低）释放。
//
// tick 启动一轮发放，状态序列：EXPIRE（逐条清除已过最迟起始的请求，每条回执
// 独占一拍，不互相覆盖）-> PHASE0（低档逐拍授予）-> PHASE1（高档逐拍授予）。
// 期限相同且互相独立的两个低档在 PHASE0 内连续两拍启动；高档永远无法把已
// 承诺的低档清退。仅当 tick 落在合法窗口内、设备空闲且能力足够时才真正发许可。
//
// 内部事件回执（错过/授予）与主机命令回执共用一条总线，命令回执在总线忙时
// 进入 1 深 held 缓冲，保证任何受理结果都不丢失。
`include "wash_def.vh"
module pump_scheduler (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        tick_i,            // 预约时间基准拍脉冲
    input  wire [15:0] tick_cnt_i,        // 当前 tick 计数
    input  wire [3:0]  busy_i,            // 四台引擎非空闲
    input  wire [7:0]  busy_gear_i,       // 每设备 2 位当前档位（能力核算）
    // 申请提交（单拍握手）
    input  wire        sub_valid_i,
    input  wire [1:0]  sub_dev_i,
    input  wire [15:0] sub_sn_i,
    input  wire [15:0] sub_limit_i,
    input  wire [1:0]  sub_gear_i,
    input  wire [15:0] sub_earliest_i,
    input  wire [15:0] sub_latest_i,
    input  wire [15:0] sub_maxlen_i,
    // 撤销尚未获准的请求
    input  wire        cancel_i,
    input  wire [1:0]  cancel_dev_i,
    input  wire [15:0] cancel_sn_i,
    // 状态查询
    input  wire        q_valid_i,
    input  wire [1:0]  q_dev_i,
    input  wire [15:0] q_sn_i,
    input  wire        reconnect_i,
    // 授予（每拍至多一条，逐设备）
    output reg         grant_valid_o,
    output reg  [1:0]  grant_dev_o,
    output reg  [15:0] grant_sn_o,
    output reg  [15:0] grant_limit_o,
    output reg  [15:0] grant_maxlen_o,
    output reg  [1:0]  grant_gear_o,
    // 命令回执
    output reg         resp_valid_o,
    output reg  [3:0]  resp_status_o,
    output reg  [15:0] resp_sn_o,
    output reg  [1:0]  resp_dev_o,
    output wire [3:0]  pend_count_o
);
    localparam DEPTH = 8;
    localparam PS_EMPTY = 1'b0, PS_USED = 1'b1;
    localparam F_IDLE = 2'd0, F_EXPIRE = 2'd1,
               F_PHASE0 = 2'd2, F_PHASE1 = 2'd3;

    reg        p_valid [0:DEPTH-1];
    reg [1:0]  p_dev   [0:DEPTH-1];
    reg [15:0] p_sn    [0:DEPTH-1];
    reg [15:0] p_limit [0:DEPTH-1];
    reg [1:0]  p_gear  [0:DEPTH-1];
    reg [15:0] p_early [0:DEPTH-1];
    reg [15:0] p_late  [0:DEPTH-1];
    reg [15:0] p_maxlen[0:DEPTH-1];

    integer i, k;
    reg [3:0] pend_cnt;
    assign pend_count_o = pend_cnt;

    // 在役周期占用的能力（按各引擎真实档位求和，上限 2）
    reg [2:0] cap_used;
    always @(*) begin
        cap_used = 3'd0;
        for (i = 0; i < 4; i = i + 1)
            if (busy_i[i]) cap_used = cap_used + {1'b0, busy_gear_i[2*i +: 2]};
    end

    // 各槽位窗口合法性（闭区间非空且短于计数半程）
    reg entry_win_ok [0:DEPTH-1];
    always @(*) begin
        for (i = 0; i < DEPTH; i = i + 1)
            entry_win_ok[i] = (p_late[i] >= p_early[i]) &&
                              ((p_late[i] - p_early[i]) < 16'h8000);
    end

    wire sub_win_legal = (sub_latest_i >= sub_earliest_i) &&
                         ((sub_latest_i - sub_earliest_i) < 16'h8000);

    // 设备是否已有在等请求 / 同流水重发
    reg dev_pend_flag, dup_flag;
    always @(*) begin
        dev_pend_flag = 1'b0;
        dup_flag      = 1'b0;
        for (k = 0; k < DEPTH; k = k + 1) begin
            if (p_valid[k] && p_dev[k] == sub_dev_i) dev_pend_flag = 1'b1;
            if (p_valid[k] && p_dev[k] == sub_dev_i &&
                p_sn[k] == sub_sn_i) dup_flag = 1'b1;
        end
    end

    reg q_dup;
    always @(*) begin
        q_dup = 1'b0;
        for (k = 0; k < DEPTH; k = k + 1)
            if (p_valid[k] && p_dev[k] == q_dev_i && p_sn[k] == q_sn_i)
                q_dup = 1'b1;
    end

    reg [3:0] free_slot;
    always @(*) begin
        free_slot = 4'd0;
        for (i = 0; i < DEPTH; i = i + 1)
            if (!p_valid[i]) free_slot = i[3:0];
    end

    // ------------------------------------------------------------------
    // 发放状态机组合查找
    // ------------------------------------------------------------------
    reg [1:0]  fsm;
    reg [2:0]  cap_left;
    reg [3:0]  scan;
    reg        found;
    reg [2:0]  pick;
    reg [2:0]  need_cap;
    reg        missed_found;
    reg [2:0]  missed_pick;

    always @(*) begin
        found    = 1'b0;
        pick     = 3'd0;
        need_cap = (fsm == F_PHASE1) ? 3'd2 : 3'd1;
        for (scan = 4'd0; scan < DEPTH; scan = scan + 4'd1) begin
            if (!found && p_valid[scan] &&
                (p_gear[scan] == ((fsm == F_PHASE1) ? 2'd2 : 2'd1)) &&
                !busy_i[p_dev[scan]] && entry_win_ok[scan] &&
                (tick_cnt_i >= p_early[scan]) && (tick_cnt_i <= p_late[scan]) &&
                (cap_left >= need_cap)) begin
                found = 1'b1;
                pick  = scan[2:0];
            end
        end
    end

    always @(*) begin
        missed_found = 1'b0;
        missed_pick  = 3'd0;
        for (scan = 4'd0; scan < DEPTH; scan = scan + 4'd1) begin
            if (!missed_found && p_valid[scan] && entry_win_ok[scan] &&
                (tick_cnt_i > p_late[scan])) begin
                missed_found = 1'b1;
                missed_pick  = scan[2:0];
            end
        end
    end

    // ------------------------------------------------------------------
    // 本拍命令/事件回执的阻塞型临时量（先于寄存器仲裁计算）
    // ------------------------------------------------------------------
    reg        evt_v, cmd_v;
    reg [3:0]  evt_st, cmd_st;
    reg [15:0] evt_sn, cmd_sn;
    reg [1:0]  evt_dev, cmd_dev;
    reg        cancel_matched;

    // held 缓冲寄存器
    reg        held_valid;
    reg [3:0]  held_status;
    reg [15:0] held_sn;
    reg [1:0]  held_dev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < DEPTH; i = i + 1) p_valid[i] <= PS_EMPTY;
            pend_cnt      <= 4'd0;
            fsm           <= F_IDLE;
            cap_left      <= 3'd2;
            grant_valid_o <= 1'b0; grant_dev_o <= 2'd0; grant_sn_o <= 16'd0;
            grant_limit_o <= 16'd0; grant_maxlen_o <= 16'd0; grant_gear_o <= 2'd0;
            resp_valid_o  <= 1'b0; resp_status_o <= 4'd0;
            resp_sn_o     <= 16'd0; resp_dev_o <= 2'd0;
            held_valid    <= 1'b0; held_status <= 4'd0;
            held_sn       <= 16'd0; held_dev <= 2'd0;
        end else begin
            // 本拍临时回执默认值（阻塞赋值）
            evt_v = 1'b0; evt_st = 4'd0; evt_sn = 16'd0; evt_dev = 2'd0;
            cmd_v = 1'b0; cmd_st = 4'd0; cmd_sn = 16'd0; cmd_dev = 2'd0;
            cancel_matched = 1'b0;
            grant_valid_o  <= 1'b0;

            if (reconnect_i) begin
                for (i = 0; i < DEPTH; i = i + 1) p_valid[i] <= PS_EMPTY;
                pend_cnt   <= 4'd0;
                fsm        <= F_IDLE;
                held_valid <= 1'b0;
            end else begin
                // ======================================================
                // 内部事件：发放状态机
                // ======================================================
                case (fsm)
                F_IDLE: begin
                    if (tick_i) begin
                        cap_left <= 3'd2 - cap_used;
                        fsm      <= F_EXPIRE;
                    end
                end
                F_EXPIRE: begin
                    if (missed_found) begin
                        // 每条错过回执独占一拍
                        p_valid[missed_pick] <= PS_EMPTY;
                        pend_cnt             <= pend_cnt - 4'd1;
                        evt_v = 1'b1; evt_st = `ST_MISSED;
                        evt_sn = p_sn[missed_pick]; evt_dev = p_dev[missed_pick];
                    end else begin
                        fsm <= F_PHASE0;
                    end
                end
                F_PHASE0, F_PHASE1: begin
                    if (found) begin
                        grant_valid_o <= 1'b1;
                        grant_dev_o   <= p_dev[pick];
                        grant_sn_o    <= p_sn[pick];
                        grant_limit_o <= p_limit[pick];
                        grant_maxlen_o<= p_maxlen[pick];
                        grant_gear_o  <= p_gear[pick];
                        p_valid[pick] <= PS_EMPTY;
                        pend_cnt      <= pend_cnt - 4'd1;
                        cap_left      <= cap_left - need_cap;
                        evt_v = 1'b1; evt_st = `ST_ACCEPT;
                        evt_sn = p_sn[pick]; evt_dev = p_dev[pick];
                    end else if (fsm == F_PHASE0) begin
                        fsm <= F_PHASE1;
                    end else begin
                        fsm <= F_IDLE;
                    end
                end
                default: fsm <= F_IDLE;
                endcase

                // ======================================================
                // 撤销尚未获准的请求（排除本拍正被发放/过期处理的槽位）
                // ======================================================
                if (cancel_i) begin
                    for (i = 0; i < DEPTH; i = i + 1) begin
                        if (p_valid[i] && p_dev[i] == cancel_dev_i &&
                            p_sn[i] == cancel_sn_i &&
                            !((fsm == F_EXPIRE) && missed_found &&
                              (i[2:0] == missed_pick)) &&
                            !(((fsm == F_PHASE0) || (fsm == F_PHASE1)) &&
                              found && (i[2:0] == pick))) begin
                            p_valid[i] <= PS_EMPTY;
                            pend_cnt   <= pend_cnt - 4'd1;
                            cmd_v = 1'b1; cmd_st = `ST_CANCELLED;
                            cmd_sn = cancel_sn_i; cmd_dev = cancel_dev_i;
                            cancel_matched = 1'b1;
                        end
                    end
                end

                // ======================================================
                // 状态查询
                // ======================================================
                if (q_valid_i) begin
                    cmd_v = 1'b1; cmd_sn = q_sn_i; cmd_dev = q_dev_i;
                    if (q_dup)
                        cmd_st = `ST_WAIT_GRANT;
                    else if (busy_i[q_dev_i])
                        cmd_st = `ST_ACCEPT;
                    else
                        cmd_st = `ST_NOTFOUND;
                end

                // ======================================================
                // 新申请
                // ======================================================
                if (sub_valid_i) begin
                    cmd_v = 1'b1; cmd_sn = sub_sn_i; cmd_dev = sub_dev_i;
                    if (sub_limit_i == 16'd0 ||
                        (sub_gear_i != 2'd1 && sub_gear_i != 2'd2)) begin
                        cmd_st = `ST_BAD_PARAM;
                    end else if (!sub_win_legal) begin
                        cmd_st = `ST_BAD_WINDOW;
                    end else if (tick_cnt_i > sub_latest_i) begin
                        cmd_st = `ST_MISSED;
                    end else if (dup_flag) begin
                        cmd_st = `ST_DUP; // 同流水重发：不新开周期
                    end else if (busy_i[sub_dev_i] || dev_pend_flag) begin
                        cmd_st = `ST_BUSY; // 同台旧流水不能被新号覆盖
                    end else if (pend_cnt == DEPTH[3:0]) begin
                        cmd_st = `ST_QUEUE_FULL;
                    end else begin
                        p_valid[free_slot]  <= PS_USED;
                        p_dev[free_slot]    <= sub_dev_i;
                        p_sn[free_slot]     <= sub_sn_i;
                        p_limit[free_slot]  <= sub_limit_i;
                        p_gear[free_slot]   <= sub_gear_i;
                        p_early[free_slot]  <= sub_earliest_i;
                        p_late[free_slot]   <= sub_latest_i;
                        p_maxlen[free_slot] <= sub_maxlen_i;
                        pend_cnt            <= pend_cnt + 4'd1;
                        // 细分等待原因，便于主机区分窗口未到/能力不足/就绪待兑现
                        if (tick_cnt_i < sub_earliest_i)
                            cmd_st = `ST_WAIT_WINDOW;                 // 窗口未到
                        else if ((3'd2 - cap_used) < {1'b0, sub_gear_i})
                            cmd_st = `ST_WAIT_CAP;                    // 能力不足/等归属结束
                        else
                            cmd_st = `ST_WAIT_GRANT;                  // 窗口内就绪，待 tick 兑现
                    end
                end

                // ======================================================
                // 回执仲裁（全部用本拍阻塞临时量）：
                // held 优先排空；事件与命令同拍时命令进 held，不丢。
                // ======================================================
                if (held_valid) begin
                    resp_valid_o <= 1'b1;
                    resp_status_o<= held_status;
                    resp_sn_o    <= held_sn;
                    resp_dev_o   <= held_dev;
                    if (evt_v) begin
                        // 内部事件本拍让位并顶替 held 内容
                        held_valid  <= 1'b1;
                        held_status <= evt_st; held_sn <= evt_sn; held_dev <= evt_dev;
                    end else if (cmd_v) begin
                        held_status <= cmd_st; held_sn <= cmd_sn; held_dev <= cmd_dev;
                    end else begin
                        held_valid <= 1'b0;
                    end
                end else if (evt_v) begin
                    resp_valid_o <= 1'b1;
                    resp_status_o<= evt_st; resp_sn_o <= evt_sn; resp_dev_o <= evt_dev;
                    if (cmd_v) begin
                        held_valid  <= 1'b1;
                        held_status <= cmd_st; held_sn <= cmd_sn; held_dev <= cmd_dev;
                    end
                end else if (cmd_v) begin
                    resp_valid_o <= 1'b1;
                    resp_status_o<= cmd_st; resp_sn_o <= cmd_sn; resp_dev_o <= cmd_dev;
                end else begin
                    resp_valid_o <= 1'b0;
                end
            end
        end
    end
endmodule
