// 全设计共享参数与记录编码（IEEE 1364-2005，仅宏与 localparam，可被综合）。
`ifndef WASH_DEF_VH
`define WASH_DEF_VH

// 记录字布局（64 位）
//  [63:60] 记录类型   [59:56] 设备号   [55:52] 原因码
//  [51:48] 重连代次低4位 [47:32] 流水号   [31:16] 脉冲数   [15:0] 时间戳(tick 低16位)
`define REC_TYPE_BILL   4'h1   // 周期账单
`define REC_TYPE_ORPHAN 4'h2   // 无许可/窗口外脉冲的未归属记录

// 截流原因（账单）
`define REASON_QUOTA  4'h1   // 达到上限
`define REASON_CANCEL 4'h2   // 主机撤销
`define REASON_BOTH   4'h3   // 同拍撤销且达到额度
`define REASON_MAXLEN 4'h4   // 声明的最长供水时长用尽

// 未归属原因
`define ORPHAN_NO_GRANT 4'h1 // 该设备无有效周期（空闲/等待/排水闭锁）

// 主机受理 / 查询状态码（4 位）
`define ST_ACCEPT      4'h1 // 已受理并在本拍开始
`define ST_DUP         4'h2 // 流水号重发：返回既有周期，不新开
`define ST_BUSY        4'h3 // 设备已有在途/在役周期，且非同流水
`define ST_QUEUE_FULL  4'h4 // 等待队列已满
`define ST_WAIT_GRANT  4'h5 // 已入队，等待（通用，窗口内就绪待下一 tick 兑现）
`define ST_WAIT_WINDOW 4'hE // 等待原因：窗口未到（当前 tick 早于最早起始）
`define ST_WAIT_CAP    4'hF // 等待原因：泵能力不足（含等在役周期归属结束释放能力）
`define ST_MISSED      4'h6 // 最迟起始时间已过，无法兑现
`define ST_BAD_WINDOW  4'h7 // 窗口非法（长度达到计数半程等）
`define ST_BAD_PARAM   4'h8 // 上限为 0、设备号非法等
`define ST_CANCELLED   4'h9 // 撤销已受理（等待中的请求被移除）
`define ST_NOTFOUND    4'hA // 撤销/查询找不到对应流水
`define ST_REC_EMPTY   4'hB // 记录读取：无更多匹配条目
`define ST_EPOCH_OLD   4'hC // 读到的记录属于上一次全板重连（旧回执）
`define ST_OVERFLOW    4'hD // 96 条容量溢出（粘滞，重连清除）

// 主机命令码
`define CMD_SUBMIT  4'h1 // 提交申请
`define CMD_CANCEL  4'h2 // 撤销
`define CMD_STATUS  4'h3 // 查询某流水当前状态
`define CMD_READ    4'h4 // 读下一条记录（arg 低2位: 0=账单 1=未归属 2=全部）
`define CMD_REWIND  4'h5 // 读指针回卷
`define CMD_RECONNECT 4'h6 // 全板重连：旧回执作废，代次+1
`define CMD_STATS   4'h7 // 读累计统计（arg=设备号）

`endif
