// 96 条记录环形存储。
//
// 写入由顶层轮转仲裁后逐拍推入；账单与未归属记录同池存放，以记录类型区分。
// 读取支持三类过滤（仅账单 / 仅未归属 / 全部），每路过滤各持独立读游标，
// 游标可回卷。容量写满后最旧记录被覆盖并置溢出粘滞标记（全板重连清除）。
// 每条记录在入池时打上当前重连代次，主机可据此区分全板重连前的旧回执。
`include "wash_def.vh"
module record_store (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        wr_i,
    input  wire [63:0] wr_data_i,
    input  wire [3:0]  epoch_i,
    input  wire        rd_i,              // 读命令（rd_filter_i 给出过滤类型）
    input  wire [1:0]  rd_filter_i,       // 0=账单 1=未归属 2=全部
    input  wire        rewind_i,          // 读游标回卷（按 rd_filter_i 选择）
    output reg  [63:0] rd_data_o,
    output reg         rd_valid_o,
    output reg  [3:0]  rd_status_o,
    output reg         rd_epoch_old_o,    // 本条记录属于旧代次
    output reg         overflow_o
);
    localparam DEPTH = 96;
    localparam AW = 7; // 0..95，自然回卷

    reg [63:0] mem [0:DEPTH-1];
    reg        valid_mem [0:DEPTH-1];
    reg [3:0]  epoch_mem [0:DEPTH-1];
    reg [6:0]  wr_ptr;
    reg [6:0]  rd_cursor [0:2];          // 三类过滤各自的游标
    reg [6:0]  filled;                   // 池中有效条数（上限 DEPTH）
    integer i, k;
    reg [7:0] scan_idx;
    reg [6:0] scan;
    reg       match;
    reg [6:0] found_idx;
    reg       have;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr    <= 7'd0;
            filled    <= 7'd0;
            overflow_o<= 1'b0;
            rd_cursor[0] <= 7'd0; rd_cursor[1] <= 7'd0; rd_cursor[2] <= 7'd0;
            for (i = 0; i < DEPTH; i = i + 1) valid_mem[i] <= 1'b0;
            rd_valid_o <= 1'b0; rd_data_o <= 64'd0; rd_status_o <= 4'd0;
            rd_epoch_old_o <= 1'b0;
        end else begin
            // 读输出保持到下一次读命令（粘性），方便主机在停读恢复后采样。

            // ----------------------------------------------------------
            // 写（与读可同拍：先写后读对新记录本拍不可见，语义清晰）
            // ----------------------------------------------------------
            if (wr_i) begin
                mem[wr_ptr]      <= wr_data_i;
                valid_mem[wr_ptr]<= 1'b1;
                epoch_mem[wr_ptr]<= epoch_i;
                if (filled == DEPTH[6:0]) begin
                    overflow_o <= 1'b1;   // 覆盖最旧条目
                end else begin
                    filled <= filled + 7'd1;
                end
                // 深度 96 不是 2 的幂，必须显式按 96 回卷，不能靠位宽自然回卷
                wr_ptr <= (wr_ptr == 7'd95) ? 7'd0 : (wr_ptr + 7'd1);
            end

            // ----------------------------------------------------------
            // 游标回卷
            // ----------------------------------------------------------
            if (rewind_i) begin
                if (rd_filter_i == 2'd2) begin
                    rd_cursor[0] <= 7'd0; rd_cursor[1] <= 7'd0; rd_cursor[2] <= 7'd0;
                end else begin
                    rd_cursor[rd_filter_i] <= 7'd0;
                end
            end

            // ----------------------------------------------------------
            // 读：从过滤游标起做首条匹配扫描（单拍组合完成，96 选 1）
            // ----------------------------------------------------------
            if (rd_i) begin
                have      = 1'b0;
                found_idx = 7'd0;
                for (k = 0; k < DEPTH; k = k + 1) begin
                    // 8 位运算后按 96 取模，避免 7 位自然回卷（128 模）越界
                    scan_idx = rd_cursor[rd_filter_i] + k[6:0];
                    if (scan_idx >= 8'd96) scan_idx = scan_idx - 8'd96;
                    scan = scan_idx[6:0];
                    if (valid_mem[scan]) begin
                        match = (rd_filter_i == 2'd2) ||
                                ((rd_filter_i == 2'd0) &&
                                 (mem[scan][63:60] == `REC_TYPE_BILL)) ||
                                ((rd_filter_i == 2'd1) &&
                                 (mem[scan][63:60] == `REC_TYPE_ORPHAN));
                        if (match && !have) begin
                            have      = 1'b1;
                            found_idx = scan;
                        end
                    end
                end
                if (have) begin
                    rd_data_o      <= mem[found_idx];
                    rd_valid_o     <= 1'b1;
                    rd_status_o    <= (epoch_mem[found_idx] != epoch_i) ?
                                      `ST_EPOCH_OLD : `ST_ACCEPT;
                    rd_epoch_old_o <= (epoch_mem[found_idx] != epoch_i);
                    // 游标推进同样按 96 回卷
                    rd_cursor[rd_filter_i] <=
                        (found_idx == 7'd95) ? 7'd0 : (found_idx + 7'd1);
                end else begin
                    rd_valid_o  <= 1'b0;
                    rd_status_o <= `ST_REC_EMPTY;
                end
            end
        end
    end
endmodule
