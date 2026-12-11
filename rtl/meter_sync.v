// 异步水表输入通道。
// 两级触发器做亚稳态隔离，随后要求输入连续 STABLE_TICKS 拍保持不变才改变
// 内部稳定电平；输入高/低电平最短时间均为 4 个控制时钟，故 4 拍稳定判据
// 可滤除一切短于契约的毛刺，且不丢失任何合法电平。
// pulse_o 为稳定电平上的上升沿单拍脉冲（每个计量单位一次）。
module meter_sync #(
    parameter STABLE_TICKS = 4
)(
    input  wire clk,
    input  wire rst_n,
    input  wire async_i,   // 来自水表的异步电平
    output reg  pulse_o,   // 同步确认后的有效单位脉冲（一拍）
    output reg  level_o    // 同步后的稳定电平
);
    reg        s1, s2;
    reg [2:0]  stable_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1         <= 1'b0;
            s2         <= 1'b0;
            level_o    <= 1'b0;
            stable_cnt <= 3'd0;
            pulse_o    <= 1'b0;
        end else begin
            // 两级同步链
            s1 <= async_i;
            s2 <= s1;
            pulse_o <= 1'b0;
            if (s2 == level_o) begin
                stable_cnt <= 3'd0;        // 电平保持，重新计数
            end else if (stable_cnt == STABLE_TICKS - 1) begin
                level_o    <= s2;          // 连续 4 拍不同 -> 接受新电平
                stable_cnt <= 3'd0;
                if (s2 == 1'b1)
                    pulse_o <= 1'b1;       // 上升沿 = 一个计量单位
            end else begin
                stable_cnt <= stable_cnt + 3'd1;
            end
        end
    end
endmodule
