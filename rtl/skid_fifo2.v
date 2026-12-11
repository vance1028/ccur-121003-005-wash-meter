// 两拍深的记录输出缓冲：一个引擎最坏在同一拍同时产生“账单 + 未归属脉冲”
// 两条记录，两深保证顶层按拍轮转取走时不丢记录。
module skid_fifo2 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        push_i,
    input  wire [63:0] push_data_i,
    input  wire        pop_i,
    output wire        valid_o,
    output wire [63:0] data_o,
    output wire        full_o
);
    reg [63:0] mem [0:1];
    reg [1:0]  head, tail, used;

    wire do_push = push_i && (used != 2'd2 || pop_i);
    wire do_pop  = pop_i  && (used != 2'd0);

    assign full_o  = (used == 2'd2);
    assign valid_o = (used != 2'd0);
    assign data_o  = mem[head[0]]; // 组合读头

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head <= 2'd0; tail <= 2'd0; used <= 2'd0;
        end else begin
            if (do_push) mem[tail[0]] <= push_data_i;
            tail <= tail + {1'b0, do_push};
            head <= head + {1'b0, do_pop};
            used <= used + {1'b0, do_push} - {1'b0, do_pop};
        end
    end
endmodule
