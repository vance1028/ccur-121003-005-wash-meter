`timescale 1ns/1ps
// 独立的外设或引脚刺激，供查看来件的实际时序。
module pin_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/pins.vcd");
    $dumpvars(0,pin_tb);
end
reg sysclk=0;
reg [3:0] pulse=0,drain=0,cancel=0;
reg read_ready=1;
always #5 sysclk=~sysclk;
always @(posedge sysclk) $display("TICK t=%0t pulse=%b drain=%b cancel=%b read_ready=%b",$time,pulse,drain,cancel,read_ready);
initial begin
    #13 pulse[2]=1;
    if(BOUNDARY) begin #2 pulse[3]=1;read_ready=0;#10 drain[2]=1;cancel[2]=1;#10 drain=0;cancel=0;#23 pulse=0;#45 pulse[2]=1;#40 pulse=0;#50 read_ready=1;end
    else begin #40 pulse=0;#42 pulse[0]=1;#40 pulse=0;#25 drain[2]=1;#10 drain=0;end
    #30 $finish;
end
endmodule
