`timescale 1ns/1ps
// 外部板卡约束的独立线路刺激。
module environment_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/environment.vcd");
    $dumpvars(0,environment_tb);
end
reg clk=0;
reg [3:0] water=0, draining=0;
reg [1:0] pump=2;
reg reader_ready=1;
reg [2:0] available_requests=0;
integer tick=0;
always #5 clk=~clk;
always @(posedge clk) begin
    tick=tick+1;
    if(tick==2||tick==12||tick==24||tick==40)
        $display("PUMP_STIM tick=%0d supply=%0d water=%b drained=%b requests=%b reader=%b",tick,pump,water,draining,available_requests,reader_ready);
end
initial begin
    #14 water[2]=1;available_requests=2'b11;
    if(BOUNDARY) begin
        #41 water=0;reader_ready=0;
        #44 water[2]=1;draining[2]=1;
        #50 water=0;draining=0;available_requests[2]=1;
        #180 reader_ready=1;
    end else begin
        #80 water=0;draining[2]=1;
        #30 draining=0;
    end
    #120 $finish;
end
endmodule
