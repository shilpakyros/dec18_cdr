`timescale 1ns/1ps
// Unit-level check of simultaneous RX-token enqueue and SIE dequeue.
// The input is driven directly; this does not claim a PHY-top occurrence.
module eb_simultaneous_io_tb;
  localparam int DEPTH=16;
  localparam int PREFILL=2;
  logic clk=0;
  always #1 clk=~clk;
  logic rst_n=0,sie_clk_en=0;
  logic in_active=0,in_valid=0,in_sop=0,in_eop=0,in_error=0;
  logic in_stuff_err=0,in_align_err=0,in_line_err=0;
  logic in_sync_err=0,in_bus_reset=0;
  logic [7:0] in_data=0;
  logic [1:0] in_line_state=2'b10;
  wire [7:0] DataOut;
  wire RxValid,RxActive,RxError,rx_sop,rx_eop;
  wire rx_stuff_err,rx_align_err,rx_line_err,rx_sync_err,rx_bus_reset,rx_eb_overflow;
  wire [1:0] LineState;
  usb_rx_elastic_buffer #(.WIDTH(8),.DEPTH(DEPTH),.PREFILL(PREFILL)) dut(.*);

  task simultaneous_edge(string label);
    int old_level;
    @(posedge clk);
    old_level=int'(dut.level);
    if(dut.push !== 1'b1 || dut.pop !== 1'b1)
      $fatal(1,"%s did not perform simultaneous push/pop: push=%b pop=%b",label,dut.push,dut.pop);
    #0.001;
    if(dut.level !== old_level)
      $fatal(1,"%s changed level across simultaneous push/pop: before=%0d after=%0d",label,old_level,dut.level);
  endtask

  task sample_edge();
    @(posedge clk); #0.001;
  endtask

  initial begin
    repeat(4) @(negedge clk); rst_n=1;
    repeat(2) @(negedge clk);
    // Block SIE reads and enqueue START + three data tokens. This is above
    // PREFILL=2 while still well below the reserved-slot boundary.
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk);
    for(int i=0;i<3;i++) begin
      in_valid=1; in_data=8'(i); in_sop=(i==0); in_eop=0;
      @(negedge clk);
    end
    if(dut.level !== 4)
      $fatal(1,"setup level=%0d expected=4",dut.level);

    // Push last data while popping START on the same clock.
    in_valid=1; in_data=8'h03; in_sop=0; in_eop=1; sie_clk_en=1;
    simultaneous_edge("DATA plus START");
    if(RxActive !== 1'b1 || RxValid !== 1'b0)
      $fatal(1,"START output mismatch during simultaneous DATA push");

    // Push END while popping first DATA on the same clock.
    @(negedge clk); in_valid=0; in_eop=0; in_active=0;
    simultaneous_edge("END plus DATA");
    if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'h00 ||
       rx_sop !== 1'b1 || rx_eop !== 1'b0)
      $fatal(1,"first DATA/markers mismatch during simultaneous END push");

    for(int i=1;i<4;i++) begin
      sample_edge();
      if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'(i) ||
         rx_sop !== 1'b0 || rx_eop !== (i==3))
        $fatal(1,"DATA %0d mismatch: active=%b valid=%b data=%02x sop=%b eop=%b",i,RxActive,RxValid,DataOut,rx_sop,rx_eop);
    end
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0 || RxError !== 1'b0 ||
       rx_eb_overflow !== 1'b0)
      $fatal(1,"END token output mismatch");
    sample_edge();
    if(RxActive !== 1'b0 || RxValid !== 1'b0 || dut.level !== 0)
      $fatal(1,"packet did not finish or buffer did not empty");
    repeat(4) begin
      sample_edge();
      if(RxActive !== 1'b0 || RxValid !== 1'b0)
        $fatal(1,"unexpected extra RX activity after packet");
    end
    $display("EB_SIMULTANEOUS_IO_UNIT_PASS data_start=1 end_data=1 bytes=4");
    $finish;
  end
endmodule
