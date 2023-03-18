`timescale 1ns/1ps
// Unit test of the elastic-buffer T_START release rules. PREFILL=4 makes a
// complete one-byte packet occupy 3 tokens, still below the level threshold.
// It is unit-level stimulus, not evidence that a PHY-top run used PREFILL=4.
module eb_prefill_tb;
  localparam int DEPTH=16;
  localparam int PREFILL=4;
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

  task reset_case();
    @(negedge clk);
    rst_n=0; sie_clk_en=0; in_active=0; in_valid=0;
    in_sop=0; in_eop=0; in_error=0;
    repeat(4) @(negedge clk);
    rst_n=1;
    repeat(2) @(negedge clk);
  endtask

  task sample_edge();
    @(posedge clk); #0.001;
  endtask

  task short_packet_end_release();
    reset_case();
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk); in_valid=1; in_data=8'h5a; in_sop=1; in_eop=1;
    @(negedge clk); in_valid=0; in_sop=0; in_eop=0;
    // START + DATA = 2 <= PREFILL=4; no end token exists yet.
    if(dut.level !== 2 || dut.end_cnt !== 0)
      $fatal(1,"short setup: level=%0d end_count=%0d",dut.level,dut.end_cnt);
    sie_clk_en=1;
    repeat(4) begin
      sample_edge();
      if(RxActive !== 1'b0 || RxValid !== 1'b0 || dut.level !== 2)
        $fatal(1,"START released before prefill or end token");
    end
    @(negedge clk); sie_clk_en=0; in_active=0;
    @(negedge clk);
    if(dut.level !== 3 || dut.end_cnt !== 1 || dut.start_ok !== 1'b1)
      $fatal(1,"short end setup: level=%0d end_count=%0d start_ok=%b",dut.level,dut.end_cnt,dut.start_ok);
    sie_clk_en=1;
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0)
      $fatal(1,"short packet START did not release after END arrived");
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'h5a || rx_sop !== 1'b1 || rx_eop !== 1'b1)
      $fatal(1,"short packet DATA or markers mismatch");
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0 || RxError !== 1'b0 || rx_eb_overflow !== 1'b0)
      $fatal(1,"short packet END status mismatch");
    sample_edge();
    if(RxActive !== 1'b0 || RxValid !== 1'b0)
      $fatal(1,"short packet did not finish cleanly");
    $display("EB_PREFILL_SHORT_END_PASS level_at_release=3 prefill=4 bytes=1");
  endtask

  task threshold_release();
    reset_case();
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk);
    for(int i=0;i<5;i++) begin
      in_valid=1; in_data=8'(i); in_sop=(i==0); in_eop=(i==4);
      @(negedge clk);
    end
    in_valid=0; in_sop=0; in_eop=0;
    // START + five DATA tokens = 6 > PREFILL, with no END token.
    if(dut.level !== 6 || dut.end_cnt !== 0 || dut.start_ok !== 1'b1)
      $fatal(1,"threshold setup: level=%0d end_count=%0d start_ok=%b",dut.level,dut.end_cnt,dut.start_ok);
    sie_clk_en=1;
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0)
      $fatal(1,"threshold did not release START before END");
    // End the input packet as SIE begins draining the queued bytes.
    @(negedge clk); in_active=0;
    for(int i=0;i<5;i++) begin
      sample_edge();
      if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'(i) ||
         rx_sop !== (i==0) || rx_eop !== (i==4))
        $fatal(1,"threshold DATA %0d mismatch: valid=%b data=%02x sop=%b eop=%b",i,RxValid,DataOut,rx_sop,rx_eop);
    end
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0 || RxError !== 1'b0 || rx_eb_overflow !== 1'b0)
      $fatal(1,"threshold packet END status mismatch");
    sample_edge();
    if(RxActive !== 1'b0 || RxValid !== 1'b0)
      $fatal(1,"threshold packet did not finish cleanly");
    $display("EB_PREFILL_THRESHOLD_PASS level_at_release=6 prefill=4 bytes=5");
  endtask

  initial begin
    short_packet_end_release();
    threshold_release();
    $display("EB_PREFILL_UNIT_PASS");
    $finish;
  end
endmodule
