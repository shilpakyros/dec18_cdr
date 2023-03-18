`timescale 1ns/1ps
// Elastic-buffer unit-level prefill tests at elaboration-time parameters.
// For PREFILL=1, START+END is already above the threshold, so the two
// release reasons cannot be separated with a complete packet; that case
// reports the short-only check as skipped rather than claiming coverage.
`ifndef EB_CHECK_DEPTH
`define EB_CHECK_DEPTH 16
`endif
`ifndef EB_CHECK_PREFILL
`define EB_CHECK_PREFILL 4
`endif
module eb_prefill_sweep_tb;
  localparam int DEPTH=`EB_CHECK_DEPTH;
  localparam int PREFILL=`EB_CHECK_PREFILL;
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
    @(negedge clk); rst_n=0; sie_clk_en=0;
    in_active=0; in_valid=0; in_sop=0; in_eop=0; in_error=0;
    repeat(4) @(negedge clk);
    rst_n=1;
    repeat(2) @(negedge clk);
  endtask

  task sample_edge();
    @(posedge clk); #0.001;
  endtask

  task short_end_release();
    int bytes, expected_level;
    if(PREFILL<2) begin
      $display("EB_PREFILL_SHORT_END_SKIP depth=%0d prefill=%0d reason=not_independent",DEPTH,PREFILL);
      return;
    end
    // A zero-byte packet is necessary at PREFILL=2: START+END=2.
    // At larger PREFILL, use one byte: START+DATA+END=3.
    bytes=(PREFILL==2)?0:1;
    expected_level=bytes+2;
    reset_case();
    @(negedge clk); in_active=1; in_valid=0;
    if(bytes==1) begin
      @(negedge clk); in_valid=1; in_data=8'h5a; in_sop=1; in_eop=1;
      @(negedge clk); in_valid=0; in_sop=0; in_eop=0;
    end else begin
      @(negedge clk);
    end
    if(dut.level !== bytes+1 || dut.end_cnt !== 0)
      $fatal(1,"short setup: level=%0d end_count=%0d",dut.level,dut.end_cnt);
    sie_clk_en=1;
    repeat(4) begin
      sample_edge();
      if(RxActive !== 1'b0 || RxValid !== 1'b0 || dut.level !== bytes+1)
        $fatal(1,"START released before prefill or END");
    end
    @(negedge clk); sie_clk_en=0; in_active=0;
    @(negedge clk);
    if(dut.level !== expected_level || dut.level>PREFILL ||
       dut.end_cnt !== 1 || dut.start_ok !== 1'b1)
      $fatal(1,"short setup after END: level=%0d prefill=%0d end_count=%0d start_ok=%b",dut.level,PREFILL,dut.end_cnt,dut.start_ok);
    sie_clk_en=1;
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0)
      $fatal(1,"short packet START did not release after END");
    if(bytes==1) begin
      sample_edge();
      if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'h5a || rx_sop !== 1'b1 || rx_eop !== 1'b1)
        $fatal(1,"short packet DATA/markers mismatch");
    end
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0 || RxError !== 1'b0 || rx_eb_overflow !== 1'b0)
      $fatal(1,"short packet END status mismatch");
    sample_edge();
    if(RxActive !== 1'b0 || RxValid !== 1'b0)
      $fatal(1,"short packet did not finish cleanly");
    $display("EB_PREFILL_SHORT_END_PASS depth=%0d prefill=%0d bytes=%0d level=%0d",DEPTH,PREFILL,bytes,expected_level);
  endtask

  task threshold_release();
    reset_case();
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk);
    // START plus PREFILL-1 data tokens reaches level=PREFILL exactly.
    for(int i=0;i<PREFILL-1;i++) begin
      in_valid=1; in_data=8'(i); in_sop=(i==0); in_eop=0;
      @(negedge clk);
    end
    in_valid=0; in_sop=0;
    if(dut.level !== PREFILL || dut.end_cnt !== 0 || dut.start_ok !== 1'b0)
      $fatal(1,"threshold-minus setup: level=%0d prefill=%0d end=%0d start_ok=%b",dut.level,PREFILL,dut.end_cnt,dut.start_ok);
    sie_clk_en=1;
    repeat(4) begin
      sample_edge();
      if(RxActive !== 1'b0 || RxValid !== 1'b0 || dut.level !== PREFILL)
        $fatal(1,"START released at level=PREFILL without END");
    end
    // One additional byte crosses the level threshold; no END is present.
    @(negedge clk);
    sie_clk_en=0; in_valid=1; in_data=8'(PREFILL-1);
    in_sop=(PREFILL==1); in_eop=1;
    @(negedge clk); in_valid=0; in_sop=0; in_eop=0;
    if(dut.level !== PREFILL+1 || dut.end_cnt !== 0 || dut.start_ok !== 1'b1)
      $fatal(1,"threshold-plus setup: level=%0d prefill=%0d end=%0d start_ok=%b",dut.level,PREFILL,dut.end_cnt,dut.start_ok);
    sie_clk_en=1;
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0)
      $fatal(1,"threshold did not release START before END");
    @(negedge clk); in_active=0;
    for(int i=0;i<PREFILL;i++) begin
      sample_edge();
      if(RxActive !== 1'b1 || RxValid !== 1'b1 || DataOut !== 8'(i) ||
         rx_sop !== (i==0) || rx_eop !== (i==PREFILL-1))
        $fatal(1,"threshold DATA %0d mismatch: valid=%b data=%02x sop=%b eop=%b",i,RxValid,DataOut,rx_sop,rx_eop);
    end
    sample_edge();
    if(RxActive !== 1'b1 || RxValid !== 1'b0 || RxError !== 1'b0 || rx_eb_overflow !== 1'b0)
      $fatal(1,"threshold packet END status mismatch");
    sample_edge();
    if(RxActive !== 1'b0 || RxValid !== 1'b0)
      $fatal(1,"threshold packet did not finish cleanly");
    $display("EB_PREFILL_THRESHOLD_PASS depth=%0d prefill=%0d",DEPTH,PREFILL);
  endtask

  initial begin
    if(DEPTH<8 || (DEPTH & (DEPTH-1))!=0 || PREFILL<1 || PREFILL>=DEPTH-2)
      $fatal(1,"Invalid parameters DEPTH=%0d PREFILL=%0d",DEPTH,PREFILL);
    short_end_release();
    threshold_release();
    $display("EB_PREFILL_SWEEP_CASE_PASS depth=%0d prefill=%0d",DEPTH,PREFILL);
    $finish;
  end
endmodule
