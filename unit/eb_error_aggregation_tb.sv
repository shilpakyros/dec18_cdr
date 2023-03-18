`timescale 1ns/1ps
// Directed elastic-buffer unit test for combined final error causes and
// next-packet status clearing. No PHY pin or protocol behavior is modeled.
module eb_error_aggregation_tb;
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

  bit capture, expect_overflow, expect_line, expect_stuff;
  bit saw_active, saw_finish, prev_active;
  int received, expected_bytes, end_count, active_rises;
  logic end_pop_before;

  function automatic byte unsigned data_for(int index);
    return byte'((index*73+29)&8'hff);
  endfunction

  // Capture the end-token pop before NBA; inspect public outputs after NBA.
  always @(posedge clk) begin
    end_pop_before=dut.end_pop;
    #0.001;
    if(capture && rst_n && sie_clk_en) begin
      if(RxActive === 1'b1 && !prev_active) begin
        active_rises++;
        if(RxError !== 1'b0 || rx_line_err !== 1'b0 ||
           rx_stuff_err !== 1'b0 || rx_eb_overflow !== 1'b0)
          $fatal(1,"stale error status at next START");
      end
      if(RxActive === 1'b1) saw_active=1;
      if(RxValid === 1'b1) begin
        if(RxActive !== 1'b1 || DataOut !== data_for(received))
          $fatal(1,"byte %0d expected=%02x actual=%02x active=%b",received,data_for(received),DataOut,RxActive);
        if(rx_sop !== (received==0))
          $fatal(1,"unexpected SOP on retained byte %0d",received);
        if(rx_eop !== (!expect_overflow && received==expected_bytes-1))
          $fatal(1,"unexpected EOP on retained byte %0d",received);
        received++;
      end else if(RxValid !== 1'b0) $fatal(1,"RxValid unknown");
      if(end_pop_before === 1'b1) begin
        end_count++;
        if(RxActive !== 1'b1 || RxValid !== 1'b0 ||
           RxError !== (expect_overflow || expect_line || expect_stuff) ||
           rx_eb_overflow !== expect_overflow || rx_line_err !== expect_line ||
           rx_stuff_err !== expect_stuff || rx_align_err !== 1'b0)
          $fatal(1,"end flags wrong: active=%b valid=%b error=%b overflow=%b line=%b stuff=%b align=%b",RxActive,RxValid,RxError,rx_eb_overflow,rx_line_err,rx_stuff_err,rx_align_err);
      end
      if(saw_active && RxActive === 1'b0) saw_finish=1;
      if($isunknown(RxActive)) $fatal(1,"RxActive unknown");
      prev_active=(RxActive === 1'b1);
    end
  end

  task packet_case(int bytes,bit overflow_case,bit line_case,bit stuff_case);
    int guard;
    @(negedge clk); sie_clk_en=0; capture=0;
    expect_overflow=overflow_case; expect_line=line_case; expect_stuff=stuff_case;
    expected_bytes=overflow_case ? DEPTH-2 : bytes;
    received=0; end_count=0; active_rises=0;
    saw_active=0; saw_finish=0; prev_active=0;
    in_line_err=0; in_stuff_err=0; in_error=0;
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk);
    for(int i=0;i<bytes;i++) begin
      in_valid=1; in_data=data_for(i); in_sop=(i==0); in_eop=(i==bytes-1);
      // Hold packet-error causes while in_active=1, including its last edge.
      if(i==bytes-1) begin
        in_line_err=line_case; in_stuff_err=stuff_case;
        in_error=line_case || stuff_case;
      end
      @(negedge clk);
    end
    in_active=0; in_valid=0; in_sop=0; in_eop=0;
    @(negedge clk); // allow the end token to be written
    capture=1; sie_clk_en=1;
    guard=0;
    while(!saw_finish && guard<4*DEPTH+50) begin
      @(negedge clk); guard++;
    end
    if(!saw_finish || active_rises!=1 || end_count!=1 || received!=expected_bytes)
      $fatal(1,"case overflow=%0b line=%0b stuff=%0b finish=%0b active_rises=%0d ends=%0d bytes=%0d expected=%0d",overflow_case,line_case,stuff_case,saw_finish,active_rises,end_count,received,expected_bytes);
    repeat(8) @(negedge clk);
    if(received!=expected_bytes || end_count!=1 || RxActive !== 1'b0)
      $fatal(1,"duplicate byte/end or unfinished packet");
    capture=0; sie_clk_en=0;
    in_line_err=0; in_stuff_err=0; in_error=0;
    $display("EB_ERROR_CASE_PASS overflow=%0b line=%0b stuff=%0b retained=%0d",overflow_case,line_case,stuff_case,received);
  endtask

  initial begin
    repeat(4) @(negedge clk); rst_n=1;
    packet_case(DEPTH+4,1,0,0); // overflow only
    packet_case(3,0,0,0);       // clean packet clears old flags
    packet_case(DEPTH+4,1,1,0); // overflow and line error
    packet_case(3,0,0,0);
    packet_case(4,0,1,1);       // line and stuff errors without overflow
    packet_case(3,0,0,0);
    $display("EB_ERROR_AGGREGATION_UNIT_PASS");
    $finish;
  end
endmodule
