`timescale 1ns/1ps
// Elastic-buffer unit test: deliberately collide the last data byte with
// the falling edge of in_active. This is not a PHY-top stimulus or coverage
// claim. The external output sequence is checked independently; hierarchy
// is used only to confirm the collision and reserved-slot setup.
module eb_end_collision_tb;
  localparam int DEPTH=16;
  localparam int PREFILL=2;

  logic clk=0;
  always #1 clk=~clk;
  logic rst_n=0, sie_clk_en=0;
  logic in_active=0, in_valid=0, in_sop=0, in_eop=0, in_error=0;
  logic in_stuff_err=0, in_align_err=0, in_line_err=0;
  logic in_sync_err=0, in_bus_reset=0;
  logic [7:0] in_data=0;
  logic [1:0] in_line_state=2'b10;
  wire [7:0] DataOut;
  wire RxValid,RxActive,RxError,rx_sop,rx_eop;
  wire rx_stuff_err,rx_align_err,rx_line_err,rx_sync_err,rx_bus_reset,rx_eb_overflow;
  wire [1:0] LineState;

  usb_rx_elastic_buffer #(.WIDTH(8),.DEPTH(DEPTH),.PREFILL(PREFILL)) dut(.*);

  bit capture, expect_overflow, saw_active, saw_finish;
  int received, end_count;
  logic sampled_end_pop;

  // Sample the pre-NBA end-token pop and post-NBA SIE-facing results.
  always @(posedge clk) begin
    sampled_end_pop=dut.end_pop;
    #0.001;
    if(capture && rst_n && sie_clk_en) begin
      if(RxActive === 1'b1) saw_active=1;
      if(RxValid === 1'b1) begin
        if(RxActive !== 1'b1)
          $fatal(1,"RxValid without RxActive");
        if(DataOut !== 8'(received))
          $fatal(1,"byte %0d expected=%02x actual=%02x",received,8'(received),DataOut);
        if(rx_sop !== (received==0))
          $fatal(1,"unexpected SOP on byte %0d: %b",received,rx_sop);
        if(rx_eop !== (!expect_overflow && received==1))
          $fatal(1,"unexpected EOP on byte %0d: %b",received,rx_eop);
        received++;
      end else if(RxValid !== 1'b0) $fatal(1,"RxValid unknown");
      if(sampled_end_pop === 1'b1) begin
        end_count++;
        if(RxActive !== 1'b1 || RxValid !== 1'b0)
          $fatal(1,"invalid SIE status at end token");
        if(RxError !== expect_overflow || rx_eb_overflow !== expect_overflow)
          $fatal(1,"end status: expected overflow=%0b RxError=%b overflow=%b",expect_overflow,RxError,rx_eb_overflow);
      end
      if(saw_active && RxActive === 1'b0) saw_finish=1;
    end
  end

  task reset_case();
    @(negedge clk); rst_n=0; sie_clk_en=0; capture=0;
    in_active=0; in_valid=0; in_sop=0; in_eop=0; in_error=0;
    in_stuff_err=0; in_align_err=0; in_line_err=0;
    repeat(4) @(negedge clk);
    rst_n=1;
    repeat(2) @(negedge clk);
  endtask

  task collision_case(bit overflow_case);
    int total_bytes, expected_bytes, guard;
    reset_case();
    expect_overflow=overflow_case;
    total_bytes=overflow_case ? DEPTH-1 : 2;
    expected_bytes=overflow_case ? DEPTH-2 : 2;
    received=0; end_count=0; saw_active=0; saw_finish=0;

    // Keep reads disabled. First enqueue START, then data. In the overflow
    // case, START + DEPTH-2 bytes leaves precisely the reserved final slot.
    @(negedge clk); in_active=1; in_valid=0;
    @(negedge clk);
    for(int i=0;i<total_bytes;i++) begin
      if(overflow_case && i==total_bytes-1 && dut.level !== DEPTH-1)
        $fatal(1,"reserved-slot setup: level=%0d expected=%0d",dut.level,DEPTH-1);
      in_valid=1; in_data=8'(i); in_sop=(i==0); in_eop=(i==total_bytes-1);
      if(i==total_bytes-1) in_active=0;
      @(negedge clk);
    end
    // The last data beat and in_active falling were sampled together.
    if(dut.end_pend !== 1'b1)
      $fatal(1,"end token was not deferred on data/end collision");
    in_valid=0; in_sop=0; in_eop=0;
    @(negedge clk);
    if(dut.end_pend !== 1'b0)
      $fatal(1,"deferred end token did not enqueue");
    if(overflow_case && dut.level !== DEPTH)
      $fatal(1,"end token did not occupy reserved slot: level=%0d",dut.level);

    capture=1; sie_clk_en=1;
    guard=0;
    while(!saw_finish && guard<4*DEPTH+50) begin
      @(negedge clk); guard++;
    end
    if(!saw_finish || end_count!=1 || received!=expected_bytes)
      $fatal(1,"case=%0b finish=%0b end_tokens=%0d bytes=%0d expected=%0d",overflow_case,saw_finish,end_count,received,expected_bytes);
    repeat(8) @(negedge clk);
    if(end_count!=1 || received!=expected_bytes || RxActive !== 1'b0)
      $fatal(1,"case=%0b duplicate token or unfinished packet",overflow_case);
    capture=0; sie_clk_en=0;
    $display("EB_COLLISION_CASE_PASS overflow=%0b retained=%0d end_tokens=%0d",overflow_case,received,end_count);
  endtask

  initial begin
    collision_case(0);
    collision_case(1);
    $display("EB_COLLISION_UNIT_PASS");
    $finish;
  end
endmodule
