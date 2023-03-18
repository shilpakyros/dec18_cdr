// PHY-49: idle HS test-mode entry latency across all SIE-enable phases.
// Include after usb_tests.sv within usb_tb_pkg. Diagnostic mode prevents
// forced J/K and generated test packets from entering nominal TX scoring.
class usb_phy_testmode_entry_phase_test extends usb_base_test;
  `uvm_component_utils(usb_phy_testmode_entry_phase_test)
  // Records the local entry/hold check. It does not replace waveform
  // decoding, busy-takeover checking, or the UVM result summary.
  covergroup entry_phase_cg with function sample(int mode, int phase_offset, int entry_ok);
    option.per_instance=1;
    cp_mode: coverpoint mode {bins test_j={1}; bins test_k={2}; bins test_packet={4};}
    cp_phase: coverpoint phase_offset {bins phase_bins[]={[0:7]};}
    cp_result: coverpoint entry_ok {bins observed={1};}
    mode_phase_entry: cross cp_mode,cp_phase,cp_result;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    entry_phase_cg=new();
  endfunction

  task run_case(int mode, int offset);
    int guard, latency, limit;
    logic [1:0] expected_line;
    bit started, bad_hold;
    if(vif.speed!==HS || vif.phy_speed!==HS)
      `uvm_fatal("TM_PHASE_SPEED","HS capability and operating speed are required")
    vif.diag_mode=1;
    repeat(32) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0)
      `uvm_fatal("TM_PHASE_SETUP","TX not idle before test-mode request")

    // Observe an enabled edge at a falling edge, then count offset PHY
    // clocks. The selector and valid remain asserted until the next reset.
    guard=0;
    while(vif.sie_clk_en!==1'b1 && guard<16) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.sie_clk_en!==1'b1)
      `uvm_fatal("TM_PHASE_ENABLE","No SIE enable observed")
    repeat(offset) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0)
      `uvm_fatal("TM_PHASE_BUSY","TX became busy before request")
    vif.test_sel=byte'(mode); vif.test_mode_active=1'b1;
    limit=(mode==4)?112:60;
    expected_line=(mode==1)?2'b10:2'b01;
    latency=0; started=0;
    while(!started && latency<limit) begin
      @(negedge vif.clk); #1fs; latency++;
      if(vif.tx_valid===1'b1) begin
        if(mode==4 || {vif.dp,vif.dm}===expected_line) started=1;
        else `uvm_error("TM_PHASE_LINE",$sformatf("mode=%0d phase=%0d unexpected driven line=%b",mode,offset,{vif.dp,vif.dm}))
      end else if(vif.tx_valid!==1'b0)
        `uvm_error("TM_PHASE_TX_X","tx_valid became unknown during entry")
    end
    if(!started)
      `uvm_error("TM_PHASE_TIMEOUT",$sformatf("mode=%0d phase=%0d did not drive within %0d clocks",mode,offset,limit))
    bad_hold=0;
    if(started && mode!=4) begin
      repeat(16) begin
        @(negedge vif.clk); #1fs;
        if(vif.tx_valid!==1'b1 || {vif.dp,vif.dm}!==expected_line) bad_hold=1;
      end
      if(bad_hold) `uvm_error("TM_PHASE_HOLD",$sformatf("mode=%0d phase=%0d J/K drive was not maintained",mode,offset))
    end
    entry_phase_cg.sample(mode,offset,int'(started && !bad_hold));
    `uvm_info("TM_PHASE_RESULT",$sformatf("mode=%02x sie_phase=%0d latency_clocks=%0d limit=%0d started=%b hold_bad=%b",mode,offset,latency,limit,started,bad_hold),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int modes[3];
    bit first_case;
    phase.raise_objection(this);
    initialize();
    if(vif.speed!==HS || vif.phy_speed!==HS)
      `uvm_fatal("TM_PHASE_SPEED","Run with USB_SPEED=2")
    modes[0]=1; modes[1]=2; modes[2]=4;
    first_case=1;
    foreach(modes[i]) begin
      for(int offset=0;offset<8;offset++) begin
        if(!first_case) configure_speed(2);
        first_case=0;
        run_case(modes[i],offset);
      end
    end
    // Exit the final latched request using reset, then restore normal setup.
    configure_speed(2);
    `uvm_info("TM_PHASE_SUMMARY","Completed 24 idle HS entry cases: J, K and Test_Packet across eight SIE phases",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
