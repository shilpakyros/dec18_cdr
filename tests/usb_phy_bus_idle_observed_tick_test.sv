// PHY-48: anchor LS/FS idle boundaries to an observed controller tick.
// Include after usb_tests.sv in usb_tb_pkg (defines usb_base_test). Requires Xcelium read
// access to top_tb.dut.u_spd.tick_us (or override with +BUS_IDLE_TICK_PATH).
class usb_phy_bus_idle_observed_tick_test extends usb_base_test;
  `uvm_component_utils(usb_phy_bus_idle_observed_tick_test)
  // This records locally checked assertion cases; SIE-edge hold errors
  // and the final UVM report remain independent pass/fail checks.
  covergroup bus_tick_cg with function sample(int speed,int offset,int local_ok);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1};}
    cp_offset: coverpoint offset {bins edge0={0}; bins phase120={120};
                                 bins phase240={240}; bins phase360={360};
                                 bins edge479={479};}
    cp_ok: coverpoint local_ok {bins checked={1};}
    speed_phase_result: cross cp_speed,cp_offset,cp_ok;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    bus_tick_cg=new();
  endfunction

  // Check updates after NBA: SIE-facing bus_idle may change on an enabled
  // edge, or on reset, but must hold on other active clock edges.
  bit idle_monitor_done;
  int unsigned idle_hold_low_checks, idle_hold_high_checks;
  int unsigned idle_hold_violations;
  task monitor_bus_idle_enable();
    logic reset_before, enable_before, value_before;
    while(!idle_monitor_done) begin
      @(posedge vif.clk);
      reset_before=vif.rst_n;
      enable_before=vif.sie_clk_en;
      value_before=vif.bus_idle;
      #1fs;
      if(reset_before===1'b1 && vif.rst_n===1'b1 && enable_before===1'b0) begin
        if(value_before===1'b0) idle_hold_low_checks++;
        if(value_before===1'b1) idle_hold_high_checks++;
        if($isunknown(value_before) || $isunknown(vif.bus_idle) || value_before!==vif.bus_idle) begin
          idle_hold_violations++;
          if(idle_hold_violations==1)
            `uvm_error("BUS_IDLE_SIE_HOLD", $sformatf("bus_idle changed or became unknown without sie_clk_en: before=%b after=%b",value_before,vif.bus_idle))
        end
      end
    end
  endtask

  task run_tick_case(int offset, string tick_path);
    logic [1:0] j_state, k_state;
    uvm_hdl_data_t tick_value;
    int guard, elapsed;
    bit tick_seen, early, unknown_seen;
    j_state=usb_model::symbol(vif.speed,1);
    k_state=usb_model::symbol(vif.speed,0);
    // Keep the whole K pulse below the 2.5-us qualified-resume filter:
    // 32 clocks plus at most 480 to tick and 479 to the chosen offset.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    repeat(32) @(negedge vif.clk);
    tick_seen=0; guard=0;
    while(!tick_seen && guard<960) begin
      @(negedge vif.clk); guard++;
      if(!uvm_hdl_read(tick_path,tick_value))
        `uvm_fatal("BUS_TICK_READ",$sformatf("Cannot read tick path %s",tick_path))
      if(tick_value[0]===1'b1) tick_seen=1;
      else if(tick_value[0]!==1'b0)
        `uvm_fatal("BUS_TICK_UNKNOWN","Controller tick is unknown")
    end
    if(!tick_seen) `uvm_fatal("BUS_TICK_TIMEOUT","No controller tick observed within 960 PHY clocks")
    repeat(offset) @(negedge vif.clk);
    if(vif.bus_idle!==1'b0)
      `uvm_error("BUS_TICK_SETUP",$sformatf("bus_idle did not clear during K before offset %0d",offset))
    {vif.analog_dp,vif.analog_dm}=j_state;
    elapsed=0; early=0; unknown_seen=0;
    while(vif.bus_idle!==1'b1 && elapsed<480*5100) begin
      @(negedge vif.clk); elapsed++;
      if(vif.bus_idle!==1'b0 && vif.bus_idle!==1'b1) unknown_seen=1;
      if(elapsed<480*5000 && vif.bus_idle===1'b1) early=1;
    end
    if(vif.bus_idle!==1'b1)
      `uvm_error("BUS_TICK_TIMEOUT",$sformatf("bus_idle did not assert for phase %0d",offset))
    if(early || elapsed<480*5000)
      `uvm_error("BUS_TICK_EARLY",$sformatf("bus_idle asserted before 5 ms: phase=%0d clocks=%0d",offset,elapsed))
    if(unknown_seen) `uvm_error("BUS_TICK_X","bus_idle became unknown during idle")
    if(vif.suspended!==1'b1)
      `uvm_error("BUS_TICK_SUSPEND",$sformatf("Expected suspended=1, got %b",vif.suspended))
    bus_tick_cg.sample(int'(vif.speed),offset,
                       int'(vif.bus_idle===1'b1 && !early && !unknown_seen &&
                            elapsed>=480*5000 && vif.suspended===1'b1));
    `uvm_info("BUS_TICK_RESULT",$sformatf("speed=%0d tick_to_idle_clocks=%0d idle_to_assert_clocks=%0d early=%0b",vif.speed,offset,elapsed,early),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    string tick_path;
    speed_t capability;
    int offsets[5];
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("BUS_TICK_SCOPE","Use USB_SPEED=0 or 1; HS revert timing has a separate test")
    tick_path="top_tb.dut.u_spd.tick_us";
    if($value$plusargs("BUS_IDLE_TICK_PATH=%s",tick_path)) begin end
    if(!uvm_hdl_check_path(tick_path))
      `uvm_fatal("BUS_TICK_PATH",$sformatf("No readable tick at %s; set +BUS_IDLE_TICK_PATH and enable read access",tick_path))
    offsets[0]=0; offsets[1]=120; offsets[2]=240; offsets[3]=360; offsets[4]=479;
    idle_monitor_done=0;
    idle_hold_low_checks=0; idle_hold_high_checks=0; idle_hold_violations=0;
    fork
      monitor_bus_idle_enable();
      begin
        foreach(offsets[i]) begin
          if(vif.speed!==capability || vif.phy_speed!==capability)
            `uvm_fatal("BUS_TICK_SPEED","Capability or active speed changed")
          run_tick_case(offsets[i],tick_path);
        end
        idle_monitor_done=1;
      end
    join
    if(idle_hold_low_checks==0 || idle_hold_high_checks==0)
      `uvm_error("BUS_TICK_HOLD_COVER",$sformatf("Disabled-edge samples low=%0d high=%0d",idle_hold_low_checks,idle_hold_high_checks))
    `uvm_info("BUS_TICK_SUMMARY",$sformatf("speed=%0d phases=5 disabled_low=%0d disabled_high=%0d violations=%0d",capability,idle_hold_low_checks,idle_hold_high_checks,idle_hold_violations),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
