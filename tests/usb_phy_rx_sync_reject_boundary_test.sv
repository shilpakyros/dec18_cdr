// PHY-08: malformed final SYNC symbol and overlong alternating run.
// Include after usb_fault_tests.sv within usb_tb_pkg. Error traffic is
// observed separately and followed by a normally scored recovery packet.
class usb_phy_rx_sync_reject_boundary_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_sync_reject_boundary_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_bad_sync(bit overlong);
    logic [1:0] bits[$];
    int alternating_count,cpb,before_rx;
    bit observing,marker_seen;
    cpb=usb_model::clocks_per_bit(vif.speed);
    // Normal source SYNC is K J ... K K. Replacing the final K with J
    // yields 8 (LS/FS) or 32 (HS) alternating symbols, followed by SE0.
    // The overlong case exceeds the detector's documented alternating
    // maximum before the transition to SE0: 18 at LS/FS, 34 at HS.
    if(overlong) alternating_count=(vif.speed==HS)?34:18;
    else alternating_count=(vif.speed==HS)?32:8;
    for(int i=0;i<alternating_count;i++)
      bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
    bits.push_back(2'b00);
    if(vif.speed!=HS) bits.push_back(2'b00);
    before_rx=env.scb.rx_observed.size();
    marker_seen=0; observing=1;
    observe_begin();
    if(vif.speed==HS) begin @(negedge vif.clk); vif.hs_squelch=0; end
    fork
      begin
        drive_symbols(bits,2083.333333*cpb);
        if(vif.speed==HS) vif.hs_squelch=1;
        observe_end();
        observing=0;
      end
      begin
        while(observing) begin
          @(negedge vif.clk);
          if(vif.rx_valid===1'b1 || vif.rx_sop===1'b1 || vif.rx_eop===1'b1)
            marker_seen=1;
        end
      end
    join
    if(!env.sie.mon.saw_sync)
      `uvm_error("SYNC_REJECT_STATUS",$sformatf("speed=%0d overlong=%0b missing sync error",vif.speed,overlong))
    if(env.sie.mon.saw_active || env.sie.mon.fault_bytes.size()!=0 || marker_seen || vif.rx_active!==1'b0 || env.scb.rx_observed.size()!=before_rx)
      `uvm_error("SYNC_REJECT_GHOST",$sformatf("speed=%0d overlong=%0b active_seen=%b bytes=%0d marker=%b active=%b",vif.speed,overlong,env.sie.mon.saw_active,env.sie.mon.fault_bytes.size(),marker_seen,vif.rx_active))
    clean_recovery();
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("SYNC_REJECT_RECOVERY","Expected one clean packet after malformed SYNC")
    `uvm_info("SYNC_REJECT_RESULT",$sformatf("speed=%0d overlong=%0b alternating_symbols=%0d sync_error=%b marker=%b",vif.speed,overlong,alternating_count,env.sie.mon.saw_sync,marker_seen),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    run_bad_sync(0);
    if(vif.speed!==capability || vif.phy_speed!==capability)
      `uvm_fatal("SYNC_REJECT_SPEED","Capability or active speed changed")
    run_bad_sync(1);
    `uvm_info("SYNC_REJECT_SUMMARY",$sformatf("speed=%0d wrong-final and overlong cases completed",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
