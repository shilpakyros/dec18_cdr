// PHY-01/38: assert hardware reset at selected actual peer EOP symbols.
// Include after usb_fault_tests.sv within usb_tb_pkg. Interrupted traffic is
// diagnostic; post-reset TX and RX packets use the normal scoreboard.
class usb_phy_rx_reset_eop_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_reset_eop_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task reset_at_eop(int eop_index);
    usb_packet p;
    logic [1:0] symbols[$], idle;
    int cpb, eop_len, eop_start, before_tx, before_rx, capability;
    capability=int'(vif.speed);
    cpb=usb_model::clocks_per_bit(vif.speed);
    eop_len=(vif.speed==HS)?8:3;
    if(vif.speed==HS) idle=2'b00;
    else idle=usb_model::symbol(vif.speed,1);
    p=packet(8'h55,8);
    usb_model::encode(p,symbols);
    eop_start=symbols.size()-eop_len;
    if(eop_index<0 || eop_index>=eop_len || eop_start<1)
      `uvm_fatal("RX_EOP_RESET_SETUP","Invalid EOP index or encoded source")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    if(vif.speed==HS) vif.hs_squelch=0;
    // Drive every source symbol before the selected EOP symbol, one per
    // bit period. The reset edge is explicitly placed within that symbol.
    for(int i=0;i<eop_start+eop_index;i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=symbols[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=symbols[eop_start+eop_index];
    #500ps;
    if({vif.analog_dp,vif.analog_dm}!==symbols[eop_start+eop_index])
      `uvm_fatal("RX_EOP_RESET_STIMULUS","Selected EOP symbol changed before reset")
    vif.rst_n=0;
    `uvm_info("RX_EOP_RESET_EDGE",$sformatf("capability=%0d EOP_index=%0d EOP_length=%0d line=%b",capability,eop_index,eop_len,{vif.analog_dp,vif.analog_dm}),UVM_LOW)
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=idle; vif.hs_squelch=1;
    repeat(20) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0 || vif.rx_valid!==1'b0 ||
       vif.rx_error!==1'b0 || vif.rx_sop!==1'b0 || vif.rx_eop!==1'b0 ||
       vif.rx_stuff_err!==1'b0 || vif.rx_align_err!==1'b0 || vif.rx_line_err!==1'b0)
      `uvm_error("RX_EOP_RESET_VALUES",$sformatf("TX=%b active=%b valid=%b error=%b SOP=%b EOP=%b stuff=%b align=%b line=%b",vif.tx_valid,vif.rx_active,vif.rx_valid,vif.rx_error,vif.rx_sop,vif.rx_eop,vif.rx_stuff_err,vif.rx_align_err,vif.rx_line_err))
    // This reinitializes the same capability and negotiates HS when needed.
    configure_speed(capability);
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0 || vif.rx_error!==1'b0)
      `uvm_error("RX_EOP_RESET_STALE","RX activity or error remained after reset")
    before_tx=env.scb.tx_observed.size(); before_rx=env.scb.rx_observed.size();
    send_tx(packet(8'h69,3));
    send_rx(packet(8'h5a,3));
    if(env.scb.tx_observed.size()!=before_tx+1 || env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("RX_EOP_RESET_RECOVERY",$sformatf("TX frames=%0d RX packets=%0d",env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx))
    `uvm_info("RX_EOP_RESET_RESULT",$sformatf("capability=%0d EOP_index=%0d recovery_TX=%0d recovery_RX=%0d",capability,eop_index,env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    reset_at_eop(0);
    if(capability==HS) begin reset_at_eop(3); reset_at_eop(7); end
    else begin reset_at_eop(1); reset_at_eop(2); end
    `uvm_info("RX_EOP_RESET_SUMMARY",$sformatf("capability=%0d selected_EOP_symbols=3",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
