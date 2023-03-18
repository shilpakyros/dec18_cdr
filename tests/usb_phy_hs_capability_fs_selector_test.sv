// PHY-50: HS-capable device operating at FS before HS negotiation.
// Include after usb_tests.sv inside usb_tb_pkg.
// This is in-contract stimulus: test_mode_active remains low throughout.
class usb_phy_hs_capability_fs_selector_test extends usb_base_test;
  `uvm_component_utils(usb_phy_hs_capability_fs_selector_test)
  function new(string name, uvm_component parent);
    super.new(name,parent);
  endfunction

  task setup_fs_capable(byte unsigned selector);
    @(negedge vif.clk);
    vif.rst_n=0; vif.sie_gate=1; vif.speed=HS;
    vif.connect_en=0; vif.hs_squelch=1; vif.wakeup_req=0;
    vif.test_mode_active=0; vif.test_sel=selector;
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0; vif.sie_data=0; vif.sof=0;
    {vif.analog_dp,vif.analog_dm}=usb_model::symbol(FS,1);
    repeat(20) @(negedge vif.clk);
    vif.rst_n=1;
    repeat(20) @(negedge vif.clk);
    vif.connect_en=1;
    // Keep FS J on the inputs; do not issue a host reset/chirp sequence.
    repeat(200) @(negedge vif.clk);
    if(vif.speed!==HS || vif.phy_speed!==FS || vif.pu_en!==1'b1 || vif.hs_term_en!==1'b0)
      `uvm_fatal("HS_CAP_FS_SETUP",$sformatf("capability=%0d active=%0d pu=%b term=%b",vif.speed,vif.phy_speed,vif.pu_en,vif.hs_term_en))
    vif.diag_mode=0; env.sie.mon.fault_mode=0;
  endtask

  task run_selector(byte unsigned selector);
    usb_packet p;
    int before_tx,before_rx,guard;
    bit unexpected_tx;
    setup_fs_capable(selector);
    before_tx=env.scb.tx_observed.size();
    before_rx=env.scb.rx_observed.size();
    // packet() normally copies capability into p.speed: the peer and TX
    // scoreboard must use the actual FS operating speed for this scenario.
    p=packet(8'h69,3); p.speed=FS; send_tx(p);
    p=packet(8'h5a,3); p.speed=FS; send_rx(p);
    if(env.scb.tx_observed.size()!=before_tx+1 || env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("HS_CAP_FS_TRAFFIC",$sformatf("selector=%02x TX=%0d RX=%0d",selector,env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx))
    guard=0; unexpected_tx=0;
    while(vif.bus_idle!==1'b1 && guard<480*5200) begin
      @(negedge vif.clk); guard++;
      if(vif.tx_valid!==1'b0) unexpected_tx=1;
      if(vif.test_mode_active!==1'b0 || vif.test_sel!==selector || vif.speed!==HS || vif.phy_speed!==FS)
        `uvm_error("HS_CAP_FS_STABLE",$sformatf("selector=%02x active=%b current_sel=%02x capability=%0d speed=%0d",selector,vif.test_mode_active,vif.test_sel,vif.speed,vif.phy_speed))
    end
    if(vif.bus_idle!==1'b1 || vif.suspended!==1'b1 || unexpected_tx)
      `uvm_error("HS_CAP_FS_IDLE",$sformatf("selector=%02x bus_idle=%b suspended=%b unexpected_tx=%b clocks=%0d",selector,vif.bus_idle,vif.suspended,unexpected_tx,guard))
    `uvm_info("HS_CAP_FS_RESULT",$sformatf("selector=%02x active=0 speed=%0d TX=%0d RX=%0d suspended=%b bus_idle=%b idle_wait_clocks=%0d",selector,vif.phy_speed,env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx,vif.suspended,vif.bus_idle,guard),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    for(int selector=1;selector<=4;selector++) run_selector(byte'(selector));
    `uvm_info("HS_CAP_FS_SUMMARY","Completed selectors 01-04 with inactive test mode in HS-capable initial FS",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
