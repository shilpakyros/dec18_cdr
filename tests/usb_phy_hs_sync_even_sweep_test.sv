// PHY-08: supported even HS SYNC truncation positions from 0 through 20.
// Include after usb_fault_tests.sv in usb_tb_pkg. This is a positive RX
// test; scoreboard and nominal RX status checks stay enabled.
class usb_phy_hs_sync_even_sweep_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_hs_sync_even_sweep_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_sync_case(int drop);
    usb_packet p;
    logic [1:0] bits[$];
    int before_rx;
    if(drop<0 || drop>20 || (drop%2)!=0)
      `uvm_fatal("HS_SYNC_SWEEP_SETUP","drop must be even and between 0 and 20")
    p=packet(8'h00,3);
    p.data[0]=8'h3c; p.data[1]=8'h55; p.data[2]=8'ha5;
    usb_model::encode(p,bits);
    repeat(drop) void'(bits.pop_front());
    if(bits[0]!==usb_model::symbol(HS,0))
      `uvm_fatal("HS_SYNC_SWEEP_SETUP","Truncated SYNC does not begin with K")
    before_rx=env.scb.rx_observed.size();
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    `uvm_info("HS_SYNC_SWEEP_CASE",$sformatf("drop=%0d remaining_sync=%0d symbols=%0d",drop,32-drop,bits.size()),UVM_LOW)
    @(negedge vif.clk); vif.hs_squelch=0;
    drive_symbols(bits,2083.333333);
    vif.hs_squelch=1;
    repeat(4000) @(negedge vif.clk);
    if(env.scb.rx_observed.size()!=before_rx+1 || vif.rx_active!==1'b0)
      `uvm_error("HS_SYNC_SWEEP_PACKET",$sformatf("drop=%0d observed=%0d active=%b",drop,env.scb.rx_observed.size()-before_rx,vif.rx_active))
    `uvm_info("HS_SYNC_SWEEP_RESULT",$sformatf("drop=%0d remaining_sync=%0d packets=%0d",drop,32-drop,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.speed!==HS || vif.phy_speed!==HS)
      `uvm_fatal("HS_SYNC_SWEEP_SPEED","Run with USB_SPEED=2 and a successful HS chirp")
    for(int drop=0;drop<=20;drop+=2) begin
      if(vif.speed!==HS || vif.phy_speed!==HS)
        `uvm_fatal("HS_SYNC_SWEEP_SPEED","HS capability or active speed changed")
      run_sync_case(drop);
    end
    `uvm_info("HS_SYNC_SWEEP_SUMMARY","Completed 11 even truncations, preserving K start and 12..32 SYNC symbols",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
