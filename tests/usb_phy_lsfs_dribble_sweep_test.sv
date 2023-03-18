// PHY-10: LS/FS EOP dribble, up to six consecutive ones before EOP.
// Include after usb_fault_tests.sv inside usb_tb_pkg.
class usb_phy_lsfs_dribble_sweep_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_lsfs_dribble_sweep_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_dribble_case(bit last_data_one, int dribble_bits);
    usb_packet p;
    logic [1:0] symbols[$],last_state;
    int eop, before_rx, total_ones;
    p=packet(8'h00,3);
    // 80h sends seven zeros then a one (LSB first), so the final raw
    // data-bit run is exactly one. 00h ends with a zero and run length 0.
    p.data[2]=last_data_one ? 8'h80 : 8'h00;
    total_ones=int'(last_data_one)+dribble_bits;
    if(dribble_bits<0 || total_ones>6)
      `uvm_fatal("DRIBBLE_SETUP","Requested run is outside the intended 0..6-one cases")
    usb_model::encode(p,symbols);
    eop=symbols.size()-3;
    if(eop<1 || symbols[eop]!==2'b00 || symbols[eop+1]!==2'b00)
      `uvm_fatal("DRIBBLE_SETUP","Expected LS/FS EOP missing from source symbols")
    last_state=symbols[eop-1];
    // NRZI ones do not transition: insert identical line states before EOP.
    repeat(dribble_bits) symbols.insert(eop,last_state);
    before_rx=env.scb.rx_observed.size();
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    `uvm_info("DRIBBLE_CASE",$sformatf("speed=%0d last_data_one=%0b added_ones=%0d final_one_run=%0d",vif.speed,last_data_one,dribble_bits,total_ones),UVM_LOW)
    drive_symbols(symbols,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk);
    if(env.scb.rx_observed.size()!=before_rx+1 || vif.rx_active!==1'b0)
      `uvm_error("DRIBBLE_PACKET",$sformatf("last_one=%0b added=%0d observed=%0d active=%b",last_data_one,dribble_bits,env.scb.rx_observed.size()-before_rx,vif.rx_active))
    // The existing SIE monitor checks nominal RX errors and the scoreboard
    // compares all bytes and packet markers during its checking phase.
    `uvm_info("DRIBBLE_RESULT",$sformatf("speed=%0d last_data_one=%0b added_ones=%0d final_one_run=%0d packets_observed=%0d",vif.speed,last_data_one,dribble_bits,total_ones,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    int cases;
    phase.raise_objection(this);
    initialize(); capability=vif.speed; cases=0;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("DRIBBLE_SCOPE","Run with USB_SPEED=0 or 1; HS EOP is separate")
    for(int initial_ones=0;initial_ones<=1;initial_ones++) begin
      for(int added=0;added<=6-initial_ones;added++) begin
        if(vif.speed!==capability || vif.phy_speed!==capability)
          `uvm_fatal("DRIBBLE_SPEED","Capability or operating speed changed")
        run_dribble_case(bit'(initial_ones),added);
        cases++;
      end
    end
    `uvm_info("DRIBBLE_SUMMARY",$sformatf("speed=%0d cases=%0d",capability,cases),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
