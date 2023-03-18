// PHY-09: digital LS/FS receive EOP widths at minimum and nominal values.
// Include after usb_fault_tests.sv in usb_tb_pkg. These digital stimulus
// checks do not prove analog/electrical EOP compliance.
class usb_phy_lsfs_eop_min_width_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_lsfs_eop_min_width_test)
  // Coverage records packet observation; the scoreboard checks bytes later.
  covergroup eop_width_cg with function sample(int speed,int width_case,
                                                int phase_index,int observed);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1};}
    cp_width: coverpoint width_case {bins minimum={0}; bins nominal_two_bits={1};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:3]};}
    cp_observed: coverpoint observed {bins one_packet={1};}
    speed_width_phase: cross cp_speed,cp_width,cp_phase,cp_observed;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    eop_width_cg=new();
  endfunction

  task run_eop_case(int width_case,int phase_index);
    usb_packet p;
    logic [1:0] bits[$],j_state;
    int cpb,before_rx;
    real bit_period_ps,se0_ps,phase_ps;
    cpb=usb_model::clocks_per_bit(vif.speed);
    bit_period_ps=2083.333333*cpb;
    phase_ps=phase_index*500.0;
    // Plan minimums: 82 ns FS and 670 ns LS. The second case is two
    // nominal USB bit periods. Pulse durations are applied at peer pins.
    if(width_case==0) se0_ps=(vif.speed==FS)?82000.0:670000.0;
    else se0_ps=2.0*bit_period_ps;
    j_state=usb_model::symbol(vif.speed,1);
    p=packet(8'h00,4);
    p.data[0]=8'h3c; p.data[1]=8'h55; p.data[2]=8'ha5; p.data[3]=8'h3c;
    usb_model::encode(p,bits);
    if(bits.size()<3 || bits[bits.size()-3]!==2'b00 || bits[bits.size()-2]!==2'b00 || bits[bits.size()-1]!==j_state)
      `uvm_fatal("EOP_WIDTH_SETUP","Source does not end with LS/FS SE0, SE0, J")
    repeat(3) void'(bits.pop_back());
    before_rx=env.scb.rx_observed.size();
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    `uvm_info("EOP_WIDTH_CASE",$sformatf("speed=%0d width_case=%0d phase_ps=%0.1f SE0_ps=%0.1f",vif.speed,width_case,phase_ps,se0_ps),UVM_LOW)
    @(negedge vif.clk); #(phase_ps * 1ps);
    foreach(bits[i]) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      #(bit_period_ps * 1ps);
    end
    {vif.analog_dp,vif.analog_dm}=2'b00;
    #(se0_ps * 1ps);
    {vif.analog_dp,vif.analog_dm}=j_state;
    // Leave the peer at J through EOP completion, drain and recovery.
    repeat(4000) @(negedge vif.clk);
    if(env.scb.rx_observed.size()!=before_rx+1 || vif.rx_active!==1'b0)
      `uvm_error("EOP_WIDTH_PACKET",$sformatf("speed=%0d width_case=%0d phase=%0d observed=%0d active=%b",vif.speed,width_case,phase_index,env.scb.rx_observed.size()-before_rx,vif.rx_active))
    eop_width_cg.sample(int'(vif.speed),width_case,phase_index,
                        int'(env.scb.rx_observed.size()==before_rx+1 &&
                             vif.rx_active===1'b0));
    `uvm_info("EOP_WIDTH_RESULT",$sformatf("speed=%0d width_case=%0d phase_ps=%0.1f SE0_ps=%0.1f observed_packets=%0d",vif.speed,width_case,phase_ps,se0_ps,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("EOP_WIDTH_SCOPE","Run with USB_SPEED=0 or 1; HS EOP is separate")
    for(int width_case=0;width_case<2;width_case++)
      for(int phase_index=0;phase_index<4;phase_index++) begin
        if(vif.speed!==capability || vif.phy_speed!==capability)
          `uvm_fatal("EOP_WIDTH_SPEED","Capability or active speed changed")
        run_eop_case(width_case,phase_index);
      end
    `uvm_info("EOP_WIDTH_SUMMARY",$sformatf("speed=%0d widths=2 phases=4 cases=8",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
