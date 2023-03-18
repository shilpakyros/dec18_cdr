// PHY-17/41: variable SYNC-like tails after an LS/FS stuffing fault.
// Include after usb_fault_tests.sv in usb_tb_pkg. HS stuff-run termination
// is an EOP and intentionally has a separate test and expectations.
class usb_phy_lsfs_stuff_drain_tail_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_lsfs_stuff_drain_tail_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_case(int position,int tail_symbols);
    usb_packet p;
    logic [1:0] bits[$],prev,cur,j_state,k_state,tail_state;
    int cpb,ones,candidates[$],target,guard,before_rx;
    bit value;
    cpb=usb_model::clocks_per_bit(vif.speed);
    j_state=usb_model::symbol(vif.speed,1);
    k_state=usb_model::symbol(vif.speed,0);
    p=packet(8'hff,16);
    usb_model::encode(p,bits);
    // Locate nominal stuffed-zero symbols using the encoded source stream.
    // Start with the final SYNC one, and exclude LS/FS SE0, SE0, J.
    prev=bits[7]; ones=1;
    for(int i=8;i<bits.size()-3;i++) begin
      cur=bits[i]; value=(cur==prev);
      if(ones==6) begin
        if(value!=0) `uvm_fatal("STUFF_TAIL_SETUP","Nominal stuffing symbol is not a transition")
        candidates.push_back(i); ones=0;
      end else if(value) ones++;
      else ones=0;
      prev=cur;
    end
    if(candidates.size()<3)
      `uvm_fatal("STUFF_TAIL_SETUP","Insufficient stuffing positions")
    case(position)
      0:target=candidates[0];
      1:target=candidates[candidates.size()/2];
      2:target=candidates[candidates.size()-1];
      default:`uvm_fatal("STUFF_TAIL_SETUP","Invalid fault position")
    endcase
    `uvm_info("STUFF_TAIL_CASE",$sformatf("speed=%0d position=%0d stuff_symbol=%0d tail_symbols=%0d",vif.speed,position,target,tail_symbols),UVM_LOW)
    observe_begin();
    for(int i=0;i<target;i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    // Replace the mandatory stuffed transition with no transition and hold
    // the line until the RX controller has entered its stuffing-fault drain.
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=bits[target-1];
    guard=0;
    while(vif.ctrl_drain!==1'b1 && guard<cpb*8+100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.ctrl_drain!==1'b1)
      `uvm_fatal("STUFF_TAIL_ENTRY","Missing-stuff run did not enter RX drain")
    if(vif.ctrl_sync_search_en!==1'b0)
      `uvm_error("STUFF_TAIL_SEARCH","SYNC search was enabled at drain entry")
    // No sustained J run: alternating K/J plus a final K prevents the
    // documented idle-J condition from releasing drain during the tail.
    for(int i=0;i<tail_symbols;i++) begin
      tail_state=((i%2)==0 || i==tail_symbols-1)?k_state:j_state;
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=tail_state;
      repeat(cpb-1) begin
        @(negedge vif.clk);
        if(vif.ctrl_drain!==1'b1 || vif.ctrl_sync_search_en!==1'b0)
          `uvm_error("STUFF_TAIL_DRAIN",$sformatf("tail_symbol=%0d drain=%b search=%b",i,vif.ctrl_drain,vif.ctrl_sync_search_en))
      end
    end
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    guard=0;
    while(vif.ctrl_drain!==1'b0 && guard<cpb*32+100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.ctrl_drain!==1'b0)
      `uvm_fatal("STUFF_TAIL_REARM","Drain did not clear after J idle")
    observe_end();
    if(!env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("STUFF_TAIL_STATUS","Expected stuffing or aggregate error")
    if(env.sie.mon.fault_active_rises!=1 || vif.rx_active!==1'b0)
      `uvm_error("STUFF_TAIL_GHOST",$sformatf("active_intervals=%0d active=%b",env.sie.mon.fault_active_rises,vif.rx_active))
    before_rx=env.scb.rx_observed.size();
    clean_recovery();
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("STUFF_TAIL_RECOVERY","Expected one clean recovery packet")
    `uvm_info("STUFF_TAIL_RESULT",$sformatf("speed=%0d position=%0d tail_symbols=%0d J_rearm_clocks=%0d recovery_packets=%0d",vif.speed,position,tail_symbols,guard,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    int cases[$],idx,tmp,item;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("STUFF_TAIL_SCOPE","Run USB_SPEED=0 or 1; HS has EOP semantics")
    for(int pos=0;pos<3;pos++) for(int len=0;len<4;len++) cases.push_back(pos*4+len);
    for(int i=cases.size()-1;i>0;i--) begin
      idx=$urandom_range(i,0); tmp=cases[i]; cases[i]=cases[idx]; cases[idx]=tmp;
    end
    foreach(cases[i]) begin
      if(vif.speed!==capability || vif.phy_speed!==capability)
        `uvm_fatal("STUFF_TAIL_SPEED","Capability or operating speed changed")
      item=cases[i]; run_case(item/4,8*(1+(item%4)));
    end
    `uvm_info("STUFF_TAIL_SUMMARY",$sformatf("speed=%0d positions=3 tail_lengths=4 cases=%0d",capability,cases.size()),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
