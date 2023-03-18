// PHY-19: short SIE stalls during observed active RX, at each PHY-clock phase.
// Include after usb_fault_tests.sv inside usb_tb_pkg. The existing elastic
// buffer reference checker and RX scoreboard remain enabled.
class usb_phy_eb_active_stall_phase_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_eb_active_stall_phase_test)
  function new(string name, uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_one(int target_phase, int packet_index);
    usb_packet p;
    int before_rx, guard, stalled_clocks, level_start, peak_level;
    bit packet_done, stall_done, overflow_seen;
    before_rx=env.scb.rx_observed.size();
    // 16 raw data bytes keep the RX frame active through the short stall.
    // They are PHY stress bytes, not a claim of a legal LS protocol packet.
    p=packet(byte'(packet_index),16,1);
    packet_done=0; stall_done=0; overflow_seen=0;
    stalled_clocks=0; level_start=0; peak_level=0;
    fork
      begin
        send_rx(p);
        packet_done=1;
      end
      begin
        guard=0;
        while(vif.rx_active!==1'b1 && !packet_done && guard<1000000) begin
          @(negedge vif.clk); guard++;
        end
        if(vif.rx_active!==1'b1)
          `uvm_fatal("PHY19_STALL_ACTIVE", "RX did not become active before packet completion/timeout")
        while((vif.cycle_count%8)!=target_phase && vif.rx_active===1'b1 && guard<1000000) begin
          @(negedge vif.clk); guard++;
        end
        if(vif.rx_active!==1'b1 || guard>=1000000)
          `uvm_fatal("PHY19_STALL_PHASE", "RX ended or timed out before the selected stall phase")
        level_start=int'(vif.phy01_eb_level);
        peak_level=level_start;
        vif.sie_gate=0;
        repeat(8) begin
          @(negedge vif.clk);
          stalled_clocks++;
          if(vif.rx_eb_overflow!==1'b0) overflow_seen=1;
          if(int'(vif.phy01_eb_level)>peak_level) peak_level=int'(vif.phy01_eb_level);
        end
        vif.sie_gate=1;
        stall_done=1;
      end
    join
    if(!stall_done || stalled_clocks!=8)
      `uvm_error("PHY19_STALL_DURATION",$sformatf("done=%0b clocks=%0d",stall_done,stalled_clocks))
    if(overflow_seen || vif.rx_eb_overflow!==1'b0)
      `uvm_error("PHY19_STALL_OVERFLOW",$sformatf("Unexpected overflow: during=%b after=%b",overflow_seen,vif.rx_eb_overflow))
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("PHY19_STALL_PACKET",$sformatf("Expected one packet; observed=%0d",env.scb.rx_observed.size()-before_rx))
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0)
      `uvm_error("PHY19_STALL_DRAIN",$sformatf("RX did not drain: active=%b valid=%b",vif.rx_active,vif.rx_valid))
    `uvm_info("PHY19_STALL_RESULT",$sformatf("speed=%0d phase=%0d clocks=%0d level_start=%0d peak_level=%0d observed_packets=%0d",vif.speed,target_phase,stalled_clocks,level_start,peak_level,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    int order[$], idx, temp;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    for(int i=0;i<8;i++) order.push_back(i);
    for(int i=7;i>0;i--) begin
      idx=$urandom_range(i,0); temp=order[i]; order[i]=order[idx]; order[idx]=temp;
    end
    foreach(order[i]) begin
      if(vif.speed!==capability || vif.phy_speed!==capability)
        `uvm_fatal("PHY19_STALL_SPEED", "Capability or active speed changed")
      run_one(order[i],i);
    end
    `uvm_info("PHY19_STALL_SUMMARY",$sformatf("capability=%0d phases=8 stall_clocks=8",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
