// PHY-42 supplement: sample mixed-traffic stimulus and observed EB occupancy.
// Include after usb_fault_tests.sv in usb_tb_pkg. Coverage records completed
// attempts; packet pass/fail is determined by the existing scoreboard.
class usb_phy_mixed_traffic_coverage_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_mixed_traffic_coverage_test)

  covergroup tx_cg with function sample(int speed, int pattern, int length, int present_phase);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_pattern: coverpoint pattern {bins zero={0}; bins ones={1}; bins heavy={2}; bins alternating={3}; bins random_data={4};}
    cp_length: coverpoint length {bins one={1}; bins short_packet={[2:8]}; bins medium_packet={[9:32]};}
    cp_phase: coverpoint present_phase {bins phase_bins[]={[0:7]};}
    speed_phase: cross cp_speed,cp_phase;
    pattern_length: cross cp_pattern,cp_length;
  endgroup

  covergroup rx_cg with function sample(int speed, int pattern, int length, int peak_level);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_pattern: coverpoint pattern {bins zero={0}; bins ones={1}; bins heavy={2}; bins alternating={3}; bins random_data={4};}
    cp_length: coverpoint length {bins one={1}; bins short_packet={[2:8]}; bins medium_packet={[9:32]};}
    cp_peak: coverpoint peak_level {bins empty={0}; bins one={1}; bins low={[2:4]}; bins higher={[5:$]};}
    speed_peak: cross cp_speed,cp_peak;
    pattern_length: cross cp_pattern,cp_length;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    tx_cg=new(); rx_cg=new();
  endfunction

  task run_tx_case(int pattern,int length,int requested_phase);
    usb_packet p;
    int before_req, actual_phase;
    p=usb_packet_builder::data0(vif.speed,length,pattern);
    p.gap_clks=(vif.speed==HS)?0:(($urandom_range(1,0)==0)?0:16);
    while((vif.cycle_count%8)!=((requested_phase+7)%8)) @(negedge vif.clk);
    before_req=env.scb.tx_requested.size();
    send_tx(p);
    if(env.scb.tx_requested.size()!=before_req+1)
      `uvm_error("MIXED_COV_TX_REQUEST","Expected one TX request")
    else begin
      actual_phase=int'(env.scb.tx_requested[before_req].present_cycle%8);
      if(actual_phase!=requested_phase)
        `uvm_error("MIXED_COV_TX_PHASE",$sformatf("requested=%0d observed=%0d",requested_phase,actual_phase))
      tx_cg.sample(int'(vif.speed),pattern,length,actual_phase);
      `uvm_info("MIXED_COV_TX",$sformatf("speed=%0d payload_pattern=%0d payload_bytes=%0d present_phase=%0d",vif.speed,pattern,length,actual_phase),UVM_LOW)
    end
  endtask

  task run_rx_case(int pattern,int length);
    usb_packet p;
    int before_rx, peak_level;
    bit done, level_unknown;
    p=usb_packet_builder::data0(vif.speed,length,pattern);
    before_rx=env.scb.rx_observed.size();
    done=0; peak_level=0; level_unknown=0;
    fork
      begin send_rx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if($isunknown(vif.phy01_eb_level)) level_unknown=1;
          else if(int'(vif.phy01_eb_level)>peak_level) peak_level=int'(vif.phy01_eb_level);
        end
      end
    join
    if(level_unknown) `uvm_error("MIXED_COV_LEVEL_X","EB level was unknown during RX")
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("MIXED_COV_RX_PACKET",$sformatf("Expected one RX packet; observed=%0d",env.scb.rx_observed.size()-before_rx))
    rx_cg.sample(int'(vif.speed),pattern,length,peak_level);
    `uvm_info("MIXED_COV_RX",$sformatf("speed=%0d payload_pattern=%0d payload_bytes=%0d peak_EB_level=%0d",vif.speed,pattern,length,peak_level),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    int n,length,pattern,tx_count,rx_count;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    n=24;
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<2) `uvm_fatal("MIXED_COV_COUNT","PACKETS must be >=2")
    tx_count=0; rx_count=0;
    for(int i=0;i<n;i++) begin
      if(vif.speed!==capability || vif.phy_speed!==capability)
        `uvm_fatal("MIXED_COV_SPEED","Capability or active speed changed")
      length=(capability==LS)?$urandom_range(8,1):$urandom_range(32,1);
      pattern=$urandom_range(4,0);
      // Alternate directions to ensure both paths are exercised.
      if((i%2)==0) begin run_tx_case(pattern,length,$urandom_range(7,0)); tx_count++; end
      else begin run_rx_case(pattern,length); rx_count++; end
    end
    `uvm_info("MIXED_COV_SUMMARY",$sformatf("capability=%0d TX=%0d RX=%0d",capability,tx_count,rx_count),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
