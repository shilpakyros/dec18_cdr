// PHY-20 supplement: fixed capability and guaranteed mixed operations.
// Include after usb_fault_tests.sv inside usb_tb_pkg.
class usb_phy_mixed_fixed_matrix_test extends usb_phy_mixed_path_random_regression_test;
  `uvm_component_utils(usb_phy_mixed_fixed_matrix_test)

  covergroup mixed_cg with function sample(int speed, int operation);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_operation: coverpoint operation {
      bins tx={0}; bins rx={1}; bins rx_fault={2};
      bins tx_reset={3}; bins rx_reset={4};
    }
    speed_operation: cross cp_speed,cp_operation;
  endgroup

  // Packet counts here measure observed recovery attempts. The existing
  // scoreboard performs byte/line comparisons later in the UVM phases.
  covergroup recovery_cg with function sample(int speed, int disturbance,
                                               int tx_observed, int rx_observed);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_disturbance: coverpoint disturbance {bins rx_fault={2}; bins tx_reset={3}; bins rx_reset={4};}
    cp_tx: coverpoint tx_observed {bins observed={1};}
    cp_rx: coverpoint rx_observed {bins observed={1};}
    speed_disturbance_recovery: cross cp_speed,cp_disturbance,cp_tx,cp_rx;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name,parent);
    mixed_cg=new(); recovery_cg=new();
  endfunction

  task check_bidirectional_recovery();
    int before_tx, before_rx;
    usb_packet p;
    before_tx=env.scb.tx_observed.size();
    before_rx=env.scb.rx_observed.size();
    p=packet(8'h69,3); send_tx(p);
    p=packet(8'h5a,3); send_rx(p);
    if(env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("PHY20_MIXED_TX_RECOVERY", "Expected one additional TX recovery frame")
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("PHY20_MIXED_RX_RECOVERY", "Expected one additional RX recovery packet")
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p;
    speed_t capability;
    int n, operations[$], idx, tmp, op, length, pattern, hits[5];
    int tx_before, rx_before;
    phase.raise_objection(this);
    initialize();
    capability=vif.speed;
    n=30;
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<5) `uvm_fatal("PHY20_MIXED_COUNT", "PACKETS must be at least 5 for the operation matrix")
    foreach(hits[i]) hits[i]=0;
    // Guarantee one of each operation; randomize their order. Remaining
    // operations are independent random selections from the same set.
    for(int i=0;i<5;i++) operations.push_back(i);
    for(int i=4;i>0;i--) begin
      idx=$urandom_range(i,0); tmp=operations[i]; operations[i]=operations[idx]; operations[idx]=tmp;
    end
    for(int i=5;i<n;i++) operations.push_back($urandom_range(4,0));
    foreach(operations[i]) begin
      if(vif.speed !== capability || vif.phy_speed !== capability)
        `uvm_fatal("PHY20_MIXED_SPEED", $sformatf("Expected speed=%0d capability=%0d active=%0d",capability,vif.speed,vif.phy_speed))
      op=operations[i];
      length=(capability==LS)?$urandom_range(8,1):$urandom_range(32,1);
      pattern=$urandom_range(4,0);
      `uvm_info("PHY20_MIXED_CASE",$sformatf("case=%0d speed=%0d operation=%0d payload=%0d pattern=%0d",i,capability,op,length,pattern),UVM_LOW)
      tx_before=env.scb.tx_observed.size();
      rx_before=env.scb.rx_observed.size();
      case(op)
        0: begin
          p=usb_packet_builder::data0(capability,length,pattern);
          p.gap_clks=(capability==HS)?0:(($urandom_range(1,0)==0)?0:16);
          send_tx(p);
        end
        1: begin p=usb_packet_builder::data0(capability,length,pattern); send_rx(p); end
        2: begin inject_rx_fault(); check_bidirectional_recovery(); end
        3: begin reset_tx_inflight(); check_bidirectional_recovery(); end
        4: begin reset_rx_inflight(); check_bidirectional_recovery(); end
      endcase
      if(vif.speed !== capability || vif.phy_speed !== capability)
        `uvm_error("PHY20_MIXED_RESTORE", "Capability or active speed was not restored after operation")
      if(op>=2) begin
        recovery_cg.sample(int'(capability),op,
                           int'(env.scb.tx_observed.size()>tx_before),
                           int'(env.scb.rx_observed.size()>rx_before));
        `uvm_info("PHY20_MIXED_RECOVERY_COVER",$sformatf("speed=%0d disturbance=%0d observed_TX=%0d observed_RX=%0d",capability,op,env.scb.tx_observed.size()-tx_before,env.scb.rx_observed.size()-rx_before),UVM_LOW)
      end
      hits[op]++;
      mixed_cg.sample(int'(capability),op);
    end
    foreach(hits[i]) begin
      `uvm_info("PHY20_MIXED_HITS",$sformatf("speed=%0d operation=%0d count=%0d",capability,i,hits[i]),UVM_LOW)
      if(hits[i]==0) `uvm_error("PHY20_MIXED_MISSING",$sformatf("Operation %0d not attempted",i))
    end
    `uvm_info("PHY20_MIXED_SUMMARY",$sformatf("capability=%0d operations=%0d",capability,n),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
