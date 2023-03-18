// PHY-01/38: exact peer-symbol position x observed SIE phase at RX reset.
// Include after usb_fault_tests.sv in usb_tb_pkg. Positions refer to peer
// input symbols, not to an internal RX pipeline state.
class usb_phy_rx_exact_reset_phase_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_exact_reset_phase_test)

  covergroup reset_cg with function sample(int speed,int target_kind,int phase_index);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_target: coverpoint target_kind {bins sync={0}; bins data={1}; bins stuffed={2}; bins eop={3};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:7]};}
    speed_target_phase: cross cp_speed,cp_target,cp_phase;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    reset_cg=new();
  endfunction

  task run_case(int kind,int requested_phase,int capability);
    usb_packet p;
    logic [1:0] bits[$],idle,actual_line;
    int cpb,sync_len,eop_len,target,guard,current_phase,actual_phase;
    int before_tx,before_rx;
    longint signed last_enabled_cycle,phase_delta;
    bit monitor_done;
    cpb=usb_model::clocks_per_bit(vif.phy_speed);
    sync_len=(vif.phy_speed==HS)?32:8;
    eop_len=(vif.phy_speed==HS)?8:3;
    if(vif.phy_speed==HS) idle=2'b00;
    else idle=usb_model::symbol(vif.phy_speed,1);
    p=packet(kind==2 ? 8'hfc : 8'h00);
    p.speed=vif.phy_speed;
    usb_model::encode(p,bits);
    case(kind)
      0:target=1;                       // SYNC
      1:target=sync_len+3;              // data bit
      2:target=bits.size()-eop_len-1;   // trailing stuffed zero
      3:target=bits.size()-eop_len;     // first EOP symbol
      default:`uvm_fatal("RX_EXACT_SETUP","Invalid target")
    endcase
    if(target<0 || target>=bits.size() ||
       (kind==2 && (target!=sync_len+8 || bits[target]===bits[target-1])))
      `uvm_fatal("RX_EXACT_SETUP","Encoded target is not the expected symbol")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    last_enabled_cycle=-1; monitor_done=0; actual_phase=-1;
    fork
      begin : monitor_sie_enable
        while(!monitor_done) begin
          @(posedge vif.clk);
          // cycle_count is sampled before its NBA increment.
          if(vif.rst_n===1'b1 && vif.sie_clk_en===1'b1)
            last_enabled_cycle=longint'(vif.cycle_count);
        end
      end
      begin : drive_and_reset
        @(negedge vif.clk);
        guard=0; current_phase=-1;
        // The first source symbol will be driven on the NEXT negedge.
        // A symbol starts cpb cycles after its predecessor.
        while(guard<40) begin
          if(last_enabled_cycle>=0) begin
            phase_delta=longint'(vif.cycle_count)-last_enabled_cycle-1;
            if(phase_delta>=0 && phase_delta<8) begin
              current_phase=int'(phase_delta);
              if(((current_phase+1+target*cpb)%8)==requested_phase) break;
            end
          end
          @(negedge vif.clk); guard++;
        end
        if(guard>=40) `uvm_fatal("RX_EXACT_PHASE_SETUP","Could not align first symbol to requested reset phase")
        if(vif.phy_speed==HS) vif.hs_squelch=0;
        for(int i=0;i<target;i++) begin
          @(negedge vif.clk);
          {vif.analog_dp,vif.analog_dm}=bits[i];
          repeat(cpb-1) @(negedge vif.clk);
        end
        @(negedge vif.clk);
        {vif.analog_dp,vif.analog_dm}=bits[target];
        // Half a nanosecond is inside an HS symbol and before the next
        // rising PHY edge at the nominal clock period.
        #500ps;
        actual_line={vif.analog_dp,vif.analog_dm};
        phase_delta=longint'(vif.cycle_count)-last_enabled_cycle-1;
        if(phase_delta>=0 && phase_delta<8) actual_phase=int'(phase_delta);
        if(actual_phase!=requested_phase || actual_line!==bits[target])
          `uvm_error("RX_EXACT_OBSERVE",$sformatf("kind=%0d target=%0d requested_phase=%0d observed_phase=%0d expected_line=%b actual_line=%b",kind,target,requested_phase,actual_phase,bits[target],actual_line))
        vif.rst_n=0;
        `uvm_info("RX_EXACT_EDGE",$sformatf("speed=%0d kind=%0d source_symbol=%0d requested_phase=%0d observed_phase=%0d line=%b",capability,kind,target,requested_phase,actual_phase,actual_line),UVM_LOW)
        monitor_done=1;
      end
    join
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=idle; vif.hs_squelch=1;
    repeat(20) @(negedge vif.clk);
    if(vif.rx_valid!==1'b0 || vif.rx_active!==1'b0 || vif.rx_error!==1'b0 ||
       vif.rx_sop!==1'b0 || vif.rx_eop!==1'b0 || vif.tx_valid!==1'b0)
      `uvm_error("RX_EXACT_RESET",$sformatf("valid=%b active=%b error=%b sop=%b eop=%b tx=%b",vif.rx_valid,vif.rx_active,vif.rx_error,vif.rx_sop,vif.rx_eop,vif.tx_valid))
    // Reinitialization retains capability and performs HS chirp if required.
    configure_speed(capability);
    before_tx=env.scb.tx_observed.size(); before_rx=env.scb.rx_observed.size();
    send_tx(packet(8'h69,3)); send_rx(packet(8'h5a,3));
    if(env.scb.tx_observed.size()!=before_tx+1 || env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("RX_EXACT_RECOVERY",$sformatf("TX=%0d RX=%0d",env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx))
    if(actual_phase==requested_phase && actual_line===bits[target])
      reset_cg.sample(capability,kind,actual_phase);
    `uvm_info("RX_EXACT_RESULT",$sformatf("speed=%0d kind=%0d requested_phase=%0d observed_phase=%0d TX=%0d RX=%0d",capability,kind,requested_phase,actual_phase,env.scb.tx_observed.size()-before_tx,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int capability;
    phase.raise_objection(this);
    initialize(); capability=int'(vif.speed);
    for(int kind=0;kind<4;kind++)
      for(int phase_index=0;phase_index<8;phase_index++) begin
        if(vif.speed!==speed_t'(capability) || vif.phy_speed!==speed_t'(capability))
          `uvm_fatal("RX_EXACT_SPEED","Capability or operating speed changed")
        run_case(kind,phase_index,capability);
      end
    `uvm_info("RX_EXACT_SUMMARY",$sformatf("capability=%0d target_kinds=4 phases=8 cases=32",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
