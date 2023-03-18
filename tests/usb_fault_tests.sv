// Focused negative-stimulus extensions. Expected-error observation is separated
// from the normal scoreboard; every fault is followed by a checked clean packet.
class usb_fault_base extends usb_base_test;
  `uvm_component_utils(usb_fault_base)
  covergroup fault_cg with function sample(int speed,int kind,int position);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_kind: coverpoint kind {bins sync_fault={0}; bins se1={1}; bins stuff={2}; bins partial={3}; bins overflow={4};}
    cp_position: coverpoint position {bins early={0}; bins middle={1}; bins late={2};}
    fault_cross: cross cp_speed,cp_kind,cp_position;
  endgroup
  covergroup timing_cg with function sample(int speed,int phase_index,int ppm_bucket);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:7]};}
    cp_ppm: coverpoint ppm_bucket {bins negative={-1}; bins zero={0}; bins positive={1};}
    timing_cross: cross cp_speed,cp_phase,cp_ppm;
  endgroup
  function new(string n,uvm_component p); super.new(n,p); fault_cg=new(); timing_cg=new(); endfunction

  task drive_symbols(input logic [1:0] bits[$], input real period_ps, input real jitter_ps=0.0, input real phase_ps=0.0);
    logic [1:0] idle; real dt;
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    @(negedge vif.clk); #(phase_ps * 1ps);
    foreach(bits[i]) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      dt=period_ps + ((i%2==0)?jitter_ps:-jitter_ps);
      if(dt<=0.0) `uvm_fatal("TIMING","nonpositive stimulus bit period")
      #(dt * 1ps);
    end
    {vif.analog_dp,vif.analog_dm}=idle;
  endtask

  task observe_begin();
    env.sie.mon.clear_fault_observation(); env.sie.mon.fault_mode=1;
  endtask
  task observe_end();
    // Give synchronization, elastic buffering and status outputs time to settle.
    repeat(4000) @(negedge vif.clk);
    env.sie.mon.fault_mode=0;
  endtask
  task clean_recovery();
    send_rx(packet(8'h5a,3));
  endtask
  task timed_packet(usb_packet p,real ppm=0.0,real jitter_ps=0.0,real phase_ps=0.0);
    logic [1:0] b[$]; real period_ps;
    period_ps=2083.333333*usb_model::clocks_per_bit(p.speed)*(1.0+ppm/1000000.0);
    usb_model::encode(p,b); env.scb.expected_rx++; env.scb.write_peer_rx(p);
    timing_cg.sample(int'(p.speed),int'(phase_ps/250.0), (ppm<0)?-1:((ppm>0)?1:0));
    drive_symbols(b,period_ps,jitter_ps,phase_ps);
    repeat(4000) @(negedge vif.clk);
  endtask
endclass

class usb_phy_rx_sync_guard_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_sync_guard_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task send_modified_sync(int amount);
    usb_packet p; logic [1:0] bits[$]; real period_ps;
  //  p=packet(8'h96,3); 
  p = packet(8'h00, 3);

    p.data[0] = 8'h3C;
    p.data[1] = 8'h55;
    p.data[2] = 8'hA5;
    usb_model::encode(p,bits);
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    if(vif.speed==HS) begin
      // Removing an even number preserves a K at the start of the remainder.
      repeat(amount) bits.delete(0);
    end else begin
      // Extra KJ pairs precede the normal LS/FS SYNC.
      repeat(amount) begin
        bits.push_front(usb_model::symbol(vif.speed,1));
        bits.push_front(usb_model::symbol(vif.speed,0));
      end
    end
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    drive_symbols(bits,period_ps); repeat(4000) @(negedge vif.clk);
  endtask

  task check_broken_sync(int alternating_symbols, bit expect_sync_error);
    logic [1:0] bits[$]; real period_ps;
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    for(int i=0;i<alternating_symbols;i++)
      bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
    // SE0 breaks the alternating start before the minimum valid SYNC.
    bits.push_back(2'b00);
    fault_cg.sample(int'(vif.speed),0,0);
    observe_begin(); drive_symbols(bits,period_ps); observe_end();
    if(env.sie.mon.fault_bytes.size()!=0 || env.sie.mon.saw_active)
      `uvm_error("PHY08_GHOST",$sformatf("Broken SYNC of %0d symbols created packet activity",alternating_symbols))
    if(expect_sync_error && !env.sie.mon.saw_sync)
      `uvm_error("PHY08_SYNC_ERR",$sformatf("Missing rx_sync_err after %0d-symbol broken SYNC",alternating_symbols))
    if(!expect_sync_error && env.sie.mon.saw_sync)
      `uvm_error("PHY08_SYNC_ERR",$sformatf("Unexpected rx_sync_err after %0d-symbol broken SYNC",alternating_symbols))
    // Each negative case is followed by a scoreboard-checked clean packet.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY08_CASE","Checking nominal SYNC and SYNC-like data",UVM_LOW)
    send_rx(packet(8'h80,3));
    if(vif.speed==HS) begin
      `uvm_info("PHY08_CASE","Checking HS SYNC lengths 32 to 12",UVM_LOW)
      for(int drop=0;drop<=20;drop+=4) send_modified_sync(drop);
    end else begin
      `uvm_info("PHY08_CASE","Checking nominal and extended LS/FS SYNC",UVM_LOW)
      for(int pairs=0;pairs<=4;pairs++) send_modified_sync(pairs);
    end
    `uvm_info("PHY08_CASE","Checking broken SYNC qualification and recovery",UVM_LOW)
    check_broken_sync(3,0);
    check_broken_sync(5,1);
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_eop_line_fault_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_eop_line_fault_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  // Exercise both HS EOP lengths and verify that each is followed by a
  // separately received packet. The scoreboard compares the received bytes.
  task check_hs_eop_and_rearm(bit sof_eop);
    usb_packet p;
    logic [1:0] bits[$];
    int eop_len, before_count, active_rises, sop_count, eop_count;
    bit finished, previous_active, bad_error, unknown_status;

    if (vif.speed != HS) return;
    eop_len = sof_eop ? 40 : 8;
    p = packet(sof_eop ? 8'ha5 : 8'h3c, 3);
    p.sof = sof_eop;
    p.data[1] = 8'h00;
    p.data[2] = 8'h10;
    usb_model::encode(p, bits);
    if (bits.size() < 32 + eop_len)
      `uvm_fatal("PHY09_HS_SETUP", "Encoded HS stimulus is too short")
    for (int i=bits.size()-eop_len; i<bits.size(); i++)
      if (bits[i] !== bits[bits.size()-eop_len])
        `uvm_fatal("PHY09_HS_SETUP", "HS EOP stimulus is not a constant symbol run")
    if (bits[bits.size()-eop_len] === bits[bits.size()-eop_len-1])
      `uvm_fatal("PHY09_HS_SETUP", "HS EOP stimulus lacks its initial transition")

    before_count = env.scb.rx_observed.size();
    active_rises=0; sop_count=0; eop_count=0;
    previous_active=0; bad_error=0; unknown_status=0; finished=0;
    `uvm_info("PHY09_HS_CASE", $sformatf("Driving HS %s EOP: %0d symbols, %0d data bytes", sof_eop ? "SOF-style" : "normal", eop_len, p.data.size()), UVM_LOW)
    fork
      begin
        send_rx(p);
        @(negedge vif.clk);
        finished=1;
      end
      begin
        while (!finished) begin
          @(posedge vif.clk);
          if (vif.rst_n && vif.sie_clk_en) begin
            if ($isunknown({vif.rx_active,vif.rx_valid,vif.rx_sop,vif.rx_eop})) unknown_status=1;
            if (vif.rx_active === 1'b1 && previous_active === 1'b0) active_rises++;
            previous_active = (vif.rx_active === 1'b1);
            if (vif.rx_sop === 1'b1 && vif.rx_valid !== 1'b1) bad_error=1;
            if (vif.rx_eop === 1'b1 && vif.rx_valid !== 1'b1) bad_error=1;
            if (vif.rx_valid === 1'b1 && vif.rx_sop === 1'b1) sop_count++;
            if (vif.rx_valid === 1'b1 && vif.rx_eop === 1'b1) eop_count++;
            if (vif.rx_active === 1'b1 &&
                (vif.rx_error !== 1'b0 || vif.rx_stuff_err !== 1'b0 || vif.rx_line_err !== 1'b0)) bad_error=1;
          end
        end
      end
    join
    if (unknown_status || bad_error)
      `uvm_error("PHY09_HS_STATUS", "Unknown RX status, unqualified marker, or RX error during legal HS traffic")
    if (active_rises != 1 || sop_count != 1 || eop_count != 1)
      `uvm_error("PHY09_HS_MARKERS", $sformatf("Expected one RX interval and one SOP/EOP; got active=%0d SOP=%0d EOP=%0d", active_rises, sop_count, eop_count))
    if (env.scb.rx_observed.size() != before_count+1)
      `uvm_error("PHY09_HS_PACKET", $sformatf("Expected one packet; observed %0d", env.scb.rx_observed.size()-before_count))
    if (vif.rx_active !== 1'b0)
      `uvm_error("PHY09_HS_IDLE", "RX remained active after HS EOP and idle")
    `uvm_info("PHY09_HS_RESULT", $sformatf("EOP symbols=%0d RX intervals=%0d SOP=%0d EOP=%0d packets=%0d", eop_len, active_rises, sop_count, eop_count, env.scb.rx_observed.size()-before_count), UVM_LOW)
    // A fresh packet after idle checks that reception is rearmed. The normal
    // scoreboard checks its payload and detects missing or extra packets.
    before_count = env.scb.rx_observed.size();
    clean_recovery();
    if (env.scb.rx_observed.size() != before_count+1)
      `uvm_error("PHY09_HS_REARM", $sformatf("Expected one recovery packet; observed %0d", env.scb.rx_observed.size()-before_count))
  endtask


  task check_normal_eop(int se0_symbols);
    usb_packet p; logic [1:0] bits[$]; real period_ps;
    // Four entries are assigned below, so construct a four-byte packet.
    p = packet(8'h00, 4);

    // Set the bytes to send.
    p.data[0] = 8'h3C;
    p.data[1] = 8'h55;
    p.data[2] = 8'hA5;
    p.data[3] = 8'h3C;
    
    
    
    usb_model::encode(p,bits);
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    if(vif.speed!=HS) begin
      // Replace the nominal SE0, SE0, J with the selected SE0 width and J.
      repeat(3) void'(bits.pop_back());
      repeat(se0_symbols) bits.push_back(2'b00);
      bits.push_back(usb_model::symbol(vif.speed,1));
    end
    `uvm_info("PHY09_EOP",$sformatf("speed=%0d SE0 symbols=%0d",vif.speed,se0_symbols),UVM_LOW)
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    `uvm_info("RX_TRACE", $sformatf("BEFORE normal EOP: SE0 symbols=%0d, observed=%0d", se0_symbols, env.scb.rx_observed.size()), UVM_LOW)
    drive_symbols(bits,period_ps); repeat(4000) @(negedge vif.clk);
    `uvm_info("RX_TRACE",$sformatf("AFTER normal EOP: SE0 symbols=%0d, observed=%0d", se0_symbols, env.scb.rx_observed.size()),UVM_LOW)
  endtask

  task check_fault(int kind,int pos);
    usb_packet p, recovery_packet; logic [1:0] bits[$],hold_state;
    int cpb,sync_len,eop_len,index,recovery_before;
    bit recovery_match;
    cpb=usb_model::clocks_per_bit(vif.speed);
    sync_len=(vif.speed==HS)?32:8;
    eop_len=(vif.speed==HS)?8:3;
    p=packet(8'h00,16); usb_model::encode(p,bits);
    case(pos) 0:index=sync_len+4; 1:index=sync_len+60; default:index=sync_len+116; endcase
    case(kind)
      0: bits[index]=2'b11; // SE1 within the data field
      1: repeat(eop_len) void'(bits.pop_back()); // missing EOP
      2: begin // stuck differential symbol; HS may interpret this as EOP
        hold_state=bits[index-1];
        for(int i=index;i<index+20 && i<bits.size()-eop_len;i++) bits[i]=hold_state;
      end
      3: begin // invalid LS/FS SE0-to-K EOP
        bits[bits.size()-1]=usb_model::symbol(vif.speed,0);
      end
      default: `uvm_fatal("PHY09_SETUP","Unknown fault kind")
    endcase
    `uvm_info("PHY09_FAULT",$sformatf("speed=%0d kind=%0d position=%0d",vif.speed,kind,pos),UVM_LOW)
    if(kind==0) fault_cg.sample(int'(vif.speed),1,pos);
    observe_begin(); drive_symbols(bits,2083.333333*cpb); observe_end();
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY09_TIMEOUT","RX remained active after the fault and settling period")
    if(env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY09_GHOST",$sformatf("Observed %0d active intervals after one fault",env.sie.mon.fault_active_rises))
    if((kind==0 || kind==3) && !env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY09_LINE","Expected line or aggregate error was not observed")
    if(kind==2 && vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("PHY09_STUCK","LS/FS stuck-symbol violation was not reported")
    // A missing EOP or HS same-polarity run can terminate through different
    // mechanisms; require bounded idle and a correctly received next packet.
    `uvm_info("RX_TRACE", $sformatf("BEFORE recovery: fault kind=%0d position=%0d, observed=%0d", kind, pos, env.scb.rx_observed.size()), UVM_LOW)
    if (kind == 1 && vif.speed != HS) begin
  `uvm_info("PHY09_IDLE_WAIT",
    "Waiting 16 bit times at idle before the recovery packet",
    UVM_LOW)

  repeat (16 * cpb) @(negedge vif.clk);
end
    recovery_before=env.scb.rx_observed.size();
    clean_recovery();
    recovery_match=0;
    if(env.scb.rx_observed.size()==recovery_before+1) begin
      recovery_packet=env.scb.rx_observed[recovery_before];
      if(recovery_packet != null) begin
        if(recovery_packet.data.size()==3) begin
          recovery_match=1;
          foreach(recovery_packet.data[i])
            if(recovery_packet.data[i] !== 8'h5a) recovery_match=0;
        end
      end
    end
    if(!recovery_match)
      `uvm_error("PHY09_RECOVERY",$sformatf("Recovery missing, duplicated or incorrect: speed=%0d kind=%0d pos=%0d before=%0d after=%0d",vif.speed,kind,pos,recovery_before,env.scb.rx_observed.size()))
    `uvm_info("PHY09_RECOVERY_RESULT",$sformatf("speed=%0d kind=%0d pos=%0d recovery_match=%0b",vif.speed,kind,pos,recovery_match),UVM_LOW)
    `uvm_info("RX_TRACE", $sformatf("AFTER recovery: fault kind=%0d position=%0d, observed=%0d", kind, pos, env.scb.rx_observed.size()), UVM_LOW)
  endtask

  // Check short drain after SE1 and reject a SYNC-like tail.
  task check_se1_drain_tail();
    usb_packet p;
    logic [1:0] bits[$];
    logic [1:0] j, k, tail[8];
    int cpb, guard, samples, prefix_len;

    if (vif.speed == HS) return;
    cpb = usb_model::clocks_per_bit(vif.speed);
    j = usb_model::symbol(vif.speed, 1);
    k = usb_model::symbol(vif.speed, 0);
    tail[0]=k; tail[1]=j; tail[2]=k; tail[3]=j;
    tail[4]=k; tail[5]=j; tail[6]=k; tail[7]=k;
    p = packet(8'h00, 16);
    usb_model::encode(p, bits);
    prefix_len = 8 + 24;
    if (bits.size() <= prefix_len)
      `uvm_fatal("SE1_DRAIN_SETUP", "Encoded source packet too short")

    observe_begin();
    for (int i=0; i<prefix_len; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b11;
    guard=0;
    while (vif.ctrl_drain !== 1'b1 && guard < cpb*8+100) begin
      @(negedge vif.clk);
      guard++;
    end
    if (vif.ctrl_drain !== 1'b1)
      `uvm_fatal("SE1_DRAIN_ENTRY", "SE1 did not cause drain")

    for (int i=0; i<8; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=tail[i];
      repeat(cpb-1) begin
        @(negedge vif.clk);
        if (vif.ctrl_drain !== 1'b1 || vif.ctrl_sync_search_en !== 1'b0)
          `uvm_error("SE1_DRAIN_TAIL", $sformatf("Drain/search lost during tail symbol %0d",i))
      end
    end

    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=j;
    guard=0; samples=0;
    while (vif.ctrl_drain === 1'b1 && guard < cpb*24+100) begin
      @(posedge vif.clk);
      if (vif.cdr_strobe === 1'b1 && vif.ctrl_line_j === 1'b1)
        samples++;
      #1fs;
      if (samples < 8 && vif.ctrl_drain !== 1'b1)
        `uvm_error("SE1_DRAIN_EARLY", $sformatf("Drain cleared after %0d J samples",samples))
      guard++;
    end
    if (vif.ctrl_drain !== 1'b0)
      `uvm_fatal("SE1_DRAIN_TIMEOUT", "Drain failed to clear")
    if (samples != 8)
      `uvm_error("SE1_DRAIN_BOUNDARY", $sformatf("Expected 8 J samples; observed %0d",samples))
    observe_end();
    if (!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("SE1_DRAIN_STATUS", "Expected RX line or aggregate error")
    if (env.sie.mon.fault_active_rises != 1)
      `uvm_error("SE1_DRAIN_GHOST", $sformatf("Expected one active interval; observed %0d",env.sie.mon.fault_active_rises))
    `uvm_info("SE1_DRAIN_RESULT", $sformatf("speed=%0d J_samples=%0d active_intervals=%0d line_error=%0b",vif.speed,samples,env.sie.mon.fault_active_rises,env.sie.mon.saw_line),UVM_LOW)
    clean_recovery();
  endtask

  task check_bus_reset_during_drain();
    usb_packet p;
    logic [1:0] bits[$];
    logic [1:0] j_state;
    int cpb, prefix_len, guard;
    bit saw_drain_clear, saw_bus_reset;
    if (vif.speed == HS) return;
    cpb = usb_model::clocks_per_bit(vif.speed);
    j_state = usb_model::symbol(vif.speed, 1);
    p = packet(8'h00, 16);
    usb_model::encode(p, bits);
    prefix_len = 8 + 24;
    if (bits.size() <= prefix_len)
      `uvm_fatal("DRAIN_RESET_SETUP", "Encoded packet is too short")
    `uvm_info("DRAIN_RESET_START", $sformatf("Starting bus-reset-during-drain scenario at speed=%0d", vif.speed), UVM_LOW)
    observe_begin();
    for (int i=0; i<prefix_len; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp, vif.analog_dm} = bits[i];
      repeat (cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = 2'b11;
    guard=0;
    while (vif.ctrl_drain !== 1'b1 && guard < cpb*8+100) begin
      @(negedge vif.clk); guard++;
    end
    if (vif.ctrl_drain !== 1'b1)
      `uvm_fatal("DRAIN_RESET_ENTRY", "SE1 did not cause RX drain")
    if (vif.ctrl_sync_search_en !== 1'b0)
      `uvm_error("DRAIN_RESET_SEARCH", "SYNC search enabled during drain")
    `uvm_info("DRAIN_RESET_ENTRY", "RX drain entered after SE1", UVM_LOW)
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = 2'b00;
    guard=0; saw_drain_clear=0; saw_bus_reset=0;
    while (!saw_bus_reset && guard < 480*20) begin
      @(negedge vif.clk);
      if (vif.ctrl_drain === 1'b0) saw_drain_clear=1;
      if (vif.rx_bus_reset === 1'b1) saw_bus_reset=1;
      guard++;
    end
    if (!saw_drain_clear)
      `uvm_error("DRAIN_RESET_CLEAR", "Drain did not clear after SE0")
    else
      `uvm_info("DRAIN_RESET_CLEAR", "Drain cleared after SE0", UVM_LOW)
    if (!saw_bus_reset)
      `uvm_fatal("DRAIN_RESET_ASSERT", "Sustained SE0 did not assert rx_bus_reset")
    `uvm_info("DRAIN_RESET_ASSERT", "Sustained SE0 asserted rx_bus_reset", UVM_LOW)
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = j_state;
    guard=0;
    while (vif.rx_bus_reset !== 1'b0 && guard < 480*20) begin
      @(negedge vif.clk); guard++;
    end
    if (vif.rx_bus_reset !== 1'b0)
      `uvm_error("DRAIN_RESET_RELEASE", "rx_bus_reset did not clear after returning to J")
    if (vif.ctrl_drain !== 1'b0)
      `uvm_error("DRAIN_RESET_STUCK", "Drain remained active after reset")
    observe_end();
    if (!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("DRAIN_RESET_STATUS", "Initial SE1 did not produce a line or aggregate error")
    if (env.sie.mon.fault_active_rises > 1)
      `uvm_error("DRAIN_RESET_GHOST", $sformatf("Observed %0d RX active intervals", env.sie.mon.fault_active_rises))
    `uvm_info("DRAIN_RESET_RESULT", $sformatf("speed=%0d drain_cleared=%0b reset_seen=%0b active_intervals=%0d", vif.speed, saw_drain_clear, saw_bus_reset, env.sie.mon.fault_active_rises), UVM_LOW)
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    if(vif.speed==HS) begin
      check_hs_eop_and_rearm(0);
      check_hs_eop_and_rearm(1);
      check_normal_eop(0);
    end
    else begin
      check_normal_eop(1); check_normal_eop(2); check_normal_eop(3);
    end
    for(int pos=0;pos<3;pos++) begin
      check_fault(0,pos);
      check_fault(2,pos);
    end
    check_fault(1,0);
    if(vif.speed!=HS) begin
      check_fault(3,0);
      check_se1_drain_tail();
      check_bus_reset_during_drain();
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_stuff_align_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_stuff_align_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task valid_boundary_packets();
    usb_packet p;
    // SYNC/data seam, last-bit stuffing, and repeated stuffing.
    send_rx(packet(8'h1f)); send_rx(packet(8'hfc)); send_rx(packet(8'hff,16));
    for(int trailing=0;trailing<=6;trailing++) begin
      for(int leading=0;leading<=6;leading++) begin
        p=packet(8'h00,2);
        p.data[0]=(trailing==0)?8'h00:byte'(8'hff << (8-trailing));
        p.data[1]=(leading==0)?8'h00:byte'((1<<leading)-1);
        send_rx(p);
      end
    end
  endtask

  // PHY-10 stuffing fault check, aligned to the designer's RX contract.
  // Positive traffic and partial-byte/dribble tasks remain unchanged.
  task inject_stuff_fault(int position);
    usb_packet p;
    logic [1:0] bits[$],previous;
    logic [7:0] actual_bytes[$];
    int candidates[$],candidate_data_bits[$];
    int sync_len,eop_len,ones,choice,slot,data_bits,expected_bytes;
    int sie_cycle,active_rises,active_falls,sop_count,eop_count;
    int sop_byte_index,eop_byte_index,eop_cycle,status_cycle,error_high_cycles;
    bit fault_done,active_prev,last_active_error,last_active_stuff;
    bit saw_hs_error,saw_hs_stuff,saw_align;

    p=packet(8'hff,16); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8; eop_len=(vif.speed==HS)?8:3;
    ones=1; previous=bits[sync_len-1]; data_bits=0;
    // Derive the number of complete source bytes before each injected fault.
    for(int i=sync_len;i<bits.size()-eop_len;i++) begin
      if(ones==6) begin
        if(bits[i]===previous)
          `uvm_fatal("PHY10_SETUP","Expected stuffed transition missing in source")
        candidates.push_back(i); candidate_data_bits.push_back(data_bits);
        ones=0; previous=bits[i];
      end else begin
        if(bits[i]===previous) ones++; else ones=0;
        previous=bits[i]; data_bits++;
      end
    end
    if(candidates.size()<3) `uvm_fatal("PHY10_SETUP","Insufficient stuffing positions")
    case(position)
      0:slot=0;
      1:slot=candidates.size()/2;
      default:slot=candidates.size()-1;
    endcase
    choice=candidates[slot]; expected_bytes=candidate_data_bits[slot]/8;
    // Suppress the stuffed-zero transition: the resulting eighth identical
    // line symbol is a stuffing violation in LS/FS and EOP-like in HS.
    bits[choice]=bits[choice-1];
    `uvm_info("PHY10_INJECT",$sformatf("speed=%0d position=%0d symbol=%0d valid_data_bits_before_fault=%0d expected_complete_bytes=%0d",vif.speed,position,choice,candidate_data_bits[slot],expected_bytes),UVM_LOW)
    fault_cg.sample(int'(vif.speed),2,position);

    actual_bytes.delete(); sie_cycle=0; active_rises=0; active_falls=0;
    sop_count=0; eop_count=0; sop_byte_index=-1; eop_byte_index=-1; eop_cycle=-1; status_cycle=-1;
    error_high_cycles=0; fault_done=0; active_prev=0;
    last_active_error=0; last_active_stuff=0;
    saw_hs_error=0; saw_hs_stuff=0; saw_align=0;
    observe_begin();
    fork
      begin
        drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
        observe_end(); fault_done=1;
      end
      begin
        while(!fault_done) begin
          @(posedge vif.clk);
          // Match the SIE monitor: observe the SIE-facing snapshot at each
          // enabled edge. The following sample shows the preceding update.
          if(vif.rst_n===1'b1 && vif.sie_clk_en===1'b1) begin
            sie_cycle++;
            if(vif.rx_active===1'b1 && !active_prev) active_rises++;
            if(vif.rx_active===1'b0 && active_prev) begin
              active_falls++;
              if(vif.speed!=HS && (!last_active_error || !last_active_stuff))
                `uvm_error("PHY10_END_STATUS","Last active SIE cycle did not carry both RxError and rx_stuff_err")
            end
            if(vif.speed!=HS && active_falls>0 && vif.rx_active===1'b0 && vif.rx_stuff_err!==1'b1)
              `uvm_error("PHY10_STICKY","rx_stuff_err did not remain asserted after the faulted packet")
            if($isunknown({vif.rx_active,vif.rx_valid,vif.rx_error,vif.rx_sop,vif.rx_eop}))
              `uvm_error("PHY10_UNKNOWN","Unknown RX active/valid/error or packet markers")
            if((vif.rx_sop===1'b1 || vif.rx_eop===1'b1) && vif.rx_valid!==1'b1)
              `uvm_error("PHY10_TAG","SOP/EOP tag asserted without RxValid")
            if(vif.rx_valid===1'b1) begin
              if(vif.rx_active!==1'b1) `uvm_error("PHY10_ACTIVE","RxValid asserted outside RxActive")
              if(vif.rx_sop===1'b1) begin sop_count++; sop_byte_index=actual_bytes.size(); end
              if(vif.rx_eop===1'b1) begin
                eop_count++; eop_byte_index=actual_bytes.size(); eop_cycle=sie_cycle;
              end
              actual_bytes.push_back(vif.data_out);
            end
            if(vif.rx_active===1'b1) begin
              if($isunknown({vif.rx_error,vif.rx_stuff_err,vif.rx_align_err}))
                `uvm_error("PHY10_STATUS_X","Unknown RX packet status while active")
              last_active_error=(vif.rx_error===1'b1);
              last_active_stuff=(vif.rx_stuff_err===1'b1);
              if(vif.rx_error===1'b1) begin error_high_cycles++; status_cycle=sie_cycle; end
              if(vif.rx_align_err===1'b1) saw_align=1;
              if(vif.speed==HS) begin
                if(vif.rx_error===1'b1) saw_hs_error=1;
                if(vif.rx_stuff_err===1'b1) saw_hs_stuff=1;
              end
            end
            active_prev=(vif.rx_active===1'b1);
          end
        end
      end
    join

    `uvm_info("PHY10_RESULT",$sformatf("speed=%0d position=%0d expected_bytes=%0d actual_bytes=%0d active_rises=%0d active_falls=%0d SOP=%0d EOP=%0d RxError_cycles=%0d last_active_RxError=%0b last_active_stuff_err=%0b align_seen=%0b",vif.speed,position,expected_bytes,actual_bytes.size(),active_rises,active_falls,sop_count,eop_count,error_high_cycles,last_active_error,last_active_stuff,saw_align),UVM_LOW)
    if(active_rises!=1 || active_falls!=1 || vif.rx_active!==1'b0)
      `uvm_error("PHY10_ACTIVITY",$sformatf("Expected one complete RxActive interval; rises=%0d falls=%0d final=%b",active_rises,active_falls,vif.rx_active))
    if(actual_bytes.size()!=expected_bytes)
      `uvm_error("PHY10_BYTE_COUNT",$sformatf("Expected %0d complete bytes before violation, observed %0d",expected_bytes,actual_bytes.size()))
    foreach(actual_bytes[i]) begin
      if(i<p.data.size()) begin
        `uvm_info("PHY10_BYTE",$sformatf("position=%0d byte=%0d expected=%02x actual=%02x %s",position,i,p.data[i],actual_bytes[i],(actual_bytes[i]===p.data[i])?"MATCH":"MISMATCH"),UVM_LOW)
        if(actual_bytes[i]!==p.data[i])
          `uvm_error("PHY10_PREFIX",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],actual_bytes[i]))
      end
    end
    if(expected_bytes==0) begin
      if(sop_count!=0 || eop_count!=0 || actual_bytes.size()!=0)
        `uvm_error("PHY10_EMPTY_TAG","No complete byte expected: RxValid/SOP/EOP must not be emitted")
    end else begin
      if(sop_count!=1 || sop_byte_index!=0 || eop_count!=1 || eop_byte_index!=actual_bytes.size()-1)
        `uvm_error("PHY10_MARKERS",$sformatf("Expected SOP on first and EOP on last delivered byte; SOP=%0d SOP_index=%0d EOP=%0d EOP_index=%0d bytes=%0d",sop_count,sop_byte_index,eop_count,eop_byte_index,actual_bytes.size()))
    end
    if(vif.speed==HS) begin
      if(saw_hs_error || saw_hs_stuff || error_high_cycles!=0)
        `uvm_error("PHY10_HS_STATUS","HS EOP-like violation must not set RxError or rx_stuff_err")
      `uvm_info("PHY10_HS_SCOPE","Observed early packet closure; CRC/PID/length rejection belongs to protocol-layer verification and is not checked here",UVM_LOW)
    end else begin
      if(error_high_cycles!=1 || !last_active_error || !last_active_stuff)
        `uvm_error("PHY10_LSFS_STATUS",$sformatf("Expected both errors in last active cycle and one RxError cycle; error_cycles=%0d RxError=%0b stuff=%0b",error_high_cycles,last_active_error,last_active_stuff))
      if(expected_bytes>0 && eop_cycle>=0 && status_cycle!=eop_cycle+1)
        `uvm_error("PHY10_STATUS_ORDER",$sformatf("Expected status one SIE update after rx_eop: EOP=%0d status=%0d",eop_cycle,status_cycle))
      `uvm_info("PHY10_BAD_PACKET","LS/FS: all bytes from this malformed packet are invalid, including complete prefix bytes",UVM_LOW)
    end
    // Faulted bytes stay out of the normal scoreboard; a separate clean
    // packet is committed to it, so missing or corrupted recovery still fails.
    clean_recovery();
  endtask

  task inject_partial_byte(int position);
    usb_packet p; logic [1:0] bits[$]; int sync_len,index;
    p=packet(8'h00,16); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8;
    case(position) 0:index=sync_len+7; 1:index=sync_len+63; default:index=sync_len+119; endcase
    bits.delete(index);
    `uvm_info("PHY10_ALIGN",$sformatf("speed=%0d position=%0d",vif.speed,position),UVM_LOW)
    fault_cg.sample(int'(vif.speed),3,position);
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_align)
      `uvm_error("PHY10_ALIGN","Partial-byte stream did not set alignment status")
    clean_recovery();
  endtask

  task check_fsls_dribble();
    usb_packet p; logic [1:0] bits[$]; int eop;
    p=packet(8'h00); usb_model::encode(p,bits); eop=bits.size()-3;
    bits.insert(eop,bits[eop-1]);
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk); clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY10_CASE","Legal stuffing boundary packets",UVM_LOW)
    valid_boundary_packets();
    for(int position=0;position<3;position++) begin
      inject_stuff_fault(position);
      inject_partial_byte(position);
    end
    if(vif.speed!=HS) check_fsls_dribble();
    phase.drop_objection(this);
  endtask
endclass

// PHY-44: digital HS EOP and receive recovery. The inherited fault helpers
// check early EOP-like termination and partial-byte status at three positions.
// Protocol-layer CRC/PID/length validation is outside this PHY-only test.
class usb_phy_rx_hs_eop_recovery_test extends usb_phy_rx_stuff_align_test;
  `uvm_component_utils(usb_phy_rx_hs_eop_recovery_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task check_legal_eop(bit sof_eop);
    usb_packet p;
    int before_count;
    p=packet(8'h5a,3,0,sof_eop);
    p.speed=HS;
    before_count=env.scb.rx_observed.size();
    `uvm_info("PHY44_LEGAL",$sformatf("HS %s EOP",sof_eop ? "SOF-style long" : "normal"),UVM_LOW)
    send_rx(p);
    if(env.scb.rx_observed.size()!=before_count+1)
      `uvm_error("PHY44_LEGAL_RX",$sformatf("Expected one packet for sof=%0b; observed=%0d",sof_eop,env.scb.rx_observed.size()-before_count))
  endtask

  task check_missing_eop();
    usb_packet p;
    logic [1:0] symbols[$];
    int before_count;
    p=packet(8'h00,16);
    p.speed=HS;
    usb_model::encode(p,symbols);
    if(symbols.size()<40)
      `uvm_fatal("PHY44_SETUP","HS packet shorter than SYNC plus EOP")
    repeat(8) void'(symbols.pop_back());
    `uvm_info("PHY44_MISSING_EOP","Driving HS packet without its nominal eight-symbol EOP",UVM_LOW)
    observe_begin();
    drive_symbols(symbols,2083.333333);
    observe_end();
    if(vif.rx_active !== 1'b0 || vif.rx_valid !== 1'b0)
      `uvm_error("PHY44_MISSING_IDLE","RX did not return to idle after HS no-EOP stimulus")
    if(env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY44_MISSING_GHOST",$sformatf("Observed %0d active intervals",env.sie.mon.fault_active_rises))
    // The status for this termination depends on the documented cause.
    // The next packet is still required to be received and scored.
    before_count=env.scb.rx_observed.size();
    clean_recovery();
    if(env.scb.rx_observed.size()!=before_count+1)
      `uvm_error("PHY44_MISSING_RECOVERY","Expected one clean recovery packet")
    `uvm_info("PHY44_MISSING_RESULT",$sformatf("active_intervals=%0d align=%0b sync=%0b line=%0b recovery_packets=%0d",env.sie.mon.fault_active_rises,env.sie.mon.saw_align,env.sie.mon.saw_sync,env.sie.mon.saw_line,env.scb.rx_observed.size()-before_count),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.speed != HS || vif.phy_speed !== HS)
      `uvm_fatal("PHY44_SPEED","Run PHY-44 with USB_SPEED=2 and a successful HS negotiation")
    check_legal_eop(0);
    check_legal_eop(1);
    for(int position=0;position<3;position++) begin
      inject_stuff_fault(position);
      inject_partial_byte(position);
    end
    check_missing_eop();
    `uvm_info("PHY44_SUMMARY","Completed normal, SOF-style, early termination, alignment and missing-EOP stimuli",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_elastic_overflow_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_elastic_overflow_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task overflow_case(int length, bit inject_line_error);
    logic [1:0] bits[$]; usb_packet p; int sync_len, fault_index;
    // Zero bytes avoid stuffing, so the injected SE1 location is predictable.
    p=packet(8'h00,length); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8;
    if(inject_line_error) begin
      // 20 completed byte times allow the default buffer to fill first.
      fault_index=sync_len+20*8;
      bits[fault_index]=2'b11;
    end
    `uvm_info("PHY13_CASE",$sformatf("speed=%0d bytes=%0d line_error=%0b",vif.speed,length,inject_line_error),UVM_LOW)
    fault_cg.sample(int'(vif.speed),4,1);
    observe_begin(); @(negedge vif.clk); vif.sie_gate=0;
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    // Let the packet end and its status reach the buffer before releasing SIE.
    repeat(4000) @(negedge vif.clk);
    vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY13_OVERFLOW","Expected overflow cause and aggregate RxError")
    if(inject_line_error && !env.sie.mon.saw_line)
      `uvm_error("PHY13_LINE","Expected line error together with overflow")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY13_COUNT",$sformatf("Expected nonempty truncated packet; received=%0d source=%0d",env.sie.mon.fault_bytes.size(),p.data.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++) begin
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY13_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    end
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY13_END","RX remained active after overflow was drained")
    // The following packet is compared by the normal RX scoreboard.
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0)
      `uvm_error("PHY13_STALE","Overflow status did not clear for the next packet")
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    // Prime the token pointers with short packets before overflow cases.
    for(int i=0;i<8;i++) send_rx(packet(byte'(i),3));
    overflow_case(32,0);
    for(int i=0;i<4;i++) send_rx(packet(byte'(i+8),3));
    overflow_case(48,0);
    for(int i=0;i<4;i++) send_rx(packet(byte'(i+12),3));
    overflow_case(64,1);
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_timing_stress_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_timing_stress_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task characterize_out_of_range(int sign);
    logic [1:0] bits[$]; usb_packet p; real ppm,period_ps; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    ppm=sign*((vif.speed==LS)?30000.0:((vif.speed==FS)?5000.0:10000.0));
    period_ps=2083.333333*cpb*(1.0+ppm/1000000.0);
    p=packet(8'h55,16); usb_model::encode(p,bits);
    observe_begin(); drive_symbols(bits,period_ps,0.0,700.0); observe_end();
    `uvm_info("PHY06_OUT_OF_RANGE",$sformatf("speed=%0d offset_ppm=%0f rx_bytes=%0d error=%0b; characterization only",vif.speed,ppm,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
    // Recovery is a required, normally scored nominal packet.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    real ppm,jitter_ps,phase_ps; int case_count;
    phase.raise_objection(this); initialize(); case_count=0;
    if(vif.speed==HS) begin
      // The supplied HS path is a phase-aligned retimer, not an asynchronous
      // recovery loop. Score nominal HS packets; do not claim a jitter mask.
      `uvm_warning("PHY06_HS_SCOPE","HS compliant asynchronous phase/frequency tolerance is not established by the supplied retimer interface")
      for(int i=0;i<8;i++) begin
        `uvm_info("PHY06_CASE",$sformatf("HS nominal aligned packet %0d",i),UVM_LOW)
        timed_packet(packet(byte'(i),16,1),0.0,0.0,0.0);
        case_count++;
      end
    end else begin
      // ?250 ppm is within the tighter 500 ppm source accuracy. Alternating
      // +/-20 ps symbol perturbation is stress stimulus, not a USB jitter mask.
      for(int phase_index=0;phase_index<8;phase_index++) begin
        for(int ppm_index=0;ppm_index<3;ppm_index++) begin
          for(int jitter_index=0;jitter_index<2;jitter_index++) begin
            case(ppm_index) 0:ppm=-250.0; 1:ppm=0.0; default:ppm=250.0; endcase
            jitter_ps=(jitter_index==0)?0.0:20.0;
            phase_ps=phase_index*200.0;
            `uvm_info("PHY06_CASE",$sformatf("speed=%0d phase_ps=%0f ppm=%0f jitter_ps=%0f",vif.speed,phase_ps,ppm,jitter_ps),UVM_LOW)
            timed_packet(packet(byte'(phase_index+ppm_index),16,1),ppm,jitter_ps,phase_ps);
            case_count++;
          end
        end
      end
    end
    if(case_count==0) `uvm_error("PHY06_EMPTY","No nominal CDR timing cases executed")
    // Out-of-range response is informational; the next nominal packet must pass.
    characterize_out_of_range(-1);
    characterize_out_of_range(1);
    `uvm_info("PHY06_SUMMARY",$sformatf("speed=%0d scored nominal cases=%0d; out-of-range cases=2",vif.speed,case_count),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_lock_recovery_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_lock_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_cadence(int phase_index);
    usb_packet p; int cpb,samples,gap,previous; bit bad_gap;
    cpb=usb_model::clocks_per_bit(vif.speed);
    p=packet(8'h00,16); samples=0; previous=-1; bad_gap=0;
    fork
      timed_packet(p,0.0,0.0,phase_index*200.0);
      begin
        // Skip acquisition before measuring the middle of the packet.
        repeat(20*cpb) @(posedge vif.clk);
        for(int t=0;t<80*cpb;t++) begin
          @(posedge vif.clk);
          if(vif.cdr_strobe===1'b1) begin
            samples++;
            if(previous>=0) begin
              gap=t-previous;
              if(gap<cpb-2 || gap>cpb+2) bad_gap=1;
            end
            previous=t;
          end
        end
      end
    join
    `uvm_info("PHY05_CADENCE",$sformatf("speed=%0d phase=%0d samples=%0d bad_gap=%0b",vif.speed,phase_index,samples,bad_gap),UVM_LOW)
    if(samples<78 || samples>82 || bad_gap)
      `uvm_error("PHY05_CADENCE",$sformatf("phase=%0d samples=%0d bad_gap=%0b",phase_index,samples,bad_gap))
  endtask

  task idle_disturbance(logic [1:0] value, int clocks);
    logic [1:0] idle; int before_rx;
    idle=usb_model::symbol(vif.speed,1);
    before_rx=env.scb.rx_observed.size();
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=value;
    repeat(clocks) @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4000) @(negedge vif.clk);
    if(env.scb.rx_observed.size()!=before_rx || vif.rx_active!==1'b0)
      `uvm_error("PHY05_GHOST",$sformatf("Unexpected RX packet/activity after idle disturbance %b",value))
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int cpb;
    phase.raise_objection(this); initialize();
    if(vif.speed==HS)
      `uvm_fatal("PHY05_SCOPE","PHY-05 covers LS/FS acquisition; run with USB_SPEED=0 or 1")
    cpb=usb_model::clocks_per_bit(vif.speed);
    `uvm_info("PHY05_CASE","LS/FS phase sweep and recovered-strobe cadence",UVM_LOW)
    for(int i=0;i<8;i++) check_cadence(i);
    `uvm_info("PHY05_CASE","Idle disturbances followed by scored clean packets",UVM_LOW)
    // The default top has DEGLITCH_CNT=1; no claim is made that a one-clock
    // pulse is filtered. Check for ghost RX and subsequent packet recovery.
    idle_disturbance(usb_model::symbol(vif.speed,0),1);
    idle_disturbance(2'b00,cpb);
    idle_disturbance(2'b11,cpb);
    `uvm_info("PHY05_CASE","Reset and packet reacquisition",UVM_LOW)
    @(negedge vif.clk); vif.rst_n=0; repeat(20) @(negedge vif.clk);
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0)
      `uvm_error("PHY05_RESET","Unexpected RX activity after reset")
    clean_recovery();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_random_timing_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_random_timing_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task idle_glitch();
    logic [1:0] idle,k; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    k=usb_model::symbol(vif.speed,0);
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k;
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4*cpb+16) @(negedge vif.clk);
  endtask

  task characterize_invalid_rate(int speed, int sign);
    usb_packet p; logic [1:0] bits[$]; real ppm,period_ps; int cpb;
    if(vif.speed != speed_t'(speed) || vif.phy_speed != speed_t'(speed)) configure_speed(speed);
    cpb=usb_model::clocks_per_bit(vif.speed);
    ppm=sign*((speed==0)?30000.0:((speed==1)?5000.0:10000.0));
    period_ps=2083.333333*cpb*(1.0+ppm/1000000.0);
    p=packet(8'h55,16); usb_model::encode(p,bits);
    observe_begin(); drive_symbols(bits,period_ps,0.0,700.0); observe_end();
    `uvm_info("PHY19_INVALID",$sformatf("speed=%0d ppm=%0f bytes=%0d error=%0b; characterization only",speed,ppm,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=50,choice,phase_index,ppm_choice,jitter_choice,len,pattern;
    int speed_hits[3],phase_hits[3][8],glitch_count;
    real ppm,jitter_ps,phase_ps;
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY19_COUNT","PACKETS must be positive")
    foreach(speed_hits[i]) speed_hits[i]=0;
    foreach(phase_hits[i,j]) phase_hits[i][j]=0;
    glitch_count=0;
    repeat(n) begin
      choice=$urandom_range(2,0);
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY19_SPEED","Speed changed while a path was active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      speed_hits[choice]++;
      phase_index=$urandom_range(7,0); phase_hits[choice][phase_index]++;
      ppm_choice=$urandom_range(2,0); jitter_choice=$urandom_range(1,0);
      case(ppm_choice) 0:ppm=-250.0; 1:ppm=0.0; default:ppm=250.0; endcase
      jitter_ps=(jitter_choice==0)?0.0:20.0;
      phase_ps=phase_index*250.0;
      if($urandom_range(3,0)==0) begin idle_glitch(); glitch_count++; end
      len=(choice==0)?$urandom_range(8,1):$urandom_range(64,1);
      pattern=$urandom_range(4,0);
      p=usb_packet_builder::data0(vif.speed,len,pattern);
      `uvm_info("PHY19_CASE",$sformatf("speed=%0d bytes=%0d phase_ps=%0f ppm=%0f jitter_ps=%0f",choice,p.data.size(),phase_ps,ppm,jitter_ps),UVM_MEDIUM)
      // Valid cases are committed to the scoreboard before pin stimulus.
      // Missing RX at any speed, including HS, remains a failure.
      timed_packet(p,ppm,jitter_ps,phase_ps);
    end
    for(int speed=0;speed<3;speed++) begin
      `uvm_info("PHY19_COUNT",$sformatf("speed=%0d packets=%0d",speed,speed_hits[speed]),UVM_LOW)
      for(int k=0;k<8;k++)
        `uvm_info("PHY19_PHASE",$sformatf("speed=%0d phase=%0d count=%0d",speed,k,phase_hits[speed][k]),UVM_LOW)
      if(n>=30 && speed_hits[speed]==0)
        `uvm_error("PHY19_COVER",$sformatf("No nominal packets at speed=%0d",speed))
    end
    `uvm_info("PHY19_GLITCH",$sformatf("idle input glitches=%0d",glitch_count),UVM_LOW)
    for(int speed=0;speed<3;speed++) begin
      characterize_invalid_rate(speed,-1);
      characterize_invalid_rate(speed,1);
    end
    `uvm_warning("PHY19_SCOPE","No external CDR enable or lock indication exists at phy_top; complete jitter-mask and lock/loss coverage remains open")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_encoding_error_test extends usb_phy_rx_stuff_align_test;
  `uvm_component_utils(usb_phy_rx_encoding_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task inject_broken_sync(int position);
    logic [1:0] bits[$]; int alternating;
    // Break at three qualified but incomplete SYNC lengths. The supported
    // minimum is longer in HS than in LS/FS.
    alternating=(vif.speed==HS)?(5+2*position):(5+position);
    for(int i=0;i<alternating;i++)
      bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
    bits.push_back(2'b00);
    `uvm_info("PHY26_SYNC",$sformatf("speed=%0d position=%0d alternating symbols=%0d",vif.speed,position,alternating),UVM_LOW)
    fault_cg.sample(int'(vif.speed),0,position);
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_sync)
      `uvm_error("PHY26_SYNC","Qualified broken SYNC did not report rx_sync_err")
    if(env.sie.mon.saw_active || env.sie.mon.fault_bytes.size()!=0)
      `uvm_error("PHY26_GHOST","Broken SYNC generated RX packet activity")
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY26_CASE","Legal stuffing boundaries",UVM_LOW)
    valid_boundary_packets();
    for(int position=0;position<3;position++) begin
      `uvm_info("PHY26_CASE",$sformatf("Encoding fault position=%0d",position),UVM_LOW)
      inject_broken_sync(position);
      inject_stuff_fault(position);
      inject_partial_byte(position);
    end
    if(vif.speed!=HS) begin
      `uvm_info("PHY26_CASE","LS/FS dribble",UVM_LOW)
      check_fsls_dribble();
    end
    phase.drop_objection(this);
  endtask
endclass
class usb_phy_rx_line_reset_error_test extends usb_phy_rx_eop_line_fault_test;
  `uvm_component_utils(usb_phy_rx_line_reset_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_reset_or_idle();
    logic [1:0] idle; bit saw_reset; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    saw_reset=0;
    if(vif.speed==HS) begin
      // HS idle SE0 alone is not the LS/FS reset indication.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(4000) begin @(negedge vif.clk); if(vif.rx_bus_reset!==1'b0) saw_reset=1; end
      if(saw_reset) `uvm_error("PHY27_HS_IDLE","HS idle asserted or made bus-reset status unknown")
      clean_recovery();
    end else begin
      // Use margin around the detector threshold because CDR and SIE add latency.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(800) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      {vif.analog_dp,vif.analog_dm}=idle;
      repeat(3*cpb+32) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      if(saw_reset || vif.rx_bus_reset!==1'b0) `uvm_error("PHY27_EARLY","Short SE0 asserted reset status")
      clean_recovery(); saw_reset=0;
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(2400) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      if(!saw_reset || vif.rx_bus_reset!==1'b1) `uvm_error("PHY27_RESET","Long SE0 did not assert reset status")
      {vif.analog_dp,vif.analog_dm}=idle;
      repeat(3*cpb+32) @(negedge vif.clk);
      if(vif.rx_bus_reset!==1'b0) `uvm_error("PHY27_CLEAR","Reset status did not clear after idle")
      clean_recovery();
    end
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY27_CASE","Normal EOP, fault positions and recovery",UVM_LOW)
    if(vif.speed==HS) check_normal_eop(0); else check_normal_eop(2);
    // Inherited PHY-09 helper sends the remainder of the packet and checks
    // status, bounded idle and a clean recovery packet after each injection.
    for(int position=0;position<3;position++) begin
      check_fault(0,position); // SE1
      check_fault(2,position); // stuck symbol
    end
    check_fault(1,0); // missing EOP
    if(vif.speed!=HS) check_fault(3,0); // SE0-to-K malformed EOP
    `uvm_info("PHY27_CASE","Reset or HS idle and recovery",UVM_LOW)
    check_reset_or_idle();
    phase.drop_objection(this);
  endtask
endclass
class usb_phy_rx_buffer_error_test extends usb_phy_rx_elastic_overflow_test;
  `uvm_component_utils(usb_phy_rx_buffer_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task delayed_overflow(int offset_bytes, int length);
    usb_packet p; logic [1:0] bits[$]; int cpb,sync_len,delay_clks;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    p=packet(8'h00,length);
    // Distinct deterministic byte values make reordering observable.
    foreach(p.data[i]) p.data[i]=byte'((i*73+29)&8'hff);
    usb_model::encode(p,bits);
    delay_clks=(sync_len+8*offset_bytes)*cpb;
    `uvm_info("PHY28_CASE",$sformatf("speed=%0d bytes=%0d stall_after_approx_bytes=%0d",vif.speed,length,offset_bytes),UVM_LOW)
    fault_cg.sample(int'(vif.speed),4,(offset_bytes<2)?0:((offset_bytes<4)?1:2));
    observe_begin();
    fork
      drive_symbols(bits,2083.333333*cpb);
      begin
        repeat(delay_clks) @(negedge vif.clk);
        vif.sie_gate=0;
      end
    join
    repeat(4000) @(negedge vif.clk);
    vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY28_STATUS","Expected overflow cause and aggregate RX error")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY28_DROP",$sformatf("Expected nonempty truncated data: sent=%0d observed=%0d",p.data.size(),env.sie.mon.fault_bytes.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++)
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY28_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY28_END","RX remained active after buffer drain")
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0)
      `uvm_error("PHY28_STALE","Overflow status did not clear for the next packet")
  endtask

  task run_phase(uvm_phase phase);
    int cases=5,offset,length;
    phase.raise_objection(this); initialize();
    if($value$plusargs("BUFFER_CASES=%d",cases)) begin end
    if(cases<1) `uvm_fatal("PHY28_COUNT","BUFFER_CASES must be positive")
    for(int i=0;i<cases;i++) begin
      // Short packets advance FIFO pointers between fault cases.
      for(int k=0;k<5;k++) send_rx(packet(byte'(i+k),3));
      offset=i%5; length=$urandom_range(64,48);
      repeat($urandom_range(7,0)) @(negedge vif.clk);
      delayed_overflow(offset,length);
    end
    // Reuse the working PHY-13 case for overflow and line error together.
    overflow_case(64,1);
    `uvm_info("PHY28_SUMMARY",$sformatf("speed=%0d delayed-stall cases=%0d plus simultaneous line-error case",vif.speed,cases),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_reset_inflight_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_reset_inflight_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task reset_during_tx(int symbol_offset, byte unsigned value=0, int reset_phase=-1);
    int watchdog, cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); vif.diag_mode=1;
    @(negedge vif.clk); vif.sie_data=value; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    watchdog=0;
    do begin @(posedge vif.clk); watchdog++;
      if(watchdog>500000) `uvm_fatal("HANDSHAKE_TIMEOUT","reset preamble not accepted")
    end while (!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    watchdog=0;
    while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); watchdog++;
      if(watchdog>500000) `uvm_fatal("TX_TIMEOUT","packet did not start")
    end
    repeat(symbol_offset*cpb) @(negedge vif.clk);
    if(reset_phase>=0) while((vif.cycle_count%8)!=reset_phase) @(negedge vif.clk);
    vif.rst_n=0; repeat(10) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0) `uvm_error("RESET_TX","TX enable failed to clear in reset")
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_tx(packet(8'h3c));
  endtask
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    reset_during_tx(1); reset_during_tx(sync_len+2); reset_during_tx(sync_len+8);
    reset_during_tx(sync_len+8,8'hfc); // sixth trailing one inserts a stuffed bit
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_sie_contract_violation_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_sie_contract_violation_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task one_violation(int kind);
    int guard, before_count;
    vif.diag_mode=1;
    // Start a one-byte packet so a second SOP will stall while it transmits.
    @(negedge vif.clk); vif.sie_data=8'h00; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    guard=0;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("HANDSHAKE_TIMEOUT","opening byte not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("TX_TIMEOUT","opening packet did not start")
    end
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h12; vif.sie_sop=1; vif.sie_eop=1;
    guard=0;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("STALL_TIMEOUT","no enabled stalled edge observed")
    end while(!(vif.sie_clk_en && !vif.sie_ready));
    before_count=vif.sie_violation_count;
    @(negedge vif.clk);
    case(kind)
      0:vif.sie_valid=0;
      1:vif.sie_data=8'h34;
      2:vif.sie_sop=0;
      3:vif.sie_eop=0;
      4:vif.sie_data=8'hxx;
    endcase
    repeat(4) @(negedge vif.clk);
    if(vif.sie_violation_count<=before_count)
      `uvm_error("SIE_MATRIX",$sformatf("violation case %0d was not detected",kind))
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0; vif.sie_data=0;
    repeat(100*usb_model::clocks_per_bit(vif.speed)+100) @(negedge vif.clk);
    if(vif.tx_valid!==0) `uvm_error("SIE_HANG","TX remains active after violated handshake")
    vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(40) @(negedge vif.clk); configure_speed(int'(vif.speed)); send_tx(packet(8'h5a));
  endtask

  task push_raw(byte unsigned value,bit sop,bit eop);
    int guard=0;
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=value; vif.sie_sop=sop; vif.sie_eop=eop;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("DOUBLE_SOP_TIMEOUT","raw SIE byte was not acknowledged")
    end while(!(vif.sie_clk_en && vif.sie_ready));
  endtask

  task check_no_sop();

    bit saw_tx; int cpb;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); saw_tx=0;
    fork
      begin
        int guard=0;
        @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h33; vif.sie_sop=0; vif.sie_eop=0;
        do begin @(posedge vif.clk); guard++;
          if(guard>500000) `uvm_fatal("NON_SOP_TIMEOUT","non-SOP byte was not acknowledged")
        end while(!(vif.sie_clk_en && vif.sie_ready));
        @(negedge vif.clk); vif.sie_valid=0;
      end
      begin
        repeat(40*cpb+100) begin
          @(negedge vif.clk); if(vif.tx_valid===1'b1) saw_tx=1;
        end
      end
    join
    if(saw_tx) `uvm_error("NON_SOP","non-SOP idle head generated a packet")
    vif.diag_mode=0; send_tx(packet(8'ha5));
    
  endtask

  task check_underrun();

    logic [1:0] samples[$], symbols[$]; bit observed_underrun,finished;
    int cpb, guard, expected_len, eop_start;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); observed_underrun=0; finished=0;
    fork
      begin
        guard=0;
        while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); guard++;
          if(guard>500000) `uvm_fatal("UNDERRUN_TIMEOUT","TX did not start")
        end
        while(vif.tx_valid===1'b1) begin
          samples.push_back({vif.dp,vif.dm}); @(negedge vif.clk);
          if(samples.size()>500000) `uvm_fatal("UNDERRUN_TIMEOUT","TX failed to end")
        end
        finished=1;
      end
      begin
        @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=0; vif.sie_sop=1; vif.sie_eop=0;
        begin
          int accept_guard=0;
          do begin @(posedge vif.clk); accept_guard++;
            if(accept_guard>500000) `uvm_fatal("UNDERRUN_TIMEOUT","initial byte was not accepted")
          end while(!(vif.sie_clk_en && vif.sie_ready));
        end
        @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0;
      end
      begin
        while(!finished) begin @(posedge vif.clk); if(vif.tx_underrun) observed_underrun=1; end
      end
    join
    if(!observed_underrun) `uvm_error("UNDERRUN","internal underrun pulse was not observed")
    if(samples.size()%cpb) `uvm_error("UNDERRUN_WIDTH","partial symbol in abort frame")
    for(int i=0;i+cpb<=samples.size();i+=cpb) begin
      for(int k=1;k<cpb;k++) if(samples[i+k]!==samples[i])
        `uvm_error("UNDERRUN_SYMBOL","symbol changed within bit time")
      symbols.push_back(samples[i]);
    end
    expected_len=(vif.speed==HS)?48:27;
    if(symbols.size()!=expected_len)
      `uvm_error("UNDERRUN_LENGTH",$sformatf("got %0d symbols expected %0d",symbols.size(),expected_len))
    else if(vif.speed==HS) begin
      eop_start=symbols.size()-8;
      if(symbols[eop_start]===symbols[eop_start-1]) `uvm_error("UNDERRUN_HS_EOP","no initial EOP transition")
      for(int i=eop_start+1;i<symbols.size();i++)
        if(symbols[i]!==symbols[eop_start]) `uvm_error("UNDERRUN_HS_EOP","HS EOP not held")
    end else begin
      eop_start=symbols.size()-3;
      if(symbols[eop_start]!==2'b00 || symbols[eop_start+1]!==2'b00 ||
         symbols[eop_start+2]!==usb_model::symbol(vif.speed,1))
        `uvm_error("UNDERRUN_EOP","invalid LS/FS EOP after abort")
      for(int i=eop_start-8;i<eop_start;i++)
        if(symbols[i]!==symbols[eop_start-9]) `uvm_error("UNDERRUN_ABORT","expected eight unstuffed ones")
    end
    repeat(100) @(negedge vif.clk); vif.diag_mode=0; send_tx(packet(8'h5a));
    
  endtask

  task check_unexpected_sop();

    bit done; int underruns,cpb;
     cpb=usb_model::clocks_per_bit(vif.speed);
    vif.diag_mode=1; done=0; underruns=0;
    fork
      begin while(!done) begin @(posedge vif.clk); if(vif.tx_underrun) underruns++; end end
    join_none
    push_raw(8'h00,1,0); // first packet intentionally lacks EOP
    push_raw(8'h55,1,1); // a new SOP interrupts the preceding packet
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    repeat(150*cpb+100) @(negedge vif.clk); done=1;
    if(underruns<1) `uvm_error("DOUBLE_SOP","missing underrun when a new SOP cuts short the packet")
    if(vif.tx_valid!==0) `uvm_error("DOUBLE_SOP","TX remained active beyond watchdog")
    vif.diag_mode=0; send_tx(packet(8'h5a)); 
  endtask

  task characterize_ready_dependent();

    int transfers=0; bit saw_unknown=0;
     vif.diag_mode=1;
    // Illegal source intentionally waits for ready before asserting valid.
    // The architecture warns that this may deadlock; it does not mandate a
    // particular DUT response. Record the outcome and verify reset recovery.
    @(negedge vif.clk); vif.sie_data=8'h55; vif.sie_sop=1; vif.sie_eop=1;
    repeat(400) begin
      @(negedge vif.clk);
      if($isunknown(vif.sie_ready)) begin saw_unknown=1; vif.sie_valid=0; end
      else vif.sie_valid=vif.sie_ready;
      @(posedge vif.clk); if(vif.sie_clk_en && vif.sie_valid && vif.sie_ready) transfers++;
    end
    `uvm_info("READY_DEPENDENT",$sformatf("out-of-contract response: transfers=%0d ready_unknown=%0b",transfers,saw_unknown),UVM_LOW)
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(40) @(negedge vif.clk); configure_speed(int'(vif.speed));
    send_tx(packet(8'h5a)); 
  endtask

  task characterize_held_valid();

    int transfers,guard,cpb;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); transfers=0; guard=0;
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h55; vif.sie_sop=1; vif.sie_eop=1;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("HELD_VALID_TIMEOUT","first packet not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    // Keeping VALID and the same item after a handshake may be interpreted as
    // another item. Characterize acceptance; do not assume deduplication.
    repeat(32) begin @(posedge vif.clk); if(vif.sie_clk_en && vif.sie_ready) transfers++; end
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    repeat(150*cpb+100) @(negedge vif.clk);
    if(vif.tx_valid!==0) `uvm_error("HELD_VALID_HANG","TX did not return to idle")
    `uvm_info("HELD_VALID",$sformatf("extra enabled handshakes while valid held=%0d",transfers),UVM_LOW)
    vif.diag_mode=0; send_tx(packet(8'h5a)); 
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    // 0=drop valid, 1=data change, 2=SOP change, 3=EOP change,
    // 4=X data while stalled. The existing SIE monitor counts violations.
    for(int kind=0;kind<5;kind++) begin
      `uvm_info("PHY33_STALL",$sformatf("Stall-violation kind=%0d",kind),UVM_LOW)
      one_violation(kind);
    end
    `uvm_info("PHY33_CASE","Idle non-SOP and unexpected SOP",UVM_LOW)
    check_no_sop(); check_unexpected_sop();
    `uvm_info("PHY33_CASE","Missing EOP / next-byte underrun",UVM_LOW)
    check_underrun();
    `uvm_info("PHY33_CASE","Ready-dependent valid and valid held after EOP",UVM_LOW)
    characterize_ready_dependent(); characterize_held_valid();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_random_fault_recovery_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_random_fault_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_fault(int kind, int position, int length);
    usb_packet p; logic [1:0] bits[$], previous, held;
    int sync_len,eop_len,index,ones,choice,candidates[$],coverage_kind;
    sync_len=(vif.speed==HS)?32:8;
    eop_len=(vif.speed==HS)?8:3;
    bits.delete(); coverage_kind=-1;
    if(kind==0) begin
      // Five alternating symbols followed by SE0: qualified broken SYNC.
      for(int i=0;i<5;i++) bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
      bits.push_back(2'b00); coverage_kind=0;
    end else begin
      p=packet((kind==2)?8'hff:8'h00,length);
      usb_model::encode(p,bits);
      case(position)
        0:index=sync_len+4;
        1:index=sync_len+(length*4);
        default:index=sync_len+(length*8)-8;
      endcase
      case(kind)
        1:begin bits[index]=2'b11; coverage_kind=1; end // SE1
        2:begin // remove a stuffed-zero transition
          ones=1; previous=bits[sync_len-1]; candidates.delete();
          for(int i=sync_len;i<bits.size()-eop_len;i++) begin
            if(ones==6) begin
              if(bits[i]===previous) `uvm_fatal("PHY18_SETUP","Missing nominal stuffed transition")
              candidates.push_back(i); ones=0; previous=bits[i];
            end else begin
              if(bits[i]===previous) ones++; else ones=0;
              previous=bits[i];
            end
          end
          if(candidates.size()<3) `uvm_fatal("PHY18_SETUP","Insufficient stuff positions")
          case(position)
            0:choice=candidates[0];
            1:choice=candidates[candidates.size()/2];
            default:choice=candidates[candidates.size()-1];
          endcase
          bits[choice]=bits[choice-1]; coverage_kind=2;
        end
        3:repeat(eop_len) void'(bits.pop_back()); // missing EOP
        4:begin bits.delete(index); coverage_kind=3; end // partial byte
        5:bits[bits.size()-1]=usb_model::symbol(vif.speed,0); // LS/FS bad EOP
        6:begin // stuck differential symbol
          held=bits[index-1];
          for(int i=index;i<index+20 && i<bits.size()-eop_len;i++) bits[i]=held;
        end
        default:`uvm_fatal("PHY18_SETUP","Invalid fault kind")
      endcase
    end
    `uvm_info("PHY18_CASE",$sformatf("speed=%0d fault=%0d position=%0d bytes=%0d",vif.speed,kind,position,length),UVM_LOW)
    if(coverage_kind>=0) fault_cg.sample(int'(vif.speed),coverage_kind,position);
    observe_begin();
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    // Missing EOP can require a speed-dependent idle interval to finish
    // abort/drain. Match the directed missing-EOP test's additional 60 bit
    // times before switching off fault observation and sending recovery.
    if(kind==3) begin
      `uvm_info("PHY18_IDLE_WAIT", $sformatf("Missing EOP: waiting 60 bit times at speed=%0d before recovery", vif.speed), UVM_LOW)
      repeat(60*usb_model::clocks_per_bit(vif.speed)) @(negedge vif.clk);
    end
    observe_end();
    if(vif.rx_active!==1'b0 || env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY18_GHOST","Fault produced extra RX activity or did not return to idle")
    if(kind==0 && (!env.sie.mon.saw_sync || env.sie.mon.fault_bytes.size()!=0))
      `uvm_error("PHY18_SYNC","Broken SYNC did not report sync error or generated bytes")
    if((kind==1 || kind==5) && !env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY18_LINE","Expected line or aggregate error missing")
    if((kind==2 || kind==6) && vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("PHY18_STUFF","Expected LS/FS stuff error missing")
    if(kind==2 && vif.speed==HS && !env.sie.mon.saw_active)
      `uvm_error("PHY18_HS_EOP","HS early-EOP fault did not produce RX activity")
    if(kind==4 && !env.sie.mon.saw_align)
      `uvm_error("PHY18_ALIGN","Partial-byte fault did not report alignment status")
    // No specific error flag is required for missing EOP or HS stuck run;
    // next clean packet is always expected and checked by the scoreboard.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=20,kind,position,length,choice; int hits[3][7];
    phase.raise_objection(this); initialize();
    if($value$plusargs("FAULTS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY18_COUNT","FAULTS must be positive")
    foreach(hits[i,j]) hits[i][j]=0;
    // The device capability is fixed per run. Run separate USB_SPEED
    // configurations; initialize() negotiates HS for an HS-capable device.
    choice=int'(vif.speed);
    repeat(n) begin
      if(vif.speed !== speed_t'(choice))
        `uvm_fatal("PHY18_CAPABILITY", "Device speed capability changed during the run")
      if(vif.phy_speed !== speed_t'(choice))
        `uvm_fatal("PHY18_OPERATING_SPEED", $sformatf("Expected operating speed %0d, observed %0d", choice, vif.phy_speed))
      kind=$urandom_range(6,0);
      if(choice==2 && kind==5) kind=6; // LS/FS SE0-to-K is not an HS EOP.
      position=$urandom_range(2,0); length=$urandom_range(24,8);
      hits[choice][kind]++;
      run_fault(kind,position,length);
    end
    for(int kind=0;kind<7;kind++)
      `uvm_info("PHY18_COVER",$sformatf("speed=%0d fault=%0d cases=%0d",choice,kind,hits[choice][kind]),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_elastic_random_stress_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_elastic_random_stress_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task select_idle_speed(int speed);
    if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
      `uvm_error("PHY20_SPEED","Speed changed while a path was active")
    if(vif.speed != speed_t'(speed) || vif.phy_speed != speed_t'(speed)) configure_speed(speed);
  endtask

  task normal_flow(int offset, int delay_clks, int hold_clks, int length, int pattern);
    usb_packet p; int before_n;
    while((vif.cycle_count%8)!=offset) @(negedge vif.clk);
    p=usb_packet_builder::data0(vif.speed,length,pattern);
    before_n=env.scb.rx_observed.size();
    `uvm_info("PHY20_FLOW",$sformatf("speed=%0d payload=%0d phase=%0d stall_delay=%0d stall=%0d",vif.speed,length,offset,delay_clks,hold_clks),UVM_MEDIUM)
    fork
      send_rx(p);
      begin
        repeat(delay_clks) @(negedge vif.clk);
        vif.sie_gate=0;
        repeat(hold_clks) @(negedge vif.clk);
        vif.sie_gate=1;
      end
    join
    if(env.scb.rx_observed.size()!=before_n+1)
      `uvm_error("PHY20_MISSING","Expected nominal RX packet was not observed")
  endtask

  task forced_overflow(int length);
    usb_packet p; logic [1:0] bits[$];
    // Deliberately overlong negative stimulus forces the default buffer full
    // even at LS. This is not classified as a legal LS protocol packet.
    p=packet(8'h00,length); usb_model::encode(p,bits);
    fault_cg.sample(int'(vif.speed),4,1);
    observe_begin(); @(negedge vif.clk); vif.sie_gate=0;
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk); vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY20_OVERFLOW","Expected overflow cause and aggregate RxError")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY20_DROP",$sformatf("Expected a nonempty truncated packet; source=%0d received=%0d",p.data.size(),env.sie.mon.fault_bytes.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++)
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY20_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    if(vif.rx_active!==1'b0) `uvm_error("PHY20_END","RX remained active after overflow drain")
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0) `uvm_error("PHY20_STALE","Overflow flag did not clear for next packet")
  endtask

  task run_phase(uvm_phase phase);
    int n=20,capability,offset,delay_clks,hold_clks,length,pattern;
    int normal_hits,overflow_hits;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY20_COUNT","PACKETS must be positive")
    capability=int'(vif.speed); normal_hits=0; overflow_hits=0;
    if(vif.phy_speed !== speed_t'(capability))
      `uvm_fatal("PHY20_SETUP","Operating speed does not match selected capability")
    // Exercise initial packet flow and one directed overflow in this fixed
    // capability. HS enters through initialize()'s reset/chirp handshake.
    for(int k=0;k<4;k++) send_rx(packet(byte'(k),3));
    forced_overflow($urandom_range(64,32)); overflow_hits++;
    repeat(n) begin
      if(vif.speed !== speed_t'(capability) || vif.phy_speed !== speed_t'(capability))
        `uvm_fatal("PHY20_CAPABILITY",$sformatf("Expected fixed capability=%0d, observed capability=%0d active=%0d",capability,vif.speed,vif.phy_speed))
      if($urandom_range(3,0)==0) begin
        forced_overflow($urandom_range(64,32)); overflow_hits++;
      end else begin
        offset=$urandom_range(7,0); delay_clks=$urandom_range(100,20);
        hold_clks=$urandom_range(40,8);
        length=(capability==0)?$urandom_range(8,1):$urandom_range(32,1);
        pattern=$urandom_range(4,0);
        normal_flow(offset,delay_clks,hold_clks,length,pattern); normal_hits++;
      end
    end
    `uvm_info("PHY20_COUNT",$sformatf("speed=%0d normal=%0d overflow=%0d",capability,normal_hits,overflow_hits),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_mixed_path_random_regression_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_mixed_path_random_regression_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task inject_rx_fault();
    usb_packet p; logic [1:0] bits[$]; int index;
    p=packet(8'h00,8); usb_model::encode(p,bits);
    index=((vif.speed==HS)?32:8)+20; bits[index]=2'b11;
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY21_LINE","Injected SE1 did not report a line or aggregate error")
    if(vif.rx_active!==1'b0 || env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY21_GHOST","Faulted RX did not return cleanly to idle")
    // Demonstrate fault isolation and recovery in both paths.
    send_tx(packet(8'h55,3)); clean_recovery();
  endtask

  task reset_tx_inflight();
    int guard,cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); vif.diag_mode=1;
    @(negedge vif.clk); vif.sie_data=8'h00; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    guard=0;
    do begin
      @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY21_TX_TIMEOUT","Reset packet was not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid!==1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY21_TX_TIMEOUT","TX did not start")
    end
    repeat(2*cpb) @(negedge vif.clk);
    vif.rst_n=0; repeat(20) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0) `uvm_error("PHY21_RESET_TX","TX did not release during reset")
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_tx(packet(8'h3c,2));
  endtask

  task reset_rx_inflight();
    usb_packet p; logic [1:0] bits[$],idle; int cpb,sync_len;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    p=packet(8'h55,8); usb_model::encode(p,bits); vif.diag_mode=1;
    @(negedge vif.clk);
    for(int i=0;i<sync_len+24 && i<bits.size();i++) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb) @(negedge vif.clk);
    end
    vif.rst_n=0; {vif.analog_dp,vif.analog_dm}=idle;
    repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(4000) @(negedge vif.clk); vif.diag_mode=0;
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0)
      `uvm_error("PHY21_RESET_RX","RX remained active after reset and idle")
    configure_speed(int'(vif.speed));
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=30,choice,operation,length,pattern; int hits[3][5]; usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY21_COUNT","PACKETS must be positive")
    foreach(hits[i,j]) hits[i][j]=0;
    // Capability is fixed for the entire run. Exercise LS, FS and HS in
    // separate +USB_SPEED runs; initialize() performs HS negotiation.
    choice=int'(vif.speed);
    repeat(n) begin
      if(vif.speed !== speed_t'(choice))
        `uvm_fatal("PHY21_CAPABILITY", "Device speed capability changed during the run")
      if(vif.phy_speed !== speed_t'(choice))
        `uvm_fatal("PHY21_OPERATING_SPEED", $sformatf("Expected operating speed %0d, observed %0d", choice, vif.phy_speed))
      operation=$urandom_range(4,0); hits[choice][operation]++;
      length=(choice==0)?$urandom_range(8,1):$urandom_range(32,1);
      pattern=$urandom_range(4,0);
      `uvm_info("PHY21_CASE",$sformatf("speed=%0d operation=%0d length=%0d",choice,operation,length),UVM_MEDIUM)
      case(operation)
        0:begin p=usb_packet_builder::data0(vif.speed,length,pattern); send_tx(p); end
        1:begin p=usb_packet_builder::data0(vif.speed,length,pattern); send_rx(p); end
        2:inject_rx_fault();
        3:reset_tx_inflight();
        4:reset_rx_inflight();
      endcase
    end
    for(int op=0;op<5;op++) begin
      `uvm_info("PHY21_COUNT",$sformatf("speed=%0d operation=%0d count=%0d",choice,op,hits[choice][op]),UVM_LOW)
      if(n>=200 && hits[choice][op]==0)
        `uvm_error("PHY21_COVER",$sformatf("No cases for speed=%0d operation=%0d",choice,op))
    end
    phase.drop_objection(this);
  endtask
endclass

// Device-control test classes.
// REQ-031: HS-capable device reset/chirp and fallback checks.
class usb_phy_hs_reset_chirp_gap_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_hs_reset_chirp_gap_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  // kind: 0=no hub response, 1=incomplete K-J-K,
  // 2=six short states, 3=wrong order, 4=late valid sequence.
  task invalid_hub_case(int kind);
    int guard, k_cycles, nstates;
    bit saw_bus_reset, bus_idle_bad;
    usb_packet p;

    `uvm_info("CHIRP_GAP_CASE",$sformatf("invalid hub case=%0d",kind),UVM_LOW)
    bus_idle_bad=0;
    vif.diag_mode=1;
    env.sie.mon.fault_mode=1;
    @(negedge vif.clk);
    vif.rst_n=0; vif.connect_en=0; vif.hs_squelch=1;
    {vif.analog_dp,vif.analog_dm}=2'b10;
    repeat(24) begin
      @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0) bus_idle_bad=1;
    end
    vif.rst_n=1; vif.connect_en=1;
    repeat(120) @(negedge vif.clk);
    if (vif.phy_speed !== FS || vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0)
      `uvm_error("CHIRP_GAP_ATTACH","HS-capable device did not initially attach at FS")

    // Start reset at the FS receiver. A short 1 us SE0 must not
    // produce a qualified device chirp.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    saw_bus_reset=0;
    for(int i=0;i<480;i++) begin
      @(negedge vif.clk);
      if(vif.chirp_k_en === 1'b1)
        `uvm_error("CHIRP_GAP_EARLY","Device chirp started during the first 1 us of SE0")
      if(vif.rx_bus_reset === 1'b1) saw_bus_reset=1;
      if(vif.bus_idle !== 1'b0) bus_idle_bad=1;
    end
    guard=0;
    while(vif.chirp_k_en !== 1'b1 && guard<480*20) begin
      @(negedge vif.clk); guard++;
      if(vif.rx_bus_reset === 1'b1) saw_bus_reset=1;
      if(vif.bus_idle !== 1'b0) bus_idle_bad=1;
    end
    if(vif.chirp_k_en !== 1'b1)
      `uvm_fatal("CHIRP_GAP_START","Qualified SE0 did not start device chirp")

    k_cycles=0;
    while(vif.chirp_k_en === 1'b1 && k_cycles<480*7100) begin
      @(negedge vif.clk); k_cycles++;
      if(vif.rx_bus_reset === 1'b1) saw_bus_reset=1;
      if(vif.bus_idle !== 1'b0) bus_idle_bad=1;
      // Allow registered outputs to settle at chirp entry.
      if(k_cycles>8 && vif.chirp_k_en === 1'b1 &&
         (vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b01))
        `uvm_error("CHIRP_GAP_DRIVE",$sformatf("Device K expected valid=1 dpdm=01, got valid=%b dpdm=%b",vif.tx_valid,{vif.dp,vif.dm}))
    end
    if(vif.chirp_k_en !== 1'b0)
      `uvm_fatal("CHIRP_GAP_END","Device chirp did not stop within timeout")
    if(k_cycles < 480*1000)
      `uvm_error("CHIRP_GAP_DURATION",$sformatf("Device K shorter than 1 ms: %0d PHY clocks",k_cycles))
    if(!saw_bus_reset)
      `uvm_error("CHIRP_GAP_RESET","rx_bus_reset was not observed during reset/chirp")
    `uvm_info("CHIRP_GAP_DEVICE",$sformatf("kind=%0d K clocks=%0d reset_seen=%0b",kind,k_cycles,saw_bus_reset),UVM_LOW)

    {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(480*5) begin
      @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0) bus_idle_bad=1;
    end
    if(kind==4) begin
      // Wait until the device has timed out to FS, then drive a full
      // K-J-K-J-K-J sequence without applying a new USB reset.
      {vif.analog_dp,vif.analog_dm}=2'b10;
      repeat(480*2100) @(negedge vif.clk);
      if(vif.phy_speed !== FS || vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
        `uvm_error("CHIRP_GAP_LATE_SETUP","Expected FS fallback before the late hub response")
      `uvm_info("CHIRP_GAP_LATE","Driving complete hub chirp after FS fallback",UVM_LOW)
    end
    nstates=(kind==1)?3:((kind==2 || kind==3 || kind==4)?6:0);
    if(nstates>0) vif.hs_squelch=0;
    for(int i=0;i<nstates;i++) begin
      if(kind==3) begin
        // K J J K J J: fewer than three complete K-J pairs,
        // including after the final return to J.
        case(i)
          0,3: {vif.analog_dp,vif.analog_dm}=2'b01;
          default: {vif.analog_dp,vif.analog_dm}=2'b10;
        endcase
      end else begin
        {vif.analog_dp,vif.analog_dm}=(i%2==0)?2'b01:2'b10;
      end
      if(kind==2) begin
        repeat(480) begin
          @(negedge vif.clk);
          if(vif.rx_bus_reset === 1'b1 && vif.bus_idle !== 1'b0) bus_idle_bad=1;
        end
      end else begin
        repeat(480*40) begin
          @(negedge vif.clk);
          if(vif.rx_bus_reset === 1'b1 && vif.bus_idle !== 1'b0) bus_idle_bad=1;
        end
      end
      if(vif.phy_speed === HS || vif.hs_term_en === 1'b1)
        `uvm_error("CHIRP_GAP_ACCEPT",$sformatf("Invalid sequence kind=%0d entered HS at state=%0d",kind,i))
    end
    vif.hs_squelch=1;
    {vif.analog_dp,vif.analog_dm}=2'b10;
    repeat(480*2100) @(negedge vif.clk);
    if(vif.phy_speed !== FS || vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("CHIRP_GAP_FALLBACK",$sformatf("kind=%0d speed=%0d pu=%b hs_term=%b",kind,vif.phy_speed,vif.pu_en,vif.hs_term_en))
    if(vif.rx_bus_reset !== 1'b0)
      `uvm_error("CHIRP_GAP_RESET_CLEAR","Bus reset remained asserted after fallback")
    if(bus_idle_bad)
      `uvm_error("BUS_IDLE_RESET_CHIRP",$sformatf("kind=%0d bus_idle was high or unknown during reset/chirp",kind))
    `uvm_info("BUS_IDLE_RESET_CHIRP",$sformatf("kind=%0d bus_idle violation=%0b",kind,bus_idle_bad),UVM_LOW)
    vif.diag_mode=0;
    env.sie.mon.fault_mode=0;
    // The capability remains HS, but the actual fallback speed is FS.
    p=packet(8'h5a,3); p.speed=FS;
    send_rx(p);
  endtask

  // HS idle reversion followed by SE0 (reset) or FS J (suspend).
  task check_hs_revert(bit reset_case);
    int idle_clocks, sample_clocks, guard;
    usb_packet p;

    configure_speed(2); // Reset and use the existing legal FS-to-HS chirp.
    if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1)
      `uvm_fatal("HS_REVERT_SETUP","Could not establish HS before idle test")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    vif.hs_squelch=0; // Explicit activity resets the HS idle counter.
    repeat(32) @(negedge vif.clk);
    vif.hs_squelch=1;
    idle_clocks=0;
    while(vif.hs_term_en === 1'b1 && idle_clocks<480*3200) begin
      @(negedge vif.clk); idle_clocks++;
    end
    if(vif.hs_term_en !== 1'b0)
      `uvm_fatal("HS_REVERT_TIMEOUT","HS termination did not turn off after idle")
    if(idle_clocks<480*3000 || idle_clocks>480*3125)
      `uvm_error("HS_REVERT_TIMING",$sformatf("HS idle to termination release: %0d clocks; expected 3.000 to 3.125 ms at 480 MHz",idle_clocks))
    if(vif.pu_en !== 1'b1)
      `uvm_error("HS_REVERT_PULLUP","FS pull-up control was not enabled during revert")
    `uvm_info("HS_REVERT_CASE",$sformatf("case=%s idle_clocks=%0d",reset_case?"SE0_RESET":"J_SUSPEND",idle_clocks),UVM_LOW)

    // Establish the line state immediately after reversion; the controller
    // samples it after its HS-to-FS sample interval.
    {vif.analog_dp,vif.analog_dm}=reset_case?2'b00:2'b10;
    sample_clocks=0;
    if(reset_case) begin
      while(vif.chirp_k_en !== 1'b1 && sample_clocks<480*900) begin
        @(negedge vif.clk); sample_clocks++;
      end
      if(vif.chirp_k_en !== 1'b1)
        `uvm_fatal("HS_REVERT_RESET","SE0 after HS revert did not start device Chirp K")
      repeat(32) @(negedge vif.clk);
      if(vif.rx_bus_reset !== 1'b1 || vif.suspended !== 1'b0)
        `uvm_error("HS_REVERT_RESET_STATUS",$sformatf("reset=%b suspended=%b",vif.rx_bus_reset,vif.suspended))
    end else begin
      while(vif.suspended !== 1'b1 && sample_clocks<480*900) begin
        @(negedge vif.clk); sample_clocks++;
      end
      if(vif.suspended !== 1'b1)
        `uvm_fatal("HS_REVERT_SUSPEND","J after HS revert did not enter suspend")
      if(vif.chirp_k_en !== 1'b0 || vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
        `uvm_error("HS_REVERT_SUSPEND_STATUS",$sformatf("chirp=%b hs_term=%b pullup=%b",vif.chirp_k_en,vif.hs_term_en,vif.pu_en))
    end
    if(sample_clocks<480*100 || sample_clocks>480*875)
      `uvm_error("HS_REVERT_SAMPLE",$sformatf("case=%0d sample latency=%0d clocks; expected 100 to 875 us at 480 MHz",reset_case,sample_clocks))
    `uvm_info("HS_REVERT_RESULT",$sformatf("case=%s sample_clocks=%0d",reset_case?"SE0_RESET":"J_SUSPEND",sample_clocks),UVM_LOW)

    if(reset_case) begin
      // Finish device chirp, then the hub provides a valid HS handshake.
      guard=0;
      while(vif.chirp_k_en === 1'b1 && guard<480*7100) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.chirp_k_en !== 1'b0)
        `uvm_fatal("HS_REVERT_CHIRP_END","Device Chirp K did not stop")
      {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(480*5) @(negedge vif.clk);
      vif.hs_squelch=0;
      for(int i=0;i<6;i++) begin
        {vif.analog_dp,vif.analog_dm}=(i%2==0)?2'b01:2'b10;
        repeat(480*40) @(negedge vif.clk);
      end
    end else begin
      // Host resume K, held for at least 20 ms, followed by HS idle.
      {vif.analog_dp,vif.analog_dm}=2'b01;
      repeat(480*20010) @(negedge vif.clk);
    end
    {vif.analog_dp,vif.analog_dm}=2'b00;
    vif.hs_squelch=1;
    guard=0;
    while((vif.phy_speed !== HS || vif.hs_term_en !== 1'b1) && guard<480*20) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1)
      `uvm_error("HS_REVERT_RECOVERY","HS did not return after handshake or host resume")
    repeat(100) @(negedge vif.clk);
    vif.diag_mode=0; env.sie.mon.fault_mode=0;
    p=packet(8'h96,3); p.speed=HS; send_rx(p);
  endtask


  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this);
    initialize();
    if(vif.speed !== HS)
      `uvm_fatal("CHIRP_GAP_SCOPE","Use USB_SPEED=2 for HS-capable device chirp checks")
    if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
      `uvm_error("CHIRP_GAP_HS","Legal reset/chirp initialization did not enter HS")
    p=packet(8'h35,3); send_rx(p);
    for(int kind=0;kind<5;kind++) invalid_hub_case(kind);
    check_hs_revert(1);
    check_hs_revert(0);
    `uvm_info("CHIRP_GAP_SUMMARY","Checked HS entry and five invalid or late hub chirp cases with FS recovery",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
// REQ-032: digital suspend, short-K rejection and host resume.
// Directed digital controller filter margins. The 1-us and 3-us hub-state
// stimuli exercise the implementation filter; USB hub chirp waveform timing
// compliance is a separate requirement.
class usb_phy_chirp_filter_margin_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_chirp_filter_margin_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_filter_case(int width_us, bit expect_hs);
    int guard;
    bit saw_early_hs;
    usb_packet p;

    // Configure HS capability while reset is asserted. Start from FS J.
    @(negedge vif.clk);
    vif.rst_n=0; vif.speed=HS; vif.connect_en=0; vif.hs_squelch=1;
    vif.wakeup_req=0; vif.test_mode_active=0; vif.test_sel=8'h00;
    vif.sie_gate=1; vif.diag_mode=1; env.sie.mon.fault_mode=1;
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    {vif.analog_dp,vif.analog_dm}=2'b10;
    repeat(24) @(negedge vif.clk);
    vif.rst_n=1; vif.connect_en=1;
    repeat(120) @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    guard=0;
    while(vif.chirp_k_en !== 1'b1 && guard<480*20) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.chirp_k_en !== 1'b1)
      `uvm_fatal("CHIRP_FILTER_START","Device chirp K did not start")
    guard=0;
    while(vif.chirp_k_en === 1'b1 && guard<480*1500) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.chirp_k_en !== 1'b0)
      `uvm_fatal("CHIRP_FILTER_END","Device chirp K did not finish")
    {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(480*5) @(negedge vif.clk);
    vif.hs_squelch=0;
    saw_early_hs=0;
    for(int symbol=0;symbol<6;symbol++) begin
      {vif.analog_dp,vif.analog_dm}=(symbol%2==0)?2'b01:2'b10;
      repeat(480*width_us) begin
        @(negedge vif.clk);
        if(symbol<5 && (vif.phy_speed === HS || vif.hs_term_en === 1'b1))
          saw_early_hs=1;
      end
    end
    if(saw_early_hs)
      `uvm_error("CHIRP_FILTER_EARLY",$sformatf("HS entered before the sixth state: width=%0d us",width_us))

    guard=0;
    if(expect_hs) begin
      while(vif.phy_speed !== HS && guard<480*20) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
        `uvm_error("CHIRP_FILTER_ACCEPT",$sformatf("Expected HS after %0d-us states: active=%0d term=%b pu=%b",width_us,vif.phy_speed,vif.hs_term_en,vif.pu_en))
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=1;
    end else begin
      // Preserve a differential state through the wait and require FS
      // fallback after the controller's documented chirp-wait timeout.
      {vif.analog_dp,vif.analog_dm}=2'b10;
      vif.hs_squelch=1;
      repeat(480*2100) @(negedge vif.clk);
      if(vif.phy_speed !== FS || vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
        `uvm_error("CHIRP_FILTER_REJECT",$sformatf("Expected FS after %0d-us states: active=%0d term=%b pu=%b",width_us,vif.phy_speed,vif.hs_term_en,vif.pu_en))
    end
    `uvm_info("CHIRP_FILTER_RESULT",$sformatf("state_width_us=%0d expect_hs=%0b speed=%0d term=%b",width_us,expect_hs,vif.phy_speed,vif.hs_term_en),UVM_LOW)
    // Score recovery only if the expected operating state was reached.
    if(vif.phy_speed === (expect_hs ? HS : FS)) begin
      repeat(4000) @(negedge vif.clk);
      vif.diag_mode=0; env.sie.mon.fault_mode=0;
      p=packet(8'h5a,3);
      if(expect_hs) p.speed=HS; else p.speed=FS;
      send_rx(p);
    end
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    run_filter_case(1,0);
    run_filter_case(3,1);
    run_filter_case(40,1);
    `uvm_info("CHIRP_FILTER_SUMMARY","Completed below-filter, above-filter, and nominal hub-state cases",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_suspend_resume_gap_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_suspend_resume_gap_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    logic [1:0] j_state, k_state;
    int idle_clocks, guard, restore_clocks;
    bit was_hs;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    was_hs=(vif.speed==HS);
    if(vif.phy_speed !== vif.speed)
      `uvm_fatal("SUSP_GAP_SETUP",$sformatf("capability=%0d active speed=%0d",vif.speed,vif.phy_speed))
    // A previously-HS link uses FS polarity during suspend/resume.
    if (was_hs) begin
      j_state=usb_model::symbol(FS,1);
      k_state=usb_model::symbol(FS,0);
    end else begin
      j_state=usb_model::symbol(vif.speed,1);
      k_state=usb_model::symbol(vif.speed,0);
    end
    vif.diag_mode=1;
    env.sie.mon.fault_mode=1;

    if(was_hs) begin
      // Explicit HS activity creates a fresh reference for the idle timer.
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=0;
      repeat(32) @(negedge vif.clk);
      vif.hs_squelch=1;
      idle_clocks=0;
      while(vif.hs_term_en === 1'b1 && idle_clocks<480*3200) begin
        @(negedge vif.clk); idle_clocks++;
      end
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("SUSP_GAP_REVERT","HS termination did not release after idle")
      if(idle_clocks<480*3000 || idle_clocks>480*3125)
        `uvm_error("SUSP_GAP_HS_IDLE",$sformatf("HS termination released after %0d clocks",idle_clocks))
      {vif.analog_dp,vif.analog_dm}=j_state;
      guard=0;
      while(vif.suspended !== 1'b1 && guard<480*900) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.suspended !== 1'b1)
        `uvm_fatal("SUSP_GAP_ENTRY","HS-origin J did not enter suspend")
      if(guard<480*100 || guard>480*875)
        `uvm_error("SUSP_GAP_SAMPLE",$sformatf("HS revert to suspend=%0d clocks",guard))
    end else begin
      // K activity clears the idle count; J begins the measured idle period.
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=k_state;
      repeat(480*4) @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=j_state;
      idle_clocks=0;
      while(vif.suspended !== 1'b1 && idle_clocks<480*3200) begin
        @(negedge vif.clk); idle_clocks++;
      end
      if(vif.suspended !== 1'b1)
        `uvm_fatal("SUSP_GAP_ENTRY","LS/FS idle did not enter suspend")
      if(idle_clocks<480*3000)
        `uvm_error("SUSP_GAP_EARLY",$sformatf("Suspend after %0d clocks from J",idle_clocks))
    end
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1 || vif.chirp_k_en !== 1'b0)
      `uvm_error("SUSP_GAP_OUTPUT",$sformatf("hs_term=%b pullup=%b chirp=%b",vif.hs_term_en,vif.pu_en,vif.chirp_k_en))
    `uvm_info("SUSP_GAP_ENTRY",$sformatf("speed=%0d idle_clocks=%0d suspended=%b",vif.speed,idle_clocks,vif.suspended),UVM_LOW)

    // One microsecond of K is shorter than the documented line filter.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    repeat(480) @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=j_state;
    repeat(480*5) @(negedge vif.clk);
    if(vif.suspended !== 1'b1 || vif.resume_k_en !== 1'b0)
      `uvm_error("SUSP_GAP_GLITCH","Short host K disturbed suspend or caused device K")
    `uvm_info("SUSP_GAP_GLITCH","Checked short K and return to J",UVM_LOW)

    // Hold host K for 20.01 ms. The peer, not the DUT, drives this K.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    repeat(480*20010) @(negedge vif.clk);
    if(vif.suspended !== 1'b0)
      `uvm_error("SUSP_GAP_HOST_K","Qualified host K did not leave suspend")
    if(vif.resume_k_en !== 1'b0)
      `uvm_error("SUSP_GAP_DEVICE_K","DUT drove remote-wakeup K during host resume")

    // End with SE0. Previously-HS links return to HS idle; LS/FS links
    // finish the low-speed-rate EOP with J.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    restore_clocks=0;
    if(was_hs) begin
      while(vif.hs_term_en !== 1'b1 && restore_clocks<640) begin
        @(negedge vif.clk); restore_clocks++;
      end
      if(vif.hs_term_en !== 1'b1)
        `uvm_error("SUSP_GAP_HS_RETURN","HS termination was not restored within two LS bit times")
      vif.hs_squelch=1;
    end else begin
      // Two LS bit times at 480 MHz: 640 clocks.
      repeat(640) @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=j_state;
    end
    guard=0;
    while((vif.phy_speed !== vif.speed || vif.suspended !== 1'b0) && guard<480*20) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.phy_speed !== vif.speed || vif.suspended !== 1'b0)
      `uvm_error("SUSP_GAP_RETURN",$sformatf("cap=%0d active=%0d suspended=%b",vif.speed,vif.phy_speed,vif.suspended))
    `uvm_info("SUSP_GAP_RESULT",$sformatf("speed=%0d hs_restore_clocks=%0d active_speed=%0d suspended=%b",vif.speed,restore_clocks,vif.phy_speed,vif.suspended),UVM_LOW)

    repeat(480*5) @(negedge vif.clk);
    vif.diag_mode=0;
    env.sie.mon.fault_mode=0;
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    phase.drop_objection(this);
  endtask
endclass
// REQ-033: digital connect controls and HS squelch observation.
class usb_phy_port_detect_gap_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_port_detect_gap_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    int guard, idle_clocks;
    bit hs_capable;

    phase.raise_objection(this);
    initialize();
    hs_capable=(vif.speed==HS);
    if(vif.phy_speed !== vif.speed)
      `uvm_fatal("PORT_SETUP",$sformatf("capability=%0d active=%0d",vif.speed,vif.phy_speed))
    if(hs_capable) begin
      if(vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
        `uvm_error("PORT_INITIAL_HS","Expected HS termination enabled and pull-up control disabled")
    end else if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1) begin
      `uvm_error("PORT_INITIAL_FSLS","Expected FS/LS pull-up control enabled and HS termination disabled")
    end
    `uvm_info("PORT_INITIAL",$sformatf("capability=%0d active=%0d pu=%b hs_term=%b",vif.speed,vif.phy_speed,vif.pu_en,vif.hs_term_en),UVM_LOW)

    p=packet(8'h35,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);

    // Disconnect while idle; do not infer analog impedance from dp/dm.
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    @(negedge vif.clk);
    vif.connect_en=0; vif.hs_squelch=1;
    {vif.analog_dp,vif.analog_dm}=(vif.speed==LS)?2'b01:2'b10;
    repeat(100) @(negedge vif.clk);
    if(vif.pu_en !== 1'b0 || vif.hs_term_en !== 1'b0 ||
       vif.chirp_k_en !== 1'b0 || vif.resume_k_en !== 1'b0 || vif.suspended !== 1'b0)
      `uvm_error("PORT_DISCONNECT",$sformatf("pu=%b hs_term=%b chirp=%b resume=%b suspended=%b",vif.pu_en,vif.hs_term_en,vif.chirp_k_en,vif.resume_k_en,vif.suspended))
    `uvm_info("PORT_DISCONNECT","Checked disabled control outputs after disconnect",UVM_LOW)

    // Reconnect with capability unchanged. HS-capable devices attach at FS.
    @(negedge vif.clk); vif.connect_en=1;
    repeat(100) @(negedge vif.clk);
    if(vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0 || vif.suspended !== 1'b0)
      `uvm_error("PORT_RECONNECT",$sformatf("pu=%b hs_term=%b suspended=%b",vif.pu_en,vif.hs_term_en,vif.suspended))
    if(vif.phy_speed !== (hs_capable ? FS : vif.speed))
      `uvm_error("PORT_RECONNECT_SPEED",$sformatf("capability=%0d active=%0d",vif.speed,vif.phy_speed))
    `uvm_info("PORT_RECONNECT",$sformatf("capability=%0d active=%0d",vif.speed,vif.phy_speed),UVM_LOW)

    if(hs_capable) begin
      // Host reset followed by the hub K-J-K-J-K-J sequence.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      guard=0;
      while(vif.chirp_k_en !== 1'b1 && guard<480*20) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.chirp_k_en !== 1'b1)
        `uvm_fatal("PORT_CHIRP_START","Device chirp did not start after reconnect and reset")
      guard=0;
      while(vif.chirp_k_en === 1'b1 && guard<480*7100) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.chirp_k_en !== 1'b0)
        `uvm_fatal("PORT_CHIRP_END","Device chirp did not finish")
      {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(480*5) @(negedge vif.clk);
      vif.hs_squelch=0;
      for(int i=0;i<6;i++) begin
        {vif.analog_dp,vif.analog_dm}=(i%2==0)?2'b01:2'b10;
        repeat(480*40) @(negedge vif.clk);
      end
      {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(100) @(negedge vif.clk);
      if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
        `uvm_fatal("PORT_HS_REENTRY","Reconnect reset/chirp did not restore HS")

      // In this digital model squelch low represents signal present.
      // Keep it low beyond the idle timer and ensure HS remains active.
      repeat(480*3200) @(negedge vif.clk);
      if(vif.hs_term_en !== 1'b1 || vif.suspended !== 1'b0 || vif.phy_speed !== HS)
        `uvm_error("PORT_SQUELCH_ACTIVITY","HS signal-present indication failed to prevent idle reversion")
      `uvm_info("PORT_SQUELCH_ACTIVITY","HS remained active with squelch low for 3.2 ms",UVM_LOW)

      // High indicates no HS signal; observe termination release from
      // the start of that no-signal interval.
      @(negedge vif.clk); vif.hs_squelch=1;
      idle_clocks=0;
      while(vif.hs_term_en === 1'b1 && idle_clocks<480*3200) begin
        @(negedge vif.clk); idle_clocks++;
      end
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("PORT_SQUELCH_IDLE","HS termination did not release after no signal")
      if(idle_clocks<480*3000 || idle_clocks>480*3125)
        `uvm_error("PORT_SQUELCH_TIMING",$sformatf("no-signal to termination release=%0d clocks",idle_clocks))
      `uvm_info("PORT_SQUELCH_IDLE",$sformatf("termination released after %0d PHY clocks",idle_clocks),UVM_LOW)
      // Reinitialize via reset and legal chirp; do not switch capability live.
      configure_speed(2);
      vif.diag_mode=1; env.sie.mon.fault_mode=1;
    end

    repeat(100) @(negedge vif.clk);
    vif.diag_mode=0; env.sie.mon.fault_mode=0;
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h96,3); p.speed=vif.phy_speed; send_tx(p);
    `uvm_info("PORT_SUMMARY",$sformatf("capability=%0d active=%0d; attach, disconnect, reconnect and packet recovery checked",vif.speed,vif.phy_speed),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
class usb_phy_testmode_hub_gap_test extends uvm_test;
  `uvm_component_utils(usb_phy_testmode_hub_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("HUB_SCOPE","Hub/repeater scenarios require hub integration; for device PHY test modes run usb_phy_hs_test_modes_test and usb_phy_testmode_control_corner_test")
  endtask
endclass

class usb_phy_tx_inter_packet_gap_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_inter_packet_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task tx_to_tx(int offset,int delay_bits);
    usb_packet_seq first_seq,next_seq; usb_packet first,next;
    int before_n,cpb; longint gap_clks,spec_gap; string role;
    cpb=usb_model::clocks_per_bit(vif.speed);
    while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
    before_n=env.scb.tx_observed.size();
    first=packet(8'hfc); next=packet(8'h55);
    first_seq=usb_packet_seq::type_id::create("phy31_first"); first_seq.pkt=first;
    next_seq=usb_packet_seq::type_id::create("phy31_next"); next_seq.pkt=next;
    env.scb.expected_tx+=2;
    first_seq.start(env.sie.sqr);
    repeat(delay_bits*cpb) @(negedge vif.clk);
    next_seq.start(env.sie.sqr);
    repeat(120*cpb+100) @(negedge vif.clk);
    if((first.present_cycle%8)!=offset)
      `uvm_error("PHY31_PHASE",$sformatf("Requested phase=%0d actual=%0d",offset,first.present_cycle%8))
    if(env.scb.tx_observed.size()!=before_n+2)
      `uvm_error("PHY31_MISSING","Expected two TX wire frames")
    else begin
      gap_clks=longint'(env.scb.tx_observed[before_n+1].start_cycle)-longint'(env.scb.tx_observed[before_n].end_cycle)-1;
      `uvm_info("PHY31_TX_GAP",$sformatf("speed=%0d phase=%0d requested_delay_bits=%0d released_gap_clocks=%0d",vif.speed,offset,delay_bits,gap_clks),UVM_LOW)
      if(gap_clks<0) `uvm_error("PHY31_OVERLAP","TX frames overlap")
      if(gap_clks<2*cpb) `uvm_error("PHY31_PROJECT_GAP",$sformatf("Released gap=%0d expected at least %0d clocks",gap_clks,2*cpb))
      // Optional USB role-specific check: LS/FS measure from the EOP J;
      // HS host measures from idle. Role must be explicitly selected.
      spec_gap=gap_clks+((vif.speed==HS)?0:cpb);
      if($test$plusargs("CHECK_USB_IPG")) begin
        if(!$value$plusargs("USB_IPG_ROLE=%s",role))
          `uvm_fatal("PHY31_ROLE","+USB_IPG_ROLE=HOST or DEVICE is required with +CHECK_USB_IPG")
        if(role!="HOST" && role!="DEVICE") `uvm_fatal("PHY31_ROLE","Invalid USB_IPG_ROLE")
        if(vif.speed!=HS) begin
          if(spec_gap<2*cpb) `uvm_error("PHY31_USB_GAP","LS/FS gap below selected USB check")
        end else if(role=="HOST") begin
          if(spec_gap<88) `uvm_error("PHY31_USB_GAP","HS host gap below 88 bit times")
        end else `uvm_fatal("PHY31_ROLE","HS device same-direction limit is not specified by this check")
      end
    end
  endtask

  task wait_tx_release();
    int guard;
    guard=0;
    while(vif.tx_valid!==1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY31_START","TX did not start")
    end
    while(vif.tx_valid===1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>1000000) `uvm_fatal("PHY31_END","TX did not release")
    end
    if(vif.tx_valid!==1'b0) `uvm_error("PHY31_END","TX enable unknown on release")
  endtask

  task tx_to_peer(int delay_bits);
    usb_packet_seq tx_seq,rx_seq; bit done; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); done=0;
    tx_seq=usb_packet_seq::type_id::create("phy31_tx_peer_tx"); tx_seq.pkt=packet(8'h3c,2);
    rx_seq=usb_packet_seq::type_id::create("phy31_tx_peer_rx"); rx_seq.pkt=packet(8'h5a,2);
    env.scb.expected_tx++; tx_seq.start(env.sie.sqr);
    wait_tx_release(); repeat(delay_bits*cpb) @(negedge vif.clk);
    env.scb.expected_rx++;
    fork
      begin rx_seq.start(env.usb.sqr); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_valid!==1'b0) `uvm_error("PHY31_TX_PEER","DUT drove TX during peer RX stimulus")
        end
      end
    join
    repeat(2000) @(negedge vif.clk);
    `uvm_info("PHY31_TX_PEER",$sformatf("TX-to-peer selected delay=%0d bits",delay_bits),UVM_LOW)
  endtask

  task peer_to_tx(int delay_bits);
    usb_packet_seq rx_seq; int cpb,guard;
    cpb=usb_model::clocks_per_bit(vif.speed);
    rx_seq=usb_packet_seq::type_id::create("phy31_peer_tx_rx"); rx_seq.pkt=packet(8'h96,2);
    if(vif.tx_valid!==1'b0) `uvm_error("PHY31_PEER_TX","DUT TX was active before peer packet")
    env.scb.expected_rx++; rx_seq.start(env.usb.sqr);
    guard=0;
    while(vif.rx_active!==1'b0) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY31_RX_END","RX did not return to idle")
    end
    repeat(delay_bits*cpb) @(negedge vif.clk);
    send_tx(packet(8'h69,2));
    `uvm_info("PHY31_PEER_TX",$sformatf("Peer-to-TX selected delay=%0d bits after peer driver release",delay_bits),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    for(int offset=0;offset<8;offset++)
      for(int delay_bits=0;delay_bits<4;delay_bits++) tx_to_tx(offset,delay_bits);
    for(int delay_bits=0;delay_bits<4;delay_bits++) begin
      tx_to_peer(delay_bits); peer_to_tx(delay_bits);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_latency_phase_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_latency_phase_test)
  longint min_present,max_present,min_accept,max_accept,min_last_eop,max_last_eop;
  int measured;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  // Locate EOP in captured output symbols, rather than using a predicted
  // packet length as the observation. Valid data is stuffed before EOP.
  function int observed_eop_index(usb_wire_frame frame, int cpb);
    int sync_len,run; logic [1:0] line,previous;
    sync_len=(frame.speed==HS)?32:8; run=0; previous=2'b00;
    for(int i=sync_len;i*cpb<frame.samples.size();i++) begin
      line=frame.samples[i*cpb];
      if(frame.speed!=HS) begin
        if(line===2'b00) return i*cpb;
      end else begin
        if(line===previous && (line===2'b01 || line===2'b10)) run++;
        else run=1;
        previous=line;
        if(run==8) return (i-7)*cpb;
      end
    end
    return -1;
  endfunction

  task one_phase(int offset, int length, byte unsigned value);
    usb_packet p,accepted; usb_wire_frame frame;
    int before_n,cpb,eop_len,eop_index; bit done,saw_underrun,saw_start,saw_release;
    longint release_cycle,present_to_sync,accept_to_sync,last_to_eop,eop_end,release_delay;
    cpb=usb_model::clocks_per_bit(vif.speed); eop_len=(vif.speed==HS)?8:3;
    while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
    before_n=env.scb.tx_requested.size(); p=packet(value,length); p.gap_clks=0;
    done=0; saw_underrun=0; saw_start=0; saw_release=0; release_cycle=0;
    fork
      begin send_tx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_underrun===1'b1) saw_underrun=1;
          if(vif.tx_valid===1'b1) saw_start=1;
          else if(saw_start && !saw_release && vif.tx_valid===1'b0) begin
            saw_release=1; release_cycle=longint'(vif.cycle_count);
          end
        end
      end
    join
    if(saw_underrun) `uvm_error("PHY34_UNDERRUN",$sformatf("Unexpected underrun at phase=%0d",offset))
    if(!saw_start || !saw_release) `uvm_error("PHY34_RELEASE","TX start or release was not observed")
    if(env.scb.tx_requested.size()!=before_n+1 || env.scb.tx_expected.size()!=before_n+1 || env.scb.tx_observed.size()!=before_n+1) begin
      `uvm_error("PHY34_PACKET","Requested, accepted or observed packet missing")
      return;
    end
    accepted=env.scb.tx_expected[before_n]; frame=env.scb.tx_observed[before_n];
    if((p.present_cycle%8)!=offset)
      `uvm_error("PHY34_PHASE",$sformatf("Requested phase=%0d actual=%0d",offset,p.present_cycle%8))
    present_to_sync=longint'(frame.start_cycle)-longint'(p.present_cycle);
    // A PISO pop may precede the SIE-enabled observation of ready, so this
    // signed value can be negative; report it without inventing a bound.
    accept_to_sync=longint'(frame.start_cycle)-longint'(accepted.accept_cycle);
    if(present_to_sync<cpb+1 || present_to_sync>2*cpb)
      `uvm_error("PHY34_PRESENT",$sformatf("Presentation-to-SYNC latency=%0d outside rev3 range %0d..%0d",present_to_sync,cpb+1,2*cpb))
    eop_index=observed_eop_index(frame,cpb);
    if(eop_index<0) begin
      `uvm_error("PHY34_EOP","EOP was not located in captured symbols")
      return;
    end
    last_to_eop=longint'(frame.start_cycle)+longint'(eop_index)-longint'(accepted.last_accept_cycle);
    eop_end=longint'(frame.start_cycle)+longint'(eop_index+eop_len*cpb)-1;
    release_delay=release_cycle-eop_end;
    `uvm_info("PHY34_LATENCY",$sformatf("speed=%0d phase=%0d bytes=%0d present_to_sync=%0d accept_to_sync=%0d last_accept_to_eop=%0d eop_end_to_release=%0d clocks",vif.speed,offset,length,present_to_sync,accept_to_sync,last_to_eop,release_delay),UVM_LOW)
    if(eop_end!=longint'(frame.end_cycle))
      `uvm_error("PHY34_EOP_END",$sformatf("EOP end=%0d last active clock=%0d",eop_end,frame.end_cycle))
    if(saw_release && release_delay!=1)
      `uvm_error("PHY34_RELEASE",$sformatf("Expected release on clock following final EOP sample, got %0d",release_delay))
    if(measured==0) begin
      min_present=present_to_sync; max_present=present_to_sync;
      min_accept=accept_to_sync; max_accept=accept_to_sync;
      min_last_eop=last_to_eop; max_last_eop=last_to_eop;
    end else begin
      if(present_to_sync<min_present) min_present=present_to_sync;
      if(present_to_sync>max_present) max_present=present_to_sync;
      if(accept_to_sync<min_accept) min_accept=accept_to_sync;
      if(accept_to_sync>max_accept) max_accept=accept_to_sync;
      if(last_to_eop<min_last_eop) min_last_eop=last_to_eop;
      if(last_to_eop>max_last_eop) max_last_eop=last_to_eop;
    end
    measured++;
  endtask

  task run_phase(uvm_phase phase);
    int long_length;
    phase.raise_objection(this); initialize(); measured=0;
    long_length=(vif.speed==LS)?3:16;
    for(int offset=0;offset<8;offset++) begin
      one_phase(offset,3,8'h5a);
      one_phase(offset,long_length,8'hff);
    end
    if(measured!=16) `uvm_error("PHY34_COUNT",$sformatf("Expected 16 measured packets, got %0d",measured))
    if(measured>0)
      `uvm_info("PHY34_SUMMARY",$sformatf("speed=%0d packets=%0d presentation_to_sync=%0d..%0d accept_to_sync=%0d..%0d last_accept_to_eop=%0d..%0d clocks",vif.speed,measured,min_present,max_present,min_accept,max_accept,min_last_eop,max_last_eop),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// Separate RX interruption tests. The peer continues driving the packet tail;
// after idle and reset recovery no stale buffered output may remain.
class usb_phy_reset_rx_inflight_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_reset_rx_inflight_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task interrupted_rx(bit stall_sie, int symbol_offset, int reset_phase=-1);
    logic [1:0] b[$]; usb_packet p; int cpb,sync_len;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    p=packet(8'h55,32); usb_model::encode(p,b);
    vif.diag_mode=1; if(stall_sie) vif.sie_gate=0;
    fork
      drive_symbols(b,2083.333333*cpb);
      begin
        repeat(symbol_offset*cpb) @(negedge vif.clk);
        if(reset_phase>=0) while((vif.cycle_count%8)!=reset_phase) @(negedge vif.clk);
        vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
      end
    join
    if(stall_sie) vif.sie_gate=1;
    repeat(4000) @(negedge vif.clk);
    if(vif.rx_active!==0 || vif.rx_valid!==0)
      `uvm_error("RESET_RX_STALE","RX output remains active after reset and idle")
    configure_speed(int'(vif.speed));
    clean_recovery();
  endtask
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    begin
      int sync_len=(vif.speed==HS)?32:8;
      interrupted_rx(0,2);                  // RX SYNC acquisition
      interrupted_rx(0,sync_len+40);      // RX data
      interrupted_rx(0,sync_len+256);     // RX EOP start, 32 x 0x55, no stuffing
      interrupted_rx(1,sync_len+40);      // buffered data while SIE stalled
    end
    phase.drop_objection(this);
  endtask
endclass
// REQ-041: LS/FS first recovered sample and subsequent sample sequence.
class usb_phy_cdr_first_strobe_alignment_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_first_strobe_alignment_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction

  task run_first_strobe_case(real input_phase_ps);
    usb_packet pkt;
    logic [1:0] expected_symbols[$];
    int cpb, expected_delay, cycles, edge_cycle, first_cycle;
    int sample_count, mismatches, max_cycles, before_rx;
    bit started, finished;

    if (vif.speed != LS && vif.speed != FS)
      `uvm_fatal("CDR_FIRST_SCOPE", "Run REQ-041 with USB_SPEED=0 (LS) or USB_SPEED=1 (FS)")
    if (vif.phy_speed !== vif.speed)
      `uvm_fatal("CDR_FIRST_SPEED", $sformatf("Capability=%0d but operating speed=%0d", vif.speed, vif.phy_speed))

    cpb = usb_model::clocks_per_bit(vif.speed);
    // These are checks for the supplied 480 MHz CDR implementation,
    // measured between post-NBA observations of edge_detect and strobe.
    expected_delay = (vif.speed == LS) ? 161 : 21;
    pkt = packet(8'h55, 16);
    usb_model::encode(pkt, expected_symbols);
    if (expected_symbols.size() != 139)
      `uvm_fatal("CDR_FIRST_SETUP", $sformatf("Expected 8 SYNC + 128 data + 3 EOP symbols, got %0d", expected_symbols.size()))

    // Establish idle long enough for the synchronizer and CDR to settle.
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = usb_model::symbol(vif.speed, 1);
    repeat (2*cpb) @(negedge vif.clk);
    before_rx = env.scb.rx_observed.size();
    cycles=0; edge_cycle=-1; first_cycle=-1;
    sample_count=0; mismatches=0; started=0; finished=0;
    max_cycles=(expected_symbols.size()+8)*cpb+1000;
    `uvm_info("CDR_FIRST_CASE", $sformatf("speed=%0d input_phase_ps=%0.0f clocks_per_bit=%0d packet_bytes=%0d symbols=%0d expected_first_delay=%0d", vif.speed, input_phase_ps, cpb, pkt.data.size(), expected_symbols.size(), expected_delay), UVM_LOW)

    fork
      begin
        // timed_packet commits the expected packet to the scoreboard before
        // applying this phase offset at the receiver pins.
        timed_packet(pkt,0.0,0.0,input_phase_ps);
        finished=1;
      end
      begin
        while (sample_count < expected_symbols.size() && cycles < max_cycles) begin
          @(posedge vif.clk);
          // Registered CDR data and strobe are sampled after NBA updates.
          #1fs;
          cycles++;
          if (!started && vif.cdr_edge_detect === 1'b1) begin
            started=1;
            edge_cycle=cycles;
          end
          if (started && vif.cdr_strobe === 1'b1) begin
            if (first_cycle < 0) first_cycle=cycles;
            if ({vif.cdr_dp_out,vif.cdr_dm_out} !== expected_symbols[sample_count]) begin
              `uvm_error("CDR_FIRST_SYMBOL", $sformatf("symbol=%0d expected=%b actual=%b", sample_count, expected_symbols[sample_count], {vif.cdr_dp_out,vif.cdr_dm_out}))
              mismatches++;
            end
            sample_count++;
          end
        end
      end
    join

    if (!finished)
      `uvm_error("CDR_FIRST_PEER", "Peer did not complete the packet")
    if (!started || first_cycle < 0)
      `uvm_error("CDR_FIRST_TIMEOUT", "Missing first edge or CDR strobe")
    else if (first_cycle-edge_cycle != expected_delay)
      `uvm_error("CDR_FIRST_DELAY", $sformatf("speed=%0d expected=%0d clocks actual=%0d clocks (post-NBA edge to post-NBA strobe)", vif.speed, expected_delay, first_cycle-edge_cycle))
    if (sample_count != expected_symbols.size())
      `uvm_error("CDR_FIRST_COUNT", $sformatf("expected=%0d samples captured=%0d", expected_symbols.size(), sample_count))
    if (env.scb.rx_observed.size() != before_rx+1)
      `uvm_error("CDR_FIRST_PACKET", $sformatf("Expected one received packet; observed %0d", env.scb.rx_observed.size()-before_rx))
    `uvm_info("CDR_FIRST_RESULT", $sformatf("speed=%0d edge_cycle=%0d first_strobe_cycle=%0d delay=%0d expected_delay=%0d symbols=%0d expected_symbols=%0d mismatches=%0d packets=%0d", vif.speed, edge_cycle, first_cycle, first_cycle-edge_cycle, expected_delay, sample_count, expected_symbols.size(), mismatches, env.scb.rx_observed.size()-before_rx), UVM_LOW)
    `uvm_info("CDR_FIRST_PHASE_RESULT", $sformatf("speed=%0d input_phase_ps=%0.0f symbols=%0d mismatches=%0d packets=%0d",vif.speed,input_phase_ps,sample_count,mismatches,env.scb.rx_observed.size()-before_rx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    for(int phase_index=0;phase_index<4;phase_index++) begin
      // Each case checks first acquisition from reset. The LS/FS phase
      // accumulator otherwise keeps generating strobes after a packet; a
      // free-running idle strobe can coincide with the next detected edge.
      if(phase_index>0) configure_speed(int'(vif.speed));
      run_first_strobe_case(phase_index*500.0);
    end
    phase.drop_objection(this);
  endtask
endclass
// REQ-042: LS/FS source-rate and initial-phase boundary matrix.
class usb_phy_cdr_timing_boundary_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_timing_boundary_test)

  // Records completed stimulus/observation cases, not pass/fail. In-range
  // packets are checked by the scoreboard; out-of-range cases are only
  // characterized, with a separate mandatory recovery packet.
  covergroup cdr_boundary_cg with function sample(int speed, int phase_idx,
                                                   int pattern, int rate_case);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1};}
    cp_phase: coverpoint phase_idx {bins phase_bins[]={[0:3]};}
    cp_pattern: coverpoint pattern {bins alternating={0}; bins ones={1};}
    cp_rate: coverpoint rate_case {
      bins negative_outside={0}; bins negative_limit={1};
      bins negative_inside={2}; bins nominal={3}; bins positive_inside={4};
      bins positive_limit={5}; bins positive_outside={6};
    }
    boundary_cross: cross cp_speed,cp_phase,cp_pattern,cp_rate;
  endgroup

  function new(string n, uvm_component p);
    super.new(n, p);
    cdr_boundary_cg=new();
  endfunction

  task run_case(real source_ppm, real phase_ps, byte unsigned value,
                bit scored);
    usb_packet p;
    logic [1:0] bits[$];
    real period_ps;
    int cpb, strobes, received_before;
    bit driving, unknown_strobe;

    cpb = usb_model::clocks_per_bit(vif.speed);
    // source_ppm describes frequency, not bit period.
    period_ps = (2083.333333 * cpb) / (1.0 + source_ppm / 1000000.0);
    p = packet(value, 16);
    usb_model::encode(p, bits);
    strobes=0; driving=1; unknown_strobe=0;
    received_before=env.scb.rx_observed.size();

    `uvm_info("CDR_BOUNDARY_CASE", $sformatf("speed=%0d source_ppm=%0.1f phase_ps=%0.1f pattern=%02x bit_period_ps=%0.3f scored=%0b", vif.speed,source_ppm,phase_ps,value,period_ps,scored), UVM_LOW)

    if (scored) begin
      env.scb.expected_rx++;
      env.scb.write_peer_rx(p);
    end else begin
      // Fault observations are excluded from the nominal packet scoreboard.
      observe_begin();
    end

    fork
      begin
        drive_symbols(bits, period_ps, 0.0, phase_ps);
        // Sample through the transition back to idle.
        repeat(2*cpb) @(negedge vif.clk);
        driving=0;
      end
      begin
        while (driving) begin
          @(posedge vif.clk);
          #1fs;
          if (vif.cdr_strobe === 1'b1) strobes++;
          else if (vif.cdr_strobe !== 1'b0) unknown_strobe=1;
        end
      end
    join

    if (scored) begin
      repeat(4000) @(negedge vif.clk);
      // Window includes two idle bit times and may start with the CDR
      // already running; allow acquisition and window-boundary samples.
      if (unknown_strobe || strobes < bits.size()-4 || strobes > bits.size()+6)
        `uvm_error("CDR_BOUNDARY_STROBE", $sformatf("source_ppm=%0.1f phase_ps=%0.1f strobes=%0d symbols=%0d unknown=%0b",source_ppm,phase_ps,strobes,bits.size(),unknown_strobe))
      if (env.scb.rx_observed.size() != received_before+1)
        `uvm_error("CDR_BOUNDARY_PACKET", $sformatf("source_ppm=%0.1f phase_ps=%0.1f expected=1 received=%0d",source_ppm,phase_ps,env.scb.rx_observed.size()-received_before))
      `uvm_info("CDR_BOUNDARY_RESULT", $sformatf("scored=1 source_ppm=%0.1f phase_ps=%0.1f pattern=%02x strobes=%0d observed_packets=%0d",source_ppm,phase_ps,value,strobes,env.scb.rx_observed.size()-received_before), UVM_LOW)
    end else begin
      observe_end();
      `uvm_info("CDR_BOUNDARY_CHARACTERIZE", $sformatf("source_ppm=%0.1f phase_ps=%0.1f pattern=%02x strobes=%0d received_bytes=%0d active_intervals=%0d stuff=%0b align=%0b line=%0b sync=%0b",source_ppm,phase_ps,value,strobes,env.sie.mon.fault_bytes.size(),env.sie.mon.fault_active_rises,env.sie.mon.saw_stuff,env.sie.mon.saw_align,env.sie.mon.saw_line,env.sie.mon.saw_sync), UVM_LOW)
      // No result is imposed on the out-of-range packet itself.
      // Recovery is still mandatory and is scored as nominal traffic.
      received_before=env.scb.rx_observed.size();
      clean_recovery();
      if (env.scb.rx_observed.size() != received_before+1)
        `uvm_error("CDR_BOUNDARY_RECOVERY", $sformatf("source_ppm=%0.1f phase_ps=%0.1f expected recovery=1 received=%0d",source_ppm,phase_ps,env.scb.rx_observed.size()-received_before))
    end
  endtask

  task run_phase(uvm_phase phase);
    real boundary, inside_offset, outside, ppm, phase_ps;
    int scored_count, characterization_count;
    byte unsigned value;

    phase.raise_objection(this);
    initialize();
    if (vif.speed != LS && vif.speed != FS)
      `uvm_fatal("CDR_BOUNDARY_SCOPE", "Run with USB_SPEED=0 (LS) or USB_SPEED=1 (FS)")
    if (vif.phy_speed !== vif.speed)
      `uvm_fatal("CDR_BOUNDARY_SPEED", $sformatf("Capability=%0d operating speed=%0d",vif.speed,vif.phy_speed))

    boundary=(vif.speed==LS)?15000.0:2500.0;
    inside_offset=boundary-100.0;
    outside=boundary+100.0;
    scored_count=0; characterization_count=0;
    for (int phase_index=0; phase_index<4; phase_index++) begin
      phase_ps=phase_index*500.0;
      for (int pattern=0; pattern<2; pattern++) begin
        value=(pattern==0)?8'h55:8'hff;
        for (int index=0; index<5; index++) begin
          case(index)
            0: ppm=-boundary;
            1: ppm=-inside_offset;
            2: ppm=0.0;
            3: ppm=inside_offset;
            default: ppm=boundary;
          endcase
          run_case(ppm,phase_ps,value,1);
          cdr_boundary_cg.sample(int'(vif.speed),phase_index,pattern,index+1);
          scored_count++;
        end
        run_case(-outside,phase_ps,value,0);
        cdr_boundary_cg.sample(int'(vif.speed),phase_index,pattern,0);
        run_case( outside,phase_ps,value,0);
        cdr_boundary_cg.sample(int'(vif.speed),phase_index,pattern,6);
        characterization_count+=2;
      end
    end
    `uvm_info("CDR_BOUNDARY_SUMMARY", $sformatf("speed=%0d scored=%0d characterized=%0d recovery_packets=%0d",vif.speed,scored_count,characterization_count,characterization_count), UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
// REQ-043: digital HS retimer pipeline and PHY-top CDR mux integration.
class usb_phy_cdr_hs_retimer_mux_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_hs_retimer_mux_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    logic [1:0] patterns[8];
    logic [1:0] in_before, meta_before, ff_before;
    int pos_checks, neg_checks, hs_checks, mux_checks, rx_before;
    bit finished, selected_hs, en_before;

    phase.raise_objection(this);
    initialize();
    // initialize() establishes HS through the existing reset/chirp flow.
    if (vif.phy_speed !== vif.speed || vif.phy01_selected_speed !== vif.speed)
      `uvm_fatal("CDR_MUX_SPEED", $sformatf("Capability=%0d active=%0d internal=%0d",vif.speed,vif.phy_speed,vif.phy01_selected_speed))
    selected_hs=(vif.speed==HS);
    patterns[0]=2'b00; patterns[1]=2'b10;
    patterns[2]=2'b01; patterns[3]=2'b10;
    patterns[4]=2'b10; patterns[5]=2'b00;
    patterns[6]=2'b01; patterns[7]=2'b00;
    pos_checks=0; neg_checks=0; hs_checks=0; mux_checks=0;
    finished=0;
    repeat(8) @(negedge vif.clk);
    rx_before=env.scb.rx_observed.size();
    `uvm_info("CDR_MUX_CASE",$sformatf("capability=%0d actual_speed=%0d HS_selected=%0b",vif.speed,vif.phy_speed,selected_hs),UVM_LOW)

    fork
      begin : stimulus
        if (selected_hs) begin
          // Exercise raw retimer data. Prevent diagnostic patterns from
          // entering the nominal packet monitor and scoreboard.
          @(negedge vif.clk);
          vif.diag_mode=1;
          env.sie.mon.fault_mode=1;
          vif.hs_squelch=0;
          for (int i=0; i<8; i++) begin
            @(negedge vif.clk);
            {vif.analog_dp,vif.analog_dm}=patterns[i];
            `uvm_info("CDR_MUX_PATTERN",$sformatf("index=%0d input=%b",i,patterns[i]),UVM_MEDIUM)
          end
          @(negedge vif.clk);
          {vif.analog_dp,vif.analog_dm}=2'b00;
          vif.hs_squelch=1;
          // Allow the RX control and the retimer to settle at idle.
          repeat(4000) @(negedge vif.clk);
          env.sie.mon.fault_mode=0;
          vif.diag_mode=0;
        end
        p=packet(8'h55,16);
        send_rx(p);
        @(negedge vif.clk);
        finished=1;
      end

      begin : posedge_monitor
        while (!finished) begin
          @(posedge vif.clk);
          in_before={vif.analog_dp,vif.analog_dm};
          meta_before=vif.cdr_hs_meta;
          #1fs;
          if (vif.rst_n) begin
            if (vif.cdr_hs_meta !== in_before)
              `uvm_error("CDR_MUX_META",$sformatf("expected=%b actual=%b",in_before,vif.cdr_hs_meta))
            if (vif.cdr_hs_ff !== meta_before)
              `uvm_error("CDR_MUX_FF",$sformatf("expected=%b actual=%b",meta_before,vif.cdr_hs_ff))
            pos_checks++;
          end
        end
      end

      begin : negedge_monitor
        while (!finished) begin
          @(negedge vif.clk);
          ff_before=vif.cdr_hs_ff;
          en_before=vif.cdr_hs_en;
          #1fs;
          if (vif.rst_n) begin
            if (vif.phy01_selected_speed !== vif.speed)
              `uvm_error("CDR_MUX_SPEED_CHANGE","Internal operating speed changed during the case")
            if (vif.cdr_is_hs !== selected_hs ||
                vif.cdr_hs_en !== selected_hs ||
                vif.cdr_fsls_en !== !selected_hs)
              `uvm_error("CDR_MUX_ENABLE",$sformatf("expected_hs=%0b is_hs=%b hs_en=%b fsls_en=%b",selected_hs,vif.cdr_is_hs,vif.cdr_hs_en,vif.cdr_fsls_en))

            if (selected_hs) begin
              if (en_before !== 1'b1 || vif.cdr_hs_out !== ff_before || vif.cdr_hs_strobe !== 1'b1)
                `uvm_error("CDR_MUX_HS_PIPE",$sformatf("en=%b ff_before=%b retimed=%b strobe=%b",en_before,ff_before,vif.cdr_hs_out,vif.cdr_hs_strobe))
              if (vif.cdr_fsls_strobe !== 1'b0)
                `uvm_error("CDR_MUX_INACTIVE", "LS/FS CDR strobe active while HS is selected")
              if ({vif.cdr_dp_out,vif.cdr_dm_out} !== vif.cdr_hs_out || vif.cdr_strobe !== vif.cdr_hs_strobe)
                `uvm_error("CDR_MUX_SELECT", "PHY-top CDR outputs differ from selected HS path")
              hs_checks++;
            end else begin
              if (vif.cdr_hs_strobe !== 1'b0 || vif.cdr_hs_out !== 2'b00)
                `uvm_error("CDR_MUX_INACTIVE", "HS CDR did not return to disabled idle")
              if ({vif.cdr_dp_out,vif.cdr_dm_out} !== vif.cdr_fsls_out || vif.cdr_strobe !== vif.cdr_fsls_strobe)
                `uvm_error("CDR_MUX_SELECT", "PHY-top CDR outputs differ from selected LS/FS path")
            end
            mux_checks++; neg_checks++;
          end
        end
      end
    join

    if (pos_checks==0 || neg_checks==0 || mux_checks==0 || (selected_hs && hs_checks<8))
      `uvm_error("CDR_MUX_NO_CHECKS",$sformatf("posedge=%0d negedge=%0d mux=%0d HS=%0d",pos_checks,neg_checks,mux_checks,hs_checks))
    if (env.scb.rx_observed.size() != rx_before+1)
      `uvm_error("CDR_MUX_RX",$sformatf("Expected one packet, observed %0d",env.scb.rx_observed.size()-rx_before))
    `uvm_info("CDR_MUX_RESULT",$sformatf("speed=%0d posedge_checks=%0d negedge_checks=%0d mux_checks=%0d HS_pipeline_checks=%0d RX_packets=%0d",vif.speed,pos_checks,neg_checks,mux_checks,hs_checks,env.scb.rx_observed.size()-rx_before),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-47: cross-configuration mux verification. Each capability change is
// made while reset is asserted by configure_speed(); HS is negotiated using
// the existing reset/chirp setup. This is not a live speed-switch test.
class usb_phy_cdr_reset_transition_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_reset_transition_test)

  covergroup cdr_transition_cg with function sample(int source, int destination);
    option.per_instance=1;
    cp_transition: coverpoint (source*3+destination) {
      bins ls_to_fs={1}; bins ls_to_hs={2}; bins fs_to_ls={3};
      bins fs_to_hs={5}; bins hs_to_ls={6}; bins hs_to_fs={7};
    }
  endgroup

  function new(string n, uvm_component p);
    super.new(n,p);
    cdr_transition_cg=new();
  endfunction

  task check_destination(int source, int destination);
    usb_packet p;
    bit finished, selected_hs;
    int checked, rx_before;

    // configure_speed changes the capability only after asserting rst_n.
    configure_speed(destination);
    selected_hs=(destination==int'(HS));
    if(vif.speed !== speed_t'(destination) ||
       vif.phy_speed !== speed_t'(destination) ||
       vif.phy01_selected_speed !== speed_t'(destination))
      `uvm_fatal("CDR_TRANS_SPEED",$sformatf("expected=%0d capability=%0d active=%0d selected=%0d",destination,vif.speed,vif.phy_speed,vif.phy01_selected_speed))

    checked=0; finished=0;
    rx_before=env.scb.rx_observed.size();
    p=packet(8'h55,16); p.speed=speed_t'(destination);
    `uvm_info("CDR_TRANS_CASE",$sformatf("reset-mediated configuration %0d -> %0d",source,destination),UVM_LOW)
    fork
      begin
        send_rx(p);
        @(negedge vif.clk);
        finished=1;
      end
      begin
        while(!finished) begin
          @(negedge vif.clk);
          #1fs;
          if(vif.rst_n === 1'b1) begin
            if(vif.cdr_is_hs !== selected_hs ||
               vif.cdr_hs_en !== selected_hs ||
               vif.cdr_fsls_en !== !selected_hs)
              `uvm_error("CDR_TRANS_ENABLE",$sformatf("expected HS=%0b is_hs=%b hs_en=%b fsls_en=%b",selected_hs,vif.cdr_is_hs,vif.cdr_hs_en,vif.cdr_fsls_en))
            if(selected_hs) begin
              if({vif.cdr_dp_out,vif.cdr_dm_out} !== vif.cdr_hs_out ||
                 vif.cdr_strobe !== vif.cdr_hs_strobe)
                `uvm_error("CDR_TRANS_SELECT","HS CDR output or strobe not selected")
            end else begin
              if({vif.cdr_dp_out,vif.cdr_dm_out} !== vif.cdr_fsls_out ||
                 vif.cdr_strobe !== vif.cdr_fsls_strobe)
                `uvm_error("CDR_TRANS_SELECT","LS/FS CDR output or strobe not selected")
            end
            checked++;
          end
        end
      end
    join
    if(checked==0)
      `uvm_error("CDR_TRANS_NO_CHECKS","No mux checks were performed")
    if(env.scb.rx_observed.size()!=rx_before+1)
      `uvm_error("CDR_TRANS_RX",$sformatf("Expected one packet after configuration: observed=%0d",env.scb.rx_observed.size()-rx_before))
    // Records exercised stimulus only; checker and scoreboard own pass/fail.
    cdr_transition_cg.sample(source,destination);
    `uvm_info("CDR_TRANS_RESULT",$sformatf("source=%0d destination=%0d mux_checks=%0d received=%0d",source,destination,checked,env.scb.rx_observed.size()-rx_before),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int order[7];
    phase.raise_objection(this);
    // This directed suite chooses its initial capability and exercises all
    // six ordered pairs as distinct reset/configuration operations.
    order[0]=0; order[1]=1; order[2]=0; order[3]=2;
    order[4]=1; order[5]=2; order[6]=0;
    configure_speed(order[0]);
    for(int i=1;i<7;i++) check_destination(order[i-1],order[i]);
    `uvm_info("CDR_TRANS_SUMMARY","Completed six reset-mediated capability transitions",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-41: hardware reset during an established LS/FS RX drain interval.
// This supplements the existing USB bus-reset-during-drain test.
class usb_phy_rx_drain_hw_reset_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_drain_hw_reset_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    logic [1:0] symbols[$];
    int cpb, guard, before_rx, before_tx, capability;

    phase.raise_objection(this);
    initialize();
    if(vif.speed != LS && vif.speed != FS)
      `uvm_fatal("DRAIN_HW_SCOPE","Run the hardware-reset-during-drain test at LS or FS")
    capability=int'(vif.speed);
    cpb=usb_model::clocks_per_bit(vif.speed);
    p=packet(8'h00,16);
    usb_model::encode(p,symbols);
    if(symbols.size()<32)
      `uvm_fatal("DRAIN_HW_SETUP","Encoded source packet is too short")

    // Exclude the intentionally interrupted frame from the normal monitors.
    vif.diag_mode=1;
    observe_begin();
    for(int i=0;i<32;i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=symbols[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b11;
    guard=0;
    while(vif.ctrl_drain !== 1'b1 && guard<cpb*8+100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.ctrl_drain !== 1'b1)
      `uvm_fatal("DRAIN_HW_ENTRY","SE1 did not cause RX drain")
    if(vif.ctrl_sync_search_en !== 1'b0)
      `uvm_error("DRAIN_HW_SEARCH","SYNC search remained enabled during drain")
    `uvm_info("DRAIN_HW_ENTRY",$sformatf("speed=%0d drain entered in %0d clocks",vif.speed,guard),UVM_LOW)

    // Interrupt the still-active drain with hardware reset, not bus SE0.
    @(negedge vif.clk);
    vif.rst_n=0;
    {vif.analog_dp,vif.analog_dm}=usb_model::symbol(vif.speed,1);
    repeat(32) @(negedge vif.clk);
    if(vif.ctrl_drain !== 1'b0 || vif.rx_active !== 1'b0 ||
       vif.rx_valid !== 1'b0 || vif.rx_error !== 1'b0 ||
       vif.rx_sop !== 1'b0 || vif.rx_eop !== 1'b0)
      `uvm_error("DRAIN_HW_RESET",$sformatf("Reset values: drain=%b active=%b valid=%b error=%b sop=%b eop=%b",vif.ctrl_drain,vif.rx_active,vif.rx_valid,vif.rx_error,vif.rx_sop,vif.rx_eop))

    // Restore the same fixed capability, attach and clear diagnostics.
    configure_speed(capability);
    if(vif.ctrl_drain !== 1'b0 || vif.rx_active !== 1'b0 || vif.rx_valid !== 1'b0)
      `uvm_error("DRAIN_HW_STALE","Drain or RX activity remained after reset and reinitialization")
    before_rx=env.scb.rx_observed.size();
    before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("DRAIN_HW_RX_RECOVERY","Expected one scoreboard-observed recovery RX packet")
    if(env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("DRAIN_HW_TX_RECOVERY","Expected one scoreboard-observed recovery TX frame")
    `uvm_info("DRAIN_HW_RESULT",$sformatf("speed=%0d reset during drain; RX=%0d TX=%0d",vif.speed,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-41: disconnect while LS/FS RX is draining. connect_en belongs to the
// device-side attach control; this does not model hub disconnect detection.
class usb_phy_rx_drain_disconnect_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_drain_disconnect_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    logic [1:0] symbols[$], j_state;
    int cpb,guard,before_rx,before_tx;

    phase.raise_objection(this);
    initialize();
    if(vif.speed != LS && vif.speed != FS)
      `uvm_fatal("DRAIN_DISC_SCOPE","Run disconnect-during-drain at LS or FS")
    cpb=usb_model::clocks_per_bit(vif.speed);
    j_state=usb_model::symbol(vif.speed,1);
    p=packet(8'h00,16);
    usb_model::encode(p,symbols);
    if(symbols.size()<32)
      `uvm_fatal("DRAIN_DISC_SETUP","Encoded source packet is too short")

    // The intentionally interrupted packet is excluded from nominal scoring.
    vif.diag_mode=1;
    observe_begin();
    for(int i=0;i<32;i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=symbols[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b11;
    guard=0;
    while(vif.ctrl_drain !== 1'b1 && guard<cpb*8+100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.ctrl_drain !== 1'b1)
      `uvm_fatal("DRAIN_DISC_ENTRY","SE1 did not cause RX drain")
    if(vif.ctrl_sync_search_en !== 1'b0)
      `uvm_error("DRAIN_DISC_SEARCH","SYNC search remained enabled during drain")
    `uvm_info("DRAIN_DISC_ENTRY",$sformatf("speed=%0d drain entered in %0d clocks",vif.speed,guard),UVM_LOW)

    // Deassert connect_en and give the receive path an actual J-idle line.
    // Do not assume that connect_en itself resets RX or clears the drain.
    @(negedge vif.clk);
    vif.connect_en=0;
    {vif.analog_dp,vif.analog_dm}=j_state;
    repeat(64) @(negedge vif.clk);
    if(vif.pu_en !== 1'b0 || vif.hs_term_en !== 1'b0 ||
       vif.chirp_k_en !== 1'b0 || vif.resume_k_en !== 1'b0 ||
       vif.bus_idle !== 1'b0)
      `uvm_error("DRAIN_DISC_OFF",$sformatf("Detached controls: pu=%b term=%b chirp=%b resume=%b idle=%b",vif.pu_en,vif.hs_term_en,vif.chirp_k_en,vif.resume_k_en,vif.bus_idle))
    // Drain rearm is driven by the actual J idle, not by a forced reset.
    repeat(40*cpb+4000) @(negedge vif.clk);
    if(vif.ctrl_drain !== 1'b0 || vif.rx_active !== 1'b0)
      `uvm_error("DRAIN_DISC_REARM",$sformatf("drain=%b active=%b after J idle",vif.ctrl_drain,vif.rx_active))
    if(env.sie.mon.fault_active_rises>1)
      `uvm_error("DRAIN_DISC_GHOST",$sformatf("Observed %0d active intervals during fault and idle",env.sie.mon.fault_active_rises))

    // Reconnect without changing capability or applying hardware reset.
    @(negedge vif.clk); vif.connect_en=1;
    repeat(128) @(negedge vif.clk);
    if(vif.phy_speed !== vif.speed || vif.pu_en !== 1'b1)
      `uvm_error("DRAIN_DISC_ATTACH",$sformatf("speed=%0d capability=%0d pu=%b",vif.phy_speed,vif.speed,vif.pu_en))
    vif.diag_mode=0;
    env.sie.mon.fault_mode=0;
    before_rx=env.scb.rx_observed.size();
    before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("DRAIN_DISC_RX_RECOVERY","Expected one scoreboard-observed RX recovery packet")
    if(env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("DRAIN_DISC_TX_RECOVERY","Expected one scoreboard-observed TX recovery frame")
    `uvm_info("DRAIN_DISC_RESULT",$sformatf("speed=%0d drain=%b RX=%0d TX=%0d",vif.speed,vif.ctrl_drain,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-38: directed FS/LS SE0 qualification near the controller's default
// 2.5-us filter. 2.4 and 2.6 us are digital margin stimuli; this does not
// claim that either pulse alone is a complete USB host reset sequence.
class usb_phy_fsls_reset_filter_boundary_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_fsls_reset_filter_boundary_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_se0_case(int se0_clocks, bit expect_reset);
    logic [1:0] j_state;
    int reset_samples, chirp_samples, guard, before_rx, before_tx;
    usb_packet p;
    j_state=usb_model::symbol(vif.speed,1);
    reset_samples=0; chirp_samples=0;

    // Fault/control stimulus must not be misclassified as normal traffic.
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(se0_clocks) begin
      @(negedge vif.clk);
      if(vif.rx_bus_reset === 1'b1) reset_samples++;
      else if(vif.rx_bus_reset !== 1'b0)
        `uvm_error("RESET_FILTER_X","rx_bus_reset unknown during SE0")
      if(vif.chirp_k_en !== 1'b0) chirp_samples++;
    end
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    // Include the synchronizer/SIE-register tail in the observation window.
    repeat(480*10) begin
      @(negedge vif.clk);
      if(vif.rx_bus_reset === 1'b1) reset_samples++;
      else if(vif.rx_bus_reset !== 1'b0)
        `uvm_error("RESET_FILTER_X","rx_bus_reset unknown after SE0")
      if(vif.chirp_k_en !== 1'b0) chirp_samples++;
    end
    if(expect_reset && reset_samples==0)
      `uvm_error("RESET_FILTER_MISSED",$sformatf("Qualified SE0: width=%0d clocks, no rx_bus_reset observed",se0_clocks))
    if(!expect_reset && reset_samples!=0)
      `uvm_error("RESET_FILTER_EARLY",$sformatf("Short SE0: width=%0d clocks, rx_bus_reset samples=%0d",se0_clocks,reset_samples))
    if(chirp_samples!=0)
      `uvm_error("RESET_FILTER_CHIRP",$sformatf("LS/FS capability unexpectedly asserted chirp_k_en for %0d samples",chirp_samples))
    if(vif.rx_bus_reset !== 1'b0 || vif.phy_speed !== vif.speed)
      `uvm_error("RESET_FILTER_RELEASE",$sformatf("reset=%b capability=%0d operating_speed=%0d",vif.rx_bus_reset,vif.speed,vif.phy_speed))
    `uvm_info("RESET_FILTER_RESULT",$sformatf("speed=%0d se0_clocks=%0d expect_reset=%0b reset_samples=%0d chirp_samples=%0d",vif.speed,se0_clocks,expect_reset,reset_samples,chirp_samples),UVM_LOW)

    // Restore observation after control traffic, then test both datapaths.
    @(negedge vif.clk); vif.diag_mode=0; env.sie.mon.fault_mode=0;
    before_rx=env.scb.rx_observed.size(); before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1 || env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("RESET_FILTER_RECOVERY",$sformatf("RX packets=%0d TX packets=%0d",env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx))
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.speed != LS && vif.speed != FS)
      `uvm_fatal("RESET_FILTER_SCOPE","Run with USB_SPEED=0 or USB_SPEED=1")
    // 480-MHz nominal PHY clock: 1152=2.4 us; 1248=2.6 us.
    run_se0_case(1152,0);
    run_se0_case(1248,1);
    `uvm_info("RESET_FILTER_SUMMARY","Completed below- and above-filter SE0 cases",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-39: K during the HS-revert sample interval leads to host resume.
// The peer supplies the long K and the K-to-SE0 resume-ending transition.
class usb_phy_hs_revert_k_resume_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_hs_revert_k_resume_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    int revert_clocks, restore_clocks, guard, before_rx, before_tx;
    bit bad_resume_k, bad_term, bad_idle;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    if(vif.speed != HS || vif.phy_speed !== HS || vif.hs_term_en !== 1'b1)
      `uvm_fatal("HS_K_SETUP","Run with USB_SPEED=2 and successful HS negotiation")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;

    // Mark HS activity, then leave the HS receiver quiet until termination
    // is released for the controller's HS-to-FS line-state sample.
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    vif.hs_squelch=0;
    repeat(32) @(negedge vif.clk);
    vif.hs_squelch=1;
    revert_clocks=0;
    while(vif.hs_term_en === 1'b1 && revert_clocks<480*3200) begin
      @(negedge vif.clk); revert_clocks++;
    end
    if(vif.hs_term_en !== 1'b0)
      `uvm_fatal("HS_K_REVERT","HS termination did not release")
    if(revert_clocks<480*3000 || revert_clocks>480*3125)
      `uvm_error("HS_K_REVERT_TIME",$sformatf("HS idle to termination release=%0d clocks",revert_clocks))

    // FS K is D+=0,D-=1. Keep K through the sample interval and the
    // host-driven resume interval; the DUT must not originate device K.
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b01;
    bad_resume_k=0; bad_term=0; bad_idle=0;
    repeat(480*20000) begin
      @(negedge vif.clk);
      if(vif.resume_k_en !== 1'b0) bad_resume_k=1;
      if(vif.hs_term_en !== 1'b0) bad_term=1;
      if(vif.bus_idle !== 1'b0) bad_idle=1;
    end
    if(bad_resume_k)
      `uvm_error("HS_K_DEVICE_DRIVE","Device remote-wakeup K asserted during host-driven K")
    if(bad_term)
      `uvm_error("HS_K_TERM","HS termination was active during the FS K resume interval")
    if(bad_idle)
      `uvm_error("HS_K_IDLE","bus_idle was high or unknown during host-driven K")
    if(vif.suspended !== 1'b0)
      `uvm_error("HS_K_SUSPENDED","PHY remained suspended during qualified host resume")

    // Time HS termination from the external K-to-SE0 transition. The
    // SIE-facing phy_speed has its own registered observation latency.
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    restore_clocks=0;
    while(vif.hs_term_en !== 1'b1 && restore_clocks<640) begin
      @(negedge vif.clk); restore_clocks++;
    end
    if(vif.hs_term_en !== 1'b1)
      `uvm_error("HS_K_RESTORE","HS termination did not return within two LS bit times")
    guard=0;
    while(vif.phy_speed !== HS && guard<64) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.phy_speed !== HS || vif.suspended !== 1'b0)
      `uvm_error("HS_K_STATUS",$sformatf("active_speed=%0d suspended=%b",vif.phy_speed,vif.suspended))
    vif.hs_squelch=1;
    repeat(4000) @(negedge vif.clk);
    vif.diag_mode=0; env.sie.mon.fault_mode=0;
    before_rx=env.scb.rx_observed.size(); before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=HS; send_rx(p);
    p=packet(8'h69,3); p.speed=HS; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1 || env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("HS_K_RECOVERY",$sformatf("RX=%0d TX=%0d",env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx))
    `uvm_info("HS_K_RESULT",$sformatf("revert_clocks=%0d restore_clocks=%0d status_clocks=%0d RX=%0d TX=%0d",revert_clocks,restore_clocks,guard,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-39: HS activity just before idle reversion must restart the idle timer.
// Nominal 3050-us controller threshold; each case negotiates HS afresh.
class usb_phy_hs_idle_activity_restart_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_hs_idle_activity_restart_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_restart_case(int quiet_us);
    int revert_clocks,guard,before_rx,before_tx;
    bit pre_bad, k_bad;
    usb_packet p;

    configure_speed(2);
    if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1)
      `uvm_fatal("HS_IDLE_RESTART_SETUP","HS negotiation failed")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    vif.hs_squelch=0;
    repeat(32) @(negedge vif.clk);
    vif.hs_squelch=1;

    pre_bad=0;
    repeat(480*quiet_us) begin
      @(negedge vif.clk);
      if(vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS ||
         vif.suspended !== 1'b0 || vif.bus_idle !== 1'b0) pre_bad=1;
    end
    if(pre_bad)
      `uvm_error("HS_IDLE_RESTART_EARLY",$sformatf("Unexpected revert/status during initial %0d us idle",quiet_us))

    // Indicate HS activity before the configured revert threshold. Holding
    // signal present for 32 PHY clocks resets the controller idle counter.
    @(negedge vif.clk); vif.hs_squelch=0;
    repeat(32) @(negedge vif.clk);
    if(vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS)
      `uvm_error("HS_IDLE_RESTART_ACTIVITY","HS was lost before the activity pulse ended")
    @(negedge vif.clk); vif.hs_squelch=1;
    revert_clocks=0;
    while(vif.hs_term_en === 1'b1 && revert_clocks<480*3200) begin
      @(negedge vif.clk); revert_clocks++;
    end
    if(vif.hs_term_en !== 1'b0)
      `uvm_fatal("HS_IDLE_RESTART_TIMEOUT","HS termination did not release after renewed idle")
    if(revert_clocks<480*3000 || revert_clocks>480*3125)
      `uvm_error("HS_IDLE_RESTART_TIME",$sformatf("After %0d-us initial idle, renewed idle to revert=%0d clocks",quiet_us,revert_clocks))

    // Present FS J after reversion; wait for suspend, then model host resume.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b10;
    guard=0;
    while(vif.suspended !== 1'b1 && guard<480*900) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.suspended !== 1'b1)
      `uvm_fatal("HS_IDLE_RESTART_SUSP","FS J did not lead to suspend")
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b01;
    k_bad=0;
    repeat(480*20010) begin
      @(negedge vif.clk);
      if(vif.resume_k_en !== 1'b0) k_bad=1;
    end
    if(k_bad)
      `uvm_error("HS_IDLE_RESTART_DEVICE_K","Device unexpectedly drove remote-wakeup K during host resume")
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    vif.hs_squelch=1;
    guard=0;
    while((vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS) && guard<480*20) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS)
      `uvm_fatal("HS_IDLE_RESTART_RESUME","HS was not restored after host resume")
    repeat(4000) @(negedge vif.clk);
    vif.diag_mode=0; env.sie.mon.fault_mode=0;
    before_rx=env.scb.rx_observed.size(); before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=HS; send_rx(p);
    p=packet(8'h69,3); p.speed=HS; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1 || env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("HS_IDLE_RESTART_RECOVERY",$sformatf("RX=%0d TX=%0d",env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx))
    `uvm_info("HS_IDLE_RESTART_RESULT",$sformatf("initial_idle_us=%0d renewed_idle_clocks=%0d RX=%0d TX=%0d",quiet_us,revert_clocks,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    run_restart_case(2990);
    run_restart_case(3040);
    `uvm_info("HS_IDLE_RESTART_SUMMARY","Completed two HS idle activity restart cases",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-42: deterministic fixed-capability cross-feature recovery smoke.
// Existing helpers inject faults/reset; the normal scoreboard independently
// checks nominal packets and wire frames. This is not full cross closure.
class usb_phy_cross_feature_directed_test extends usb_phy_mixed_path_random_regression_test;
  `uvm_component_utils(usb_phy_cross_feature_directed_test)

  covergroup cross_feature_cg with function sample(int capability,int scenario);
    option.per_instance=1;
    cp_capability: coverpoint capability {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_scenario: coverpoint scenario {
      bins nominal={0}; bins rx_se1={1}; bins tx_reset={2}; bins rx_reset={3};
    }
    capability_scenario: cross cp_capability,cp_scenario;
  endgroup

  function new(string n,uvm_component p);
    super.new(n,p);
    cross_feature_cg=new();
  endfunction

  task verify_both_paths(int scenario,int capability);
    int before_rx,before_tx;
    usb_packet p;
    if(vif.speed !== speed_t'(capability) || vif.phy_speed !== speed_t'(capability))
      `uvm_fatal("CROSS_FEATURE_SPEED",$sformatf("expected=%0d capability=%0d operating=%0d",capability,vif.speed,vif.phy_speed))
    before_rx=env.scb.rx_observed.size();
    before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("CROSS_FEATURE_RX",$sformatf("scenario=%0d expected one RX packet, observed=%0d",scenario,env.scb.rx_observed.size()-before_rx))
    if(env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("CROSS_FEATURE_TX",$sformatf("scenario=%0d expected one TX frame, observed=%0d",scenario,env.scb.tx_observed.size()-before_tx))
    cross_feature_cg.sample(capability,scenario);
    `uvm_info("CROSS_FEATURE_RESULT",$sformatf("capability=%0d scenario=%0d recovery_rx=%0d recovery_tx=%0d",capability,scenario,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int capability;
    phase.raise_objection(this);
    initialize();
    capability=int'(vif.speed);
    `uvm_info("CROSS_FEATURE_CASE","Nominal traffic",UVM_LOW)
    verify_both_paths(0,capability);
    `uvm_info("CROSS_FEATURE_CASE","RX SE1 fault and recovery",UVM_LOW)
    inject_rx_fault();
    verify_both_paths(1,capability);
    `uvm_info("CROSS_FEATURE_CASE","Hardware reset during TX and recovery",UVM_LOW)
    reset_tx_inflight();
    verify_both_paths(2,capability);
    `uvm_info("CROSS_FEATURE_CASE","Hardware reset during RX and recovery",UVM_LOW)
    reset_rx_inflight();
    verify_both_paths(3,capability);
    `uvm_info("CROSS_FEATURE_SUMMARY",$sformatf("Completed four directed scenarios for capability=%0d",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-01/38: reset at selected externally observed TX symbols. The test
// confirms the intended line symbol before reset; it does not claim an
// internal pipeline-state transition without an independent observation.
class usb_phy_tx_reset_symbol_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_reset_symbol_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task reset_at_symbol(int which_case,int capability);
    usb_packet source, p;
    logic [1:0] symbols[$];
    int cpb,sync_len,eop_len,eop_start,target,guard,before_rx,before_tx;
    byte unsigned value;

    if(vif.speed !== speed_t'(capability) || vif.phy_speed !== speed_t'(capability))
      `uvm_fatal("TX_RESET_SPEED","Capability or operating speed changed between cases")
    cpb=usb_model::clocks_per_bit(vif.phy_speed);
    sync_len=(vif.phy_speed==HS)?32:8;
    eop_len=(vif.phy_speed==HS)?8:3;
    value=(which_case==2)?8'hfc:8'h00;
    source=packet(value); source.speed=vif.phy_speed;
    usb_model::encode(source,symbols);
    eop_start=symbols.size()-eop_len;
    case(which_case)
      0: target=3;                 // within SYNC
      1: target=sync_len+3;        // within the data byte
      2: target=eop_start-1;       // stuffed zero after 8'hfc
      3: target=eop_start;         // first EOP symbol
      default: `uvm_fatal("TX_RESET_CASE","Invalid reset symbol case")
    endcase
    if(target<0 || target>=symbols.size())
      `uvm_fatal("TX_RESET_SETUP","Target symbol outside encoded source packet")
    if(which_case==2 && (target!=sync_len+8 || symbols[target]===symbols[target-1]))
      `uvm_fatal("TX_RESET_STUFF_SETUP","8'hfc did not generate the expected trailing stuffed transition")

    // Drive the single-byte SIE packet directly. Diagnostic mode excludes
    // the intentionally reset-aborted transfer from nominal scoring.
    vif.diag_mode=1;
    @(negedge vif.clk);
    vif.sie_data=value; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1; vif.sof=0;
    guard=0;
    do begin
      @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("TX_RESET_ACCEPT_TIMEOUT","SIE byte was not accepted")
    end while(!(vif.rst_n && vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid !== 1'b1 && guard<500000) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.tx_valid !== 1'b1)
      `uvm_fatal("TX_RESET_START_TIMEOUT","TX packet did not start")

    repeat(target*cpb) @(negedge vif.clk);
    if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== symbols[target])
      `uvm_error("TX_RESET_TARGET",$sformatf("case=%0d symbol=%0d expected=%b actual=%b valid=%b",which_case,target,symbols[target],{vif.dp,vif.dm},vif.tx_valid))
    `uvm_info("TX_RESET_TARGET",$sformatf("speed=%0d case=%0d target_symbol=%0d expected=%b actual=%b valid=%b",vif.phy_speed,which_case,target,symbols[target],{vif.dp,vif.dm},vif.tx_valid),UVM_LOW)
    vif.rst_n=0;
    repeat(20) @(negedge vif.clk);
    if(vif.tx_valid !== 1'b0 || vif.rx_valid !== 1'b0 || vif.rx_active !== 1'b0)
      `uvm_error("TX_RESET_OUTPUTS",$sformatf("case=%0d valid=%b rx_valid=%b rx_active=%b",which_case,vif.tx_valid,vif.rx_valid,vif.rx_active))

    // Reset/reconnect without changing the selected capability and check
    // both post-reset paths through the existing scoreboard.
    configure_speed(capability);
    before_rx=env.scb.rx_observed.size(); before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1 || env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("TX_RESET_RECOVERY",$sformatf("case=%0d RX=%0d TX=%0d",which_case,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx))
    `uvm_info("TX_RESET_RESULT",$sformatf("case=%0d symbol=%0d RX=%0d TX=%0d",which_case,target,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int capability;
    phase.raise_objection(this);
    initialize();
    capability=int'(vif.speed);
    for(int which_case=0;which_case<4;which_case++)
      reset_at_symbol(which_case,capability);
    `uvm_info("TX_RESET_SUMMARY",$sformatf("Completed four reset-symbol cases for capability=%0d",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-42: measure the actual peer first-symbol phase relative to the last
// enabled SIE edge. This is a digital clock-phase matrix, not analog jitter.
class usb_phy_rx_sie_phase_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_sie_phase_matrix_test)

  covergroup rx_phase_cg with function sample(int speed,int phase_index,int length_case);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:7]};}
    cp_length: coverpoint length_case {bins one={0}; bins three={1}; bins sixteen={2};}
    speed_phase_length: cross cp_speed,cp_phase,cp_length;
  endgroup

  function new(string n,uvm_component p);
    super.new(n,p);
    rx_phase_cg=new();
  endfunction

  task run_phase(uvm_phase phase);
    longint signed last_enabled_cycle;
    bit enable_monitor_done, source_done, captured;
    bit seen[3][8];
    int length, observed_phase, before_rx, guard;
    logic [1:0] idle;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== vif.speed)
      `uvm_fatal("RX_PHASE_SETUP","PHY operating speed differs from configured capability")
    idle=(vif.phy_speed==HS)?2'b00:usb_model::symbol(vif.phy_speed,1);
    foreach(seen[i,j]) seen[i][j]=0;
    last_enabled_cycle=-1; enable_monitor_done=0;
    // Capture the actual enable sampled by RTL before the posedge updates.
    fork
      begin : observe_sie_enable
        while(!enable_monitor_done) begin
          @(posedge vif.clk);
          if(vif.rst_n === 1'b1 && vif.sie_clk_en === 1'b1)
            last_enabled_cycle=longint'(vif.cycle_count);
        end
      end
    join_none
    repeat(16) @(negedge vif.clk);

    for(int size_case=0;size_case<3;size_case++) begin
      case(size_case) 0:length=1; 1:length=3; default:length=16; endcase
      for(int requested_phase=0;requested_phase<8;requested_phase++) begin
        // Vary launch across eight PHY clocks; report the measured phase,
        // not this scheduling offset, as coverage.
        while((vif.cycle_count%8)!=requested_phase) @(negedge vif.clk);
        if({vif.analog_dp,vif.analog_dm} !== idle)
          `uvm_fatal("RX_PHASE_IDLE","Peer input was not at the expected idle state before launch")
        p=packet(8'h55,length); p.speed=vif.phy_speed;
        before_rx=env.scb.rx_observed.size();
        source_done=0; captured=0; observed_phase=-1;
        fork
          begin
            send_rx(p);
            source_done=1;
          end
          begin
            guard=0;
            while(!captured && !source_done && guard<500000) begin
              @(negedge vif.clk); #1fs; guard++;
              if({vif.analog_dp,vif.analog_dm} !== idle) begin
                if($isunknown({vif.analog_dp,vif.analog_dm}) || last_enabled_cycle<0)
                  `uvm_error("RX_PHASE_OBSERVE","Unknown line state or no SIE enable before first transition")
                else begin
                  // cycle_count increments on each posedge via NBA, whereas
                  // last_enabled_cycle records its pre-NBA value.
                  observed_phase=int'((longint'(vif.cycle_count)-last_enabled_cycle-1)%8);
                  captured=1;
                end
              end
            end
          end
        join
        if(!captured || observed_phase<0 || observed_phase>7)
          `uvm_error("RX_PHASE_MISSING",$sformatf("No valid first-transition phase for length=%0d launch=%0d",length,requested_phase))
        else begin
          seen[size_case][observed_phase]=1;
          rx_phase_cg.sample(int'(vif.phy_speed),observed_phase,size_case);
        end
        if(env.scb.rx_observed.size()!=before_rx+1)
          `uvm_error("RX_PHASE_PACKET",$sformatf("length=%0d launch=%0d observed packets=%0d",length,requested_phase,env.scb.rx_observed.size()-before_rx))
        `uvm_info("RX_PHASE_RESULT",$sformatf("speed=%0d bytes=%0d launch=%0d measured_phase=%0d packets=%0d",vif.phy_speed,length,requested_phase,observed_phase,env.scb.rx_observed.size()-before_rx),UVM_LOW)
      end
    end
    for(int size_case=0;size_case<3;size_case++)
      for(int phase_index=0;phase_index<8;phase_index++)
        if(!seen[size_case][phase_index])
          `uvm_error("RX_PHASE_COVER",$sformatf("No measured phase=%0d for length_case=%0d",phase_index,size_case))
    enable_monitor_done=1;
    wait fork;
    `uvm_info("RX_PHASE_SUMMARY","Completed peer first-transition phase matrix",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// PHY-12/19: directly observe elastic-buffer physical pointer wrap while
// nominal packets are checked by the existing scoreboard and EB checker.
class usb_phy_eb_pointer_wrap_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_eb_pointer_wrap_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    string wr_path,rd_path;
    uvm_hdl_data_t wr_bits,rd_bits;
    int depth, wr_value, rd_value, last_wr_index, last_rd_index;
    int expected_level, wr_wraps, rd_wraps, samples, level_errors, before_rx;
    bit monitor_done, first_sample;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    depth=16;
    if($value$plusargs("EB_WRAP_DEPTH=%d",depth)) begin end
    if(depth<8 || (depth & (depth-1))!=0)
      `uvm_fatal("EB_WRAP_DEPTH","EB_WRAP_DEPTH must match the elaborated power-of-two EB_DEPTH (minimum 8)")
    wr_path="top_tb.dut.dut_rx.u_eb.wr_ptr";
    rd_path="top_tb.dut.dut_rx.u_eb.rd_ptr";
    if($value$plusargs("EB_WR_PTR_PATH=%s",wr_path)) begin end
    if($value$plusargs("EB_RD_PTR_PATH=%s",rd_path)) begin end
    if(!uvm_hdl_check_path(wr_path) || !uvm_hdl_check_path(rd_path))
      `uvm_fatal("EB_WRAP_PATH",$sformatf("Cannot access pointer paths: %s and %s",wr_path,rd_path))

    monitor_done=0; first_sample=1; wr_wraps=0; rd_wraps=0;
    samples=0; level_errors=0; last_wr_index=0; last_rd_index=0;
    fork
      begin : observe_pointers
        while(!monitor_done) begin
          @(posedge vif.clk); #1fs;
          if(vif.rst_n === 1'b1) begin
            if(!uvm_hdl_read(wr_path,wr_bits) || !uvm_hdl_read(rd_path,rd_bits))
              `uvm_fatal("EB_WRAP_READ","Unable to read elastic-buffer pointers")
            if($isunknown(wr_bits[31:0]) || $isunknown(rd_bits[31:0]) ||
               $isunknown(vif.phy01_eb_level)) begin
              level_errors++;
              if(level_errors==1) `uvm_error("EB_WRAP_UNKNOWN","Unknown pointer or level")
            end else begin
              wr_value=int'(wr_bits[31:0]); rd_value=int'(rd_bits[31:0]);
              expected_level=(wr_value-rd_value)&(2*depth-1);
              if(vif.phy01_eb_level !== expected_level || expected_level>depth) begin
                level_errors++;
                if(level_errors==1)
                  `uvm_error("EB_WRAP_LEVEL",$sformatf("wr=%0d rd=%0d expected=%0d observed=%0d depth=%0d",wr_value,rd_value,expected_level,vif.phy01_eb_level,depth))
              end
              if(!first_sample) begin
                if((wr_value%depth)<last_wr_index) wr_wraps++;
                if((rd_value%depth)<last_rd_index) rd_wraps++;
              end
              last_wr_index=wr_value%depth; last_rd_index=rd_value%depth;
              first_sample=0; samples++;
            end
          end
        end
      end
    join_none

    // The default depth is 16: these packets move more than 16 tokens.
    // For larger configured depths, repeat the sequence enough to wrap.
    for(int round=0;round<(depth/8+2);round++) begin
      for(int size_case=0;size_case<4;size_case++) begin
        int length;
        case(size_case) 0:length=1; 1:length=2; 2:length=3; default:length=16; endcase
        p=packet(byte'(round+size_case),length); p.speed=vif.phy_speed;
        before_rx=env.scb.rx_observed.size();
        send_rx(p);
        if(env.scb.rx_observed.size()!=before_rx+1)
          `uvm_error("EB_WRAP_RX",$sformatf("round=%0d length=%0d observed=%0d",round,length,env.scb.rx_observed.size()-before_rx))
        if(vif.rx_eb_overflow !== 1'b0)
          `uvm_error("EB_WRAP_OVERFLOW",$sformatf("Unexpected overflow after round=%0d length=%0d",round,length))
      end
    end
    repeat(64) @(negedge vif.clk);
    monitor_done=1;
    wait fork;
    if(samples==0 || wr_wraps==0 || rd_wraps==0)
      `uvm_error("EB_WRAP_MISSING",$sformatf("samples=%0d write_wraps=%0d read_wraps=%0d",samples,wr_wraps,rd_wraps))
    if(vif.phy01_eb_level !== 0)
      `uvm_error("EB_WRAP_NOT_EMPTY",$sformatf("Final buffer level=%0d",vif.phy01_eb_level))
    `uvm_info("EB_WRAP_RESULT",$sformatf("speed=%0d depth=%0d samples=%0d write_wraps=%0d read_wraps=%0d level_errors=%0d",vif.speed,depth,samples,wr_wraps,rd_wraps,level_errors),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
