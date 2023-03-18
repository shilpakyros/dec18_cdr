// PHY-18 LS/FS fixed-capability randomized CDR stimulus.
// Include after usb_fault_tests.sv within usb_tb_pkg.
// HS retimer timing is covered separately; this test makes no HS jitter claim.
class usb_phy_cdr_fixed_random_test extends usb_phy_cdr_random_timing_test;
  `uvm_component_utils(usb_phy_cdr_fixed_random_test)

  function new(string name, uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    speed_t capability;
    int n, pattern, phase_index, rate_choice, len, before_rx;
    int strobes, total_strobes, glitch_count;
    int pattern_hits[4], phase_hits[8], rate_hits[3], jitter_hits[2];
    int jitter_choice;
    real ppm, jitter_ps, phase_ps;
    bit driving, unknown_strobe;

    phase.raise_objection(this);
    initialize();
    capability=vif.speed;
    if (capability != LS && capability != FS)
      `uvm_fatal("PHY18_CDR_SCOPE", "Run with USB_SPEED=0 or 1; HS retimer is separate")
    n=50;
    if ($value$plusargs("PACKETS=%d",n)) begin end
    if (n<1) `uvm_fatal("PHY18_CDR_COUNT", "PACKETS must be positive")
    foreach(pattern_hits[i]) pattern_hits[i]=0;
    foreach(phase_hits[i]) phase_hits[i]=0;
    foreach(rate_hits[i]) rate_hits[i]=0;
    foreach(jitter_hits[i]) jitter_hits[i]=0;
    total_strobes=0; glitch_count=0;

    for(int i=0;i<n;i++) begin
      if (vif.speed !== capability || vif.phy_speed !== capability)
        `uvm_fatal("PHY18_CDR_SPEED", "Capability or active speed changed")
      if ($urandom_range(3,0)==0) begin
        before_rx=env.scb.rx_observed.size();
        idle_glitch();
        repeat(4000) @(negedge vif.clk);
        if (env.scb.rx_observed.size()!=before_rx || vif.rx_active!==1'b0)
          `uvm_error("PHY18_CDR_GLITCH", "Idle glitch produced an RX packet or left RX active")
        glitch_count++;
      end
      pattern=$urandom_range(3,0);
      phase_index=$urandom_range(7,0);
      rate_choice=$urandom_range(2,0);
      jitter_choice=$urandom_range(1,0);
      len=$urandom_range(16,8);
      case(rate_choice)
        0: ppm=-250.0;
        1: ppm=0.0;
        default: ppm=250.0;
      endcase
      jitter_ps=jitter_choice ? 20.0 : 0.0;
      phase_ps=phase_index*250.0;
      p=packet(8'h00,len);
      for(int b=0;b<len;b++) begin
        case(pattern)
          0:p.data[b]=8'h55;
          1:p.data[b]=8'haa;
          2:p.data[b]=8'hff;
          default:p.data[b]=byte'($urandom_range(255,0));
        endcase
      end
      before_rx=env.scb.rx_observed.size();
      strobes=0; unknown_strobe=0; driving=1;
      fork
        begin
          // timed_packet publishes expected data, drives the input and waits
          // for the existing receive and elastic-buffer paths to settle.
          timed_packet(p,ppm,jitter_ps,phase_ps);
          driving=0;
        end
        begin
          while(driving) begin
            @(posedge vif.clk);
            #1fs;
            if(vif.cdr_strobe===1'b1) strobes++;
            else if(vif.cdr_strobe!==1'b0) unknown_strobe=1;
          end
        end
      join
      if(strobes==0 || unknown_strobe)
        `uvm_error("PHY18_CDR_STROBE", $sformatf("case=%0d count=%0d unknown=%0b",i,strobes,unknown_strobe))
      if(env.scb.rx_observed.size()!=before_rx+1)
        `uvm_error("PHY18_CDR_PACKET", $sformatf("case=%0d expected one RX packet, observed=%0d",i,env.scb.rx_observed.size()-before_rx))
      pattern_hits[pattern]++; phase_hits[phase_index]++;
      rate_hits[rate_choice]++; jitter_hits[jitter_choice]++;
      total_strobes+=strobes;
      `uvm_info("PHY18_CDR_CASE", $sformatf("speed=%0d case=%0d pattern=%0d phase_ps=%0.1f period_offset_ppm=%0.1f jitter_ps=%0.1f bytes=%0d strobes=%0d",capability,i,pattern,phase_ps,ppm,jitter_ps,len,strobes), UVM_LOW)
    end
    foreach(pattern_hits[i]) `uvm_info("PHY18_CDR_PATTERN",$sformatf("pattern=%0d count=%0d",i,pattern_hits[i]),UVM_LOW)
    foreach(phase_hits[i]) `uvm_info("PHY18_CDR_PHASE",$sformatf("phase=%0d count=%0d",i,phase_hits[i]),UVM_LOW)
    foreach(rate_hits[i]) `uvm_info("PHY18_CDR_RATE",$sformatf("rate_case=%0d count=%0d",i,rate_hits[i]),UVM_LOW)
    foreach(jitter_hits[i]) `uvm_info("PHY18_CDR_JITTER",$sformatf("jitter_case=%0d count=%0d",i,jitter_hits[i]),UVM_LOW)
    `uvm_info("PHY18_CDR_SUMMARY",$sformatf("capability=%0d packets=%0d glitches=%0d total_strobes=%0d",capability,n,glitch_count,total_strobes),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
