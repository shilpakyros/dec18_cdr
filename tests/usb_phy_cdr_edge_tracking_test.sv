// PHY-18: LS/FS tracking after each detected line transition.
// Include after usb_fault_tests.sv in usb_tb_pkg. The CDR architecture
// specifies that registered strobe follows edge_detect by OSR/2+1 clocks.
class usb_phy_cdr_edge_tracking_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_edge_tracking_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_tracking_case(int input_phase, byte unsigned pattern);
    usb_packet p;
    int expected_delay, cycle, edge_cycle, edge_count, checked_edges, errors;
    bit finished, pending, previous_strobe;
    expected_delay=(vif.speed==LS)?161:21;
    p=packet(pattern,16);
    cycle=0; edge_cycle=-1; edge_count=0; checked_edges=0; errors=0;
    finished=0; pending=0; previous_strobe=0;
    `uvm_info("CDR_TRACK_CASE",$sformatf("speed=%0d phase_ps=%0d pattern=%02x expected_delay=%0d",vif.speed,input_phase*500,pattern,expected_delay),UVM_LOW)
    fork
      begin
        timed_packet(p,0.0,0.0,input_phase*500.0);
        finished=1;
      end
      begin
        // Compare registered observations after NBA, matching the existing
        // first-strobe test. Strobes free-run after acquisition, so only
        // strobes following an actual edge are assigned a delay check.
        while(!finished) begin
          @(posedge vif.clk); #1fs; cycle++;
          if(vif.cdr_edge_detect!==1'b0 && vif.cdr_edge_detect!==1'b1) begin
            errors++;
            `uvm_error("CDR_TRACK_EDGE_X","edge_detect is unknown")
          end
          if(vif.cdr_strobe!==1'b0 && vif.cdr_strobe!==1'b1) begin
            errors++;
            `uvm_error("CDR_TRACK_STROBE_X","cdr_strobe is unknown")
          end
          if(vif.cdr_strobe===1'b1 && previous_strobe) begin
            errors++;
            `uvm_error("CDR_TRACK_PULSE","cdr_strobe stayed high for consecutive PHY clocks")
          end
          previous_strobe=(vif.cdr_strobe===1'b1);
          if(vif.cdr_edge_detect===1'b1) begin
            if(pending) begin
              errors++;
              `uvm_error("CDR_TRACK_NEW_EDGE",$sformatf("New edge arrived %0d clocks after prior edge without its checked strobe",cycle-edge_cycle))
            end
            edge_cycle=cycle; edge_count++; pending=1;
          end
          if(pending && vif.cdr_strobe===1'b1) begin
            // The first edge after reset has no previous free-running
            // strobe; subsequent nominal symbols are at least one bit long.
            if(cycle-edge_cycle!=expected_delay) begin
              errors++;
              `uvm_error("CDR_TRACK_DELAY",$sformatf("edge=%0d expected_delay=%0d observed_delay=%0d",edge_count,expected_delay,cycle-edge_cycle))
            end
            checked_edges++; pending=0;
          end
          if(pending && cycle-edge_cycle>expected_delay) begin
            errors++;
            `uvm_error("CDR_TRACK_MISSING",$sformatf("edge=%0d no strobe within %0d clocks",edge_count,expected_delay))
            pending=0;
          end
        end
      end
    join
    if(pending || edge_count<8 || checked_edges!=edge_count)
      `uvm_error("CDR_TRACK_COVER",$sformatf("edges=%0d checked=%0d pending=%b",edge_count,checked_edges,pending))
    `uvm_info("CDR_TRACK_RESULT",$sformatf("speed=%0d phase_ps=%0d pattern=%02x edges=%0d checked=%0d errors=%0d",vif.speed,input_phase*500,pattern,edge_count,checked_edges,errors),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    bit first;
    byte unsigned patterns[2];
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("CDR_TRACK_SCOPE","Use USB_SPEED=0 or 1; HS is a separate retimer")
    patterns[0]=8'h55; patterns[1]=8'hff; first=1;
    for(int phase_index=0;phase_index<4;phase_index++)
      foreach(patterns[i]) begin
        // Reset before each case so idle free-running strobes cannot be
        // confused with the first strobe after the new packet's first edge.
        if(!first) configure_speed(int'(capability));
        first=0;
        run_tracking_case(phase_index,patterns[i]);
      end
    `uvm_info("CDR_TRACK_SUMMARY",$sformatf("speed=%0d cases=8",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
