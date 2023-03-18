// PHY-15: randomized TX traffic with a fixed capability per simulation.
// Include after usb_tests.sv inside usb_tb_pkg. The inherited scoreboard
// checks source/SIE/wire traffic and the existing SIE assertion checks stalls.
class usb_phy_tx_fixed_random_test extends usb_phy_tx_random_traffic_test;
  `uvm_component_utils(usb_phy_tx_fixed_random_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    speed_t capability;
    int n, len, pattern, offset, before_requests, initial_violations;
    int pattern_hits[6], phase_hits[8];
    int sof_count;
    bit monitor_running;

    phase.raise_objection(this);
    initialize();
    capability = vif.speed;
    n = 500;
    if ($value$plusargs("PACKETS=%d", n)) begin end
    if (n < 1) `uvm_fatal("PHY15_COUNT", "PACKETS must be positive")
    if (n < 500)
      `uvm_warning("PHY15_SHORT", "Fewer than 500 packets: this is a smoke run, not the full PHY-15 run")
    foreach (pattern_hits[i]) pattern_hits[i] = 0;
    foreach (phase_hits[i]) phase_hits[i] = 0;
    sof_count = 0;
    initial_violations = vif.sie_violation_count;
    monitor_running = 1;

    fork
      begin : capability_monitor
        while (monitor_running) begin
          @(negedge vif.clk);
          if (vif.speed !== capability)
            `uvm_error("PHY15_CAPABILITY", $sformatf("Capability changed: initial=%0d current=%0d", capability, vif.speed))
          if (vif.phy_speed !== capability)
            `uvm_error("PHY15_ACTIVE_SPEED", $sformatf("Active speed changed: expected=%0d current=%0d", capability, vif.phy_speed))
        end
      end
      begin : packet_stimulus
        for (int i=0; i<n; i++) begin
          // Stress stream length counts bytes accepted by SIE. These are PHY
          // data bytes; the test does not claim every stream is a USB packet.
          len = $urandom_range(256, 1);
          pattern = $urandom_range(5, 0);
          if (capability == HS && $urandom_range(15, 0) == 0) begin
            p = make_hs_sof();
            sof_count++;
          end else begin
            p = packet(8'h00, len);
            for (int b=0; b<len; b++) begin
              case (pattern)
                0: p.data[b] = 8'h00;
                1: p.data[b] = 8'hff;
                2: p.data[b] = (b%2) ? 8'haa : 8'h55;
                3: p.data[b] = byte'(8'h01 << (b%8));
                4: p.data[b] = 8'h7f;
                default: p.data[b] = byte'($urandom_range(255, 0));
              endcase
            end
            pattern_hits[pattern]++;
          end
          p.gap_clks = (capability == HS) ? 0 : (($urandom_range(1,0)==0) ? 0 : 16);
          offset = $urandom_range(7, 0);
          while ((vif.cycle_count % 8) != ((offset+7) % 8)) @(negedge vif.clk);
          before_requests = env.scb.tx_requested.size();
          send_tx(p);
          if (env.scb.tx_requested.size() != before_requests+1)
            `uvm_error("PHY15_REQUEST", $sformatf("Packet %0d did not produce exactly one SIE request", i))
          else if ((env.scb.tx_requested[before_requests].present_cycle % 8) != offset)
            `uvm_error("PHY15_PHASE", $sformatf("Packet %0d expected phase=%0d observed=%0d", i, offset, env.scb.tx_requested[before_requests].present_cycle % 8))
          else phase_hits[offset]++;
        end
        monitor_running = 0;
      end
    join

    if (vif.sie_violation_count != initial_violations)
      `uvm_error("PHY15_SIE", $sformatf("SIE stability violations before=%0d after=%0d", initial_violations, vif.sie_violation_count))
    foreach (pattern_hits[i])
      `uvm_info("PHY15_PATTERN", $sformatf("speed=%0d pattern=%0d count=%0d", capability, i, pattern_hits[i]), UVM_LOW)
    foreach (phase_hits[i])
      `uvm_info("PHY15_PHASE_HITS", $sformatf("speed=%0d phase=%0d count=%0d", capability, i, phase_hits[i]), UVM_LOW)
    `uvm_info("PHY15_FIXED_SUMMARY", $sformatf("capability=%0d packets=%0d hs_sof=%0d", capability, n, sof_count), UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
