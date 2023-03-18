// PHY-16: fixed-capability randomized valid RX traffic.
// Include this file after usb_tests.sv inside usb_tb_pkg.
class usb_phy_rx_fixed_random_test extends usb_phy_rx_random_packet_test;
  `uvm_component_utils(usb_phy_rx_fixed_random_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  // Encoded source is published before the first wire symbol. LS/FS input
  // phase is relative to a PHY falling edge; HS remains edge-aligned because
  // the digital HS retimer does not model asynchronous HS clock recovery.
  task drive_fixed_rx(usb_packet p, int phase_index, int extra_idle_clocks);
    logic [1:0] bits[$];
    logic [1:0] idle;
    int cpb;
    real period_ps;
    cpb = usb_model::clocks_per_bit(p.speed);
    period_ps = 2083.333333 * cpb;
    if (p.speed == HS) idle = 2'b00;
    else idle = usb_model::symbol(p.speed, 1);
    usb_model::encode(p, bits);
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    @(negedge vif.clk);
    #(phase_index * 250.0 * 1ps);
    if (p.speed == HS) vif.hs_squelch = 1'b0;
    foreach (bits[i]) begin
      {vif.analog_dp, vif.analog_dm} = bits[i];
      #(period_ps * 1ps);
    end
    {vif.analog_dp, vif.analog_dm} = idle;
    if (p.speed == HS) vif.hs_squelch = 1'b1;
    // Allow receive and elastic-buffer draining before the next frame.
    repeat (4000 + extra_idle_clocks) @(negedge vif.clk);
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p;
    speed_t capability;
    int n, len, pattern, phase_index, extra_idle, sof_count;
    int pattern_hits[6], phase_hits[8];
    bit running;
    phase.raise_objection(this);
    initialize();
    capability = vif.speed;
    n = 500;
    if ($value$plusargs("PACKETS=%d", n)) begin end
    if (n < 1) `uvm_fatal("PHY16_FIXED_COUNT", "PACKETS must be positive")
    if (n < 500)
      `uvm_warning("PHY16_FIXED_SHORT", "Fewer than 500 packets: smoke run only")
    foreach (pattern_hits[i]) pattern_hits[i] = 0;
    foreach (phase_hits[i]) phase_hits[i] = 0;
    sof_count = 0;
    running = 1;
    fork
      begin : observe_receive
        while (running) begin
          @(negedge vif.clk);
          if (vif.speed !== capability || vif.phy_speed !== capability)
            `uvm_error("PHY16_FIXED_SPEED", $sformatf("Expected capability/active=%0d, observed capability=%0d active=%0d", capability, vif.speed, vif.phy_speed))
          if (vif.rx_active === 1'b1 && vif.rx_error !== 1'b0)
            `uvm_error("PHY16_FIXED_RX_ERROR", $sformatf("RX error or unknown during valid traffic: %b", vif.rx_error))
        end
      end
      begin : generate_receive
        for (int i=0; i<n; i++) begin
          pattern = $urandom_range(5, 0);
          len = (capability == LS) ? $urandom_range(8, 1) : $urandom_range(256, 1);
          if (capability == HS && $urandom_range(15, 0) == 0) begin
            p = make_rx_hs_sof();
            sof_count++;
          end else begin
            p = make_rx_data(len, pattern);
            pattern_hits[pattern]++;
          end
          phase_index = (capability == HS) ? 0 : $urandom_range(7, 0);
          phase_hits[phase_index]++;
          extra_idle = $urandom_range(64, 0);
          drive_fixed_rx(p, phase_index, extra_idle);
        end
        running = 0;
      end
    join
    foreach (pattern_hits[i])
      `uvm_info("PHY16_FIXED_PATTERN", $sformatf("speed=%0d pattern=%0d count=%0d", capability, i, pattern_hits[i]), UVM_LOW)
    foreach (phase_hits[i])
      `uvm_info("PHY16_FIXED_PHASE", $sformatf("speed=%0d phase_index=%0d count=%0d", capability, i, phase_hits[i]), UVM_LOW)
    `uvm_info("PHY16_FIXED_SUMMARY", $sformatf("capability=%0d packets=%0d HS_SOF=%0d", capability, n, sof_count), UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
