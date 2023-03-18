// ============================================================
// USB PHY control tests
//
// Classes:
//   usb_phy_attach_chirp_integration_test
//   usb_phy_suspend_resume_wakeup_test
//   usb_phy_hs_test_modes_test
//   usb_phy_control_rx_drain_test
//
// This file uses the existing package timescale and environment.
// ============================================================


// ============================================================
// Attach, reset, chirp and fallback test
// ============================================================

class usb_phy_attach_chirp_integration_test extends usb_base_test;

  `uvm_component_utils(usb_phy_attach_chirp_integration_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task bad_hub_chirp(int kind);

    int guard;
    int count;

    vif.diag_mode = 1;
    env.sie.mon.fault_mode = 1;

    @(negedge vif.clk);

    vif.rst_n      = 0;
    vif.connect_en = 0;
    vif.hs_squelch = 1;

    {vif.analog_dp, vif.analog_dm} = 2'b10;

    repeat (24)
      @(negedge vif.clk);

    vif.rst_n      = 1;
    vif.connect_en = 1;

    repeat (80)
      @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    guard = 0;

    while (vif.chirp_k_en !== 1'b1 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.chirp_k_en !== 1'b1) begin
      `uvm_fatal(
        "BAD_CHIRP_START",
        "Device Chirp K did not start"
      )
    end

    guard = 0;

    while (vif.chirp_k_en === 1'b1 &&
           guard < 480 * 1500) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.chirp_k_en !== 1'b0) begin
      `uvm_fatal(
        "BAD_CHIRP_END",
        "Device Chirp K did not stop"
      )
    end

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    repeat (480 * 5)
      @(negedge vif.clk);

    count = (kind == 0) ? 3 :
            (kind == 1) ? 4 :
                          6;

    for (int i = 0; i < count; i++) begin

      if (kind == 1) begin
        {vif.analog_dp, vif.analog_dm} =
          (i % 2 == 0) ? 2'b10 : 2'b01;
      end else begin
        {vif.analog_dp, vif.analog_dm} =
          (i % 2 == 0) ? 2'b01 : 2'b10;
      end

      if (kind == 2)
        repeat (480) @(negedge vif.clk);
      else
        repeat (480 * 40) @(negedge vif.clk);

      if (vif.phy_speed === HS ||
          vif.hs_term_en === 1'b1) begin

        `uvm_error(
          "BAD_CHIRP_ACCEPT",
          $sformatf(
            "Invalid hub chirp sequence %0d caused HS entry",
            kind
          )
        )

      end

    end

    {vif.analog_dp, vif.analog_dm} = 2'b10;

    repeat (480 * 2100)
      @(negedge vif.clk);

    if (vif.phy_speed !== FS ||
        vif.pu_en !== 1'b1 ||
        vif.hs_term_en !== 1'b0) begin

      `uvm_error(
        "BAD_CHIRP_FALLBACK",
        $sformatf(
          "Invalid chirp sequence %0d did not result in FS fallback",
          kind
        )
      )

    end

    vif.diag_mode = 0;
    env.sie.mon.fault_mode = 0;

  endtask


  task run_phase(uvm_phase phase);

    int guard;

    realtime start_k;
    realtime end_k;
    realtime clk_start;
    realtime clk_period_ns;
    realtime chirp_duration_us;

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS) begin

      if (vif.phy_speed !== HS ||
          vif.pu_en !== 1'b0 ||
          vif.hs_term_en !== 1'b1) begin

        `uvm_error(
          "ATTACH_HS",
          "Successful initialization did not enter HS"
        )

      end

    end else begin

      if (vif.phy_speed !== vif.speed ||
          vif.pu_en !== 1'b1 ||
          vif.hs_term_en !== 1'b0) begin

        `uvm_error(
          "ATTACH_FSLS",
          "LS/FS attach state or operating speed is incorrect"
        )

      end

    end

    send_rx(packet(8'h35, 3));
    send_tx(packet(8'h69, 3));

    // LS/FS bus reset.

    if (vif.speed != HS) begin

      @(negedge vif.clk);

      {vif.analog_dp, vif.analog_dm} = 2'b00;

      repeat (480 * 5)
        @(negedge vif.clk);

      if (vif.rx_bus_reset !== 1'b1 ||
          vif.chirp_k_en !== 1'b0) begin

        `uvm_error(
          "FSLS_BUS_RESET",
          "Expected LS/FS bus reset without HS chirp"
        )

      end

      {vif.analog_dp, vif.analog_dm} =
        usb_model::symbol(vif.speed, 1);

      repeat (480 * 5)
        @(negedge vif.clk);

      if (vif.rx_bus_reset !== 1'b0 ||
          vif.phy_speed !== vif.speed) begin

        `uvm_error(
          "FSLS_RESET_RELEASE",
          "Bus reset did not clear or operating speed changed"
        )

      end

      send_rx(packet(8'h96, 3));

    end

    // HS chirp timing and no-response fallback.

    if (vif.speed == HS) begin

      vif.diag_mode = 1;
      env.sie.mon.fault_mode = 1;

      @(negedge vif.clk);

      vif.rst_n      = 0;
      vif.connect_en = 0;
      vif.hs_squelch = 1;

      {vif.analog_dp, vif.analog_dm} = 2'b10;

      repeat (24)
        @(negedge vif.clk);

      vif.rst_n      = 1;
      vif.connect_en = 1;

      repeat (80)
        @(negedge vif.clk);

      if (vif.phy_speed !== FS ||
          vif.pu_en !== 1'b1 ||
          vif.hs_term_en !== 1'b0) begin

        `uvm_error(
          "ATTACH_HS_CAP",
          "HS-capable device did not initially attach at FS"
        )

      end

      {vif.analog_dp, vif.analog_dm} = 2'b00;

      guard = 0;

      while (vif.chirp_k_en !== 1'b1 &&
             guard < 480 * 20) begin
        @(negedge vif.clk);
        guard++;
      end

      if (vif.chirp_k_en !== 1'b1) begin
        `uvm_fatal(
          "CHIRP_START",
          "Device Chirp K did not start after reset"
        )
      end

      start_k = $realtime;
      guard = 0;

      while (vif.chirp_k_en === 1'b1 &&
             guard < 480 * 1500) begin
        @(negedge vif.clk);
        guard++;
      end

      end_k = $realtime;

      if (vif.chirp_k_en !== 1'b0) begin
        `uvm_fatal(
          "CHIRP_END",
          "Device Chirp K did not stop"
        )
      end

      chirp_duration_us = (end_k - start_k) / 1us;

      @(negedge vif.clk);
      clk_start = $realtime;

      @(negedge vif.clk);
      clk_period_ns = ($realtime - clk_start) / 1ns;

      `uvm_info(
        "CHIRP_DIAG",
        $sformatf(
          "PHY clock period=%0.6f ns, chirp duration=%0.3f us, chirp clock count=%0d",
          clk_period_ns,
          chirp_duration_us,
          guard
        ),
        UVM_LOW
      )

      if (clk_period_ns < 2.073 ||
          clk_period_ns > 2.093) begin

        `uvm_error(
          "PHY_CLOCK",
          $sformatf(
            "Expected approximately 2.083 ns PHY clock period; measured %0.6f ns",
            clk_period_ns
          )
        )

      end

      if (chirp_duration_us < 1000.0 ||
          chirp_duration_us > 1300.0) begin

        `uvm_error(
          "CHIRP_DURATION",
          $sformatf(
            "Device K duration=%0.3f us; expected 1000 to 1300 us for this test",
            chirp_duration_us
          )
        )

      end

      {vif.analog_dp, vif.analog_dm} = 2'b10;

      repeat (480 * 2100)
        @(negedge vif.clk);

      if (vif.phy_speed !== FS ||
          vif.hs_term_en !== 1'b0 ||
          vif.pu_en !== 1'b1) begin

        `uvm_error(
          "CHIRP_FALLBACK",
          "No-response chirp did not return to FS"
        )

      end

      vif.diag_mode = 0;
      env.sie.mon.fault_mode = 0;

      bad_hub_chirp(0);
      bad_hub_chirp(1);
      bad_hub_chirp(2);

    end

    @(negedge vif.clk);

    vif.connect_en = 0;

    repeat (20)
      @(negedge vif.clk);

    if (vif.pu_en !== 1'b0 ||
        vif.hs_term_en !== 1'b0) begin

      `uvm_error(
        "DETACH",
        "Pull-up or HS termination was not released on disconnect"
      )

    end

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// Suspend, host resume and remote wakeup
// ============================================================

class usb_phy_suspend_resume_wakeup_test extends usb_base_test;

  `uvm_component_utils(usb_phy_suspend_resume_wakeup_test)

  // This records exercised stimulus/observation, not a pass result. Timing
  // and K-duration requirements remain checked independently below.
  covergroup rwu_phase_cg with function sample(int capability, int phase_cycle);
    option.per_instance=1;
    cp_capability: coverpoint capability {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_phase: coverpoint phase_cycle {
      bins at_zero={0}; bins early={[1:119]}; bins quarter={[120:239]};
      bins half={[240:359]}; bins late={[360:478]}; bins last={479};
    }
    capability_phase: cross cp_capability, cp_phase;
  endgroup

  function new(string n, uvm_component p);
    super.new(n, p);
    rwu_phase_cg=new();
  endfunction


  task wait_suspend();

    int guard;

    if (vif.speed == HS) begin

      vif.hs_squelch = 1;
      {vif.analog_dp, vif.analog_dm} = 2'b00;

      guard = 0;

      while (vif.hs_term_en === 1'b1 &&
             guard < 480 * 3200) begin
        @(negedge vif.clk);
        guard++;
      end

      if (vif.hs_term_en !== 1'b0) begin
        `uvm_fatal(
          "HS_REVERT",
          "HS did not revert after the expected idle interval"
        )
      end

      {vif.analog_dp, vif.analog_dm} = 2'b10;

    end

    guard = 0;

    while (vif.suspended !== 1'b1 &&
           guard < 480 * 3300) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b1) begin
      `uvm_fatal(
        "SUSPEND",
        "Suspend did not assert within the test timeout"
      )
    end

  endtask


  task hold_resume_se0_and_check_hs(string scenario);

    realtime se0_start;
    realtime hs_seen_time;
    realtime elapsed_ns;

    bit hs_seen;

    se0_start    = $realtime;
    hs_seen_time = 0.0;
    elapsed_ns   = 0.0;
    hs_seen      = 0;

    if (vif.speed == HS) begin

      if (vif.hs_term_en !== 1'b0)
        `uvm_error(
          "HS_RESUME_START",
          $sformatf(
            "%s: expected HS termination disabled at K-to-SE0; hs_term_en=%b",
            scenario,
            vif.hs_term_en
          )
        )

      if (vif.pu_en !== 1'b1)
        `uvm_error(
          "HS_RESUME_PULLUP_START",
          $sformatf(
            "%s: expected FS pull-up enabled at K-to-SE0; pu_en=%b",
            scenario,
            vif.pu_en
          )
        )

    end

    for (int cycle = 1; cycle <= 640; cycle++) begin

      @(negedge vif.clk);

      if (vif.speed == HS &&
          !hs_seen &&
          vif.hs_term_en === 1'b1) begin

        hs_seen      = 1;
        hs_seen_time = $realtime;
        elapsed_ns   = (hs_seen_time - se0_start) / 1ns;

        `uvm_info(
          "HS_RESUME_TIMING",
          $sformatf(
            "%s: hs_term_en observed after %0.6f ns at PHY clock %0d",
            scenario,
            elapsed_ns,
            cycle
          ),
          UVM_LOW
        )

      end

    end

    if (vif.speed == HS) begin

      if (!hs_seen)
        `uvm_error(
          "HS_RESUME_DEADLINE",
          $sformatf(
            "%s: hs_term_en not observed within 640 clocks",
            scenario
          )
        )

      else if (elapsed_ns > 1333.334)
        `uvm_error(
          "HS_RESUME_LATE",
          $sformatf(
            "%s: hs_term_en observed after %0.6f ns",
            scenario,
            elapsed_ns
          )
        )

      else if (vif.hs_term_en !== 1'b1 ||
               vif.pu_en !== 1'b0)
        `uvm_error(
          "HS_RESUME_UNSTABLE",
          $sformatf(
            "%s: expected hs_term_en=1 and pu_en=0; got %b %b",
            scenario,
            vif.hs_term_en,
            vif.pu_en
          )
        )

      else
        `uvm_info(
          "HS_RESUME_PASS",
          $sformatf(
            "%s: HS termination observed after %0.6f ns",
            scenario,
            elapsed_ns
          ),
          UVM_LOW
        )

    end

  endtask


  // ----------------------------------------------------------
  // False resume and disconnect while suspended
  // ----------------------------------------------------------

  task check_false_resume_and_disconnect();

    logic [1:0] j_state;
    logic [1:0] k_state;

    int guard;

    j_state = (vif.speed == LS) ? 2'b01 : 2'b10;
    k_state = (vif.speed == LS) ? 2'b10 : 2'b01;

    `uvm_info(
      "FALSE_RESUME",
      $sformatf(
        "Starting false-resume scenario at speed=%0d",
        vif.speed
      ),
      UVM_LOW
    )

    wait_suspend();

    if (vif.suspended !== 1'b1) begin
      `uvm_fatal(
        "FALSE_RESUME_SETUP",
        "Device was not suspended before false-resume stimulus"
      )
    end

    // Host drives K until the controller leaves suspend.

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = k_state;

    guard = 0;

    while (vif.suspended !== 1'b0 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b0) begin
      `uvm_fatal(
        "FALSE_RESUME_K",
        "Qualified host K did not cause suspended to deassert"
      )
    end

    `uvm_info(
      "FALSE_RESUME_K",
      "Qualified host K detected; suspended deasserted",
      UVM_LOW
    )

    // Return to J without driving resume-ending SE0.

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = j_state;

    guard = 0;

    while (vif.suspended !== 1'b1 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b1) begin

      `uvm_error(
        "FALSE_RESUME_RETURN",
        "Device did not return to suspend after K returned to J"
      )

    end else begin

      `uvm_info(
        "FALSE_RESUME_PASS",
        "Device returned to suspend after false resume",
        UVM_LOW
      )

    end

    if (vif.resume_k_en !== 1'b0) begin

      `uvm_error(
        "FALSE_RESUME_DEVICE_DRIVE",
        "Device unexpectedly asserted resume_k_en"
      )

    end

    // Disconnect while suspended.

    @(negedge vif.clk);
    vif.connect_en = 1'b0;

    repeat (40)
      @(negedge vif.clk);

    if (vif.pu_en !== 1'b0 ||
        vif.hs_term_en !== 1'b0 ||
        vif.chirp_k_en !== 1'b0 ||
        vif.resume_k_en !== 1'b0) begin

      `uvm_error(
        "SUSPEND_DISCONNECT",
        $sformatf(
          "Controls not released: pu_en=%b hs_term_en=%b chirp_k_en=%b resume_k_en=%b",
          vif.pu_en,
          vif.hs_term_en,
          vif.chirp_k_en,
          vif.resume_k_en
        )
      )

    end else begin

      `uvm_info(
        "SUSPEND_DISCONNECT_PASS",
        "PHY control outputs released after disconnect",
        UVM_LOW
      )

    end

    // Reinitialize the same speed. For HS, configure_speed()
    // performs the existing reset/chirp initialization.

    configure_speed(speed_arg);

    // Confirm clean RX operation after reconnect.

    send_rx(packet(8'h96, 3));

  endtask


  task run_phase(uvm_phase phase);

    int guard;
    int rwu_phase_cycles, rwu_tick_guard;
    bit rwu_tick_seen;
    string rwu_tick_path;
    uvm_hdl_data_t rwu_tick_value;

    realtime idle_start;
    realtime k_start;
    realtime k_stop;

    logic [1:0] j;
    logic [1:0] k;
    bit bus_idle_during_host_k;
    bit bus_idle_during_device_k;

    phase.raise_objection(this);

    rwu_phase_cycles = 0;

    if ($value$plusargs("RWU_PHASE=%d", rwu_phase_cycles)) begin

      if (rwu_phase_cycles < 0 ||
          rwu_phase_cycles > 479)
        `uvm_fatal(
          "RWU_PHASE",
          $sformatf(
            "RWU_PHASE must be 0..479, got %0d",
            rwu_phase_cycles
          )
        )

    end

    `uvm_info(
      "RWU_PHASE",
      $sformatf(
        "Requested tick-to-idle offset: %0d PHY clocks",
        rwu_phase_cycles
      ),
      UVM_LOW
    )

    initialize();

    j = (vif.speed == LS) ? 2'b01 : 2'b10;
    k = (vif.speed == LS) ? 2'b10 : 2'b01;

    // --------------------------------------------------------
    // Host-initiated resume
    // --------------------------------------------------------

    wait_suspend();

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = k;

    guard = 0;

    while (vif.suspended !== 1'b0 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b0) begin
      `uvm_fatal(
        "HOST_RESUME",
        "Host K did not wake the device"
      )
    end

    bus_idle_during_host_k=0;
    repeat (480 * 20000) begin
      @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0) bus_idle_during_host_k=1;
    end
    if(bus_idle_during_host_k)
      `uvm_error("BUS_IDLE_HOST_RESUME", "bus_idle was high or unknown while host K was held")
    `uvm_info("BUS_IDLE_HOST_RESUME",$sformatf("Host K: bus_idle violation=%0b",bus_idle_during_host_k),UVM_LOW)

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    hold_resume_se0_and_check_hs("Host resume");

    if (vif.speed == HS) begin
      {vif.analog_dp, vif.analog_dm} = 2'b00;
      vif.hs_squelch = 1;
    end else begin
      {vif.analog_dp, vif.analog_dm} = j;
    end

    repeat (100)
      @(negedge vif.clk);

    if (vif.phy_speed !== vif.speed) begin

      `uvm_error(
        "RESUME_SPEED",
        "Previous operating speed was not restored after resume"
      )

    end

    send_rx(packet(8'h5a, 3));

    // --------------------------------------------------------
    // Remote wakeup
    // --------------------------------------------------------

    @(negedge vif.clk);
    if (vif.speed == HS)
      vif.hs_squelch = 0;
    else
      {vif.analog_dp, vif.analog_dm} = k;
    repeat (16) @(negedge vif.clk);

    // Align the end of activity to an observed controller tick. The tick is
    // sampled after its registered update at a falling edge. Keeping activity
    // asserted through tick alignment and the phase offset takes less than
    // two microseconds plus 16 clocks, below the 2.5-us resume filter.
    rwu_tick_path="top_tb.dut.u_spd.tick_us";
    if($value$plusargs("RWU_TICK_PATH=%s",rwu_tick_path)) begin end
    if(!uvm_hdl_check_path(rwu_tick_path))
      `uvm_fatal("RWU_TICK_PATH",$sformatf("Cannot access %s",rwu_tick_path))
    rwu_tick_seen=0; rwu_tick_guard=0;
    while(!rwu_tick_seen && rwu_tick_guard<960) begin
      @(negedge vif.clk); rwu_tick_guard++;
      if(!uvm_hdl_read(rwu_tick_path,rwu_tick_value))
        `uvm_fatal("RWU_TICK_READ",$sformatf("Cannot read %s",rwu_tick_path))
      if(rwu_tick_value[0] === 1'b1) rwu_tick_seen=1;
      else if(rwu_tick_value[0] !== 1'b0)
        `uvm_fatal("RWU_TICK_UNKNOWN","Controller microsecond tick is unknown")
    end
    if(!rwu_tick_seen)
      `uvm_fatal("RWU_TICK_TIMEOUT","No microsecond tick observed while activity was held")
    repeat(rwu_phase_cycles) @(negedge vif.clk);
    // From the tick-sampling negedge to this release, exactly the requested
    // number of PHY clocks have elapsed (0..479).
    if (vif.speed == HS)
      vif.hs_squelch = 1;
    else
      {vif.analog_dp, vif.analog_dm} = j;
    idle_start = $realtime;
    `uvm_info("RWU_PHASE_ALIGN",$sformatf("capability=%0d observed_tick_to_idle_clocks=%0d",vif.speed,rwu_phase_cycles),UVM_LOW)

    wait_suspend();

    @(negedge vif.clk);
    vif.wakeup_req = 1;

    @(negedge vif.clk);
    vif.wakeup_req = 0;

    guard = 0;

    while (vif.resume_k_en !== 1'b1 &&
           guard < 480 * 6000) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.resume_k_en !== 1'b1) begin
      `uvm_fatal(
        "RWU_START",
        "Remote-wakeup K did not start"
      )
    end

    k_start = $realtime;
    rwu_phase_cg.sample(int'(vif.speed),rwu_phase_cycles);
    `uvm_info("RWU_PHASE_SAMPLE",$sformatf("capability=%0d observed_tick_to_idle_clocks=%0d",vif.speed,rwu_phase_cycles),UVM_LOW)
    bus_idle_during_device_k=(vif.bus_idle !== 1'b0);

    vif.diag_mode = 1;

    // Existing strict 5 ms minimum check.
    // Constants rely on the existing 1 ps package time unit.

    if (k_start - idle_start < 5_000_000_000.0) begin

      `uvm_error(
        "RWU_EARLY",
        $sformatf(
          "Device K began %0.6f ms after driven idle boundary; minimum is 5 ms",
          (k_start - idle_start) / 1_000_000_000.0
        )
      )

    end

    if (vif.tx_valid !== 1'b1 ||
        {vif.dp, vif.dm} !== k) begin

      `uvm_error(
        "RWU_DRIVE",
        "Expected the device to drive resume K"
      )

    end

    {vif.analog_dp, vif.analog_dm} = k;

    guard = 0;

    while (vif.resume_k_en === 1'b1 &&
           guard < 480 * 16000) begin
      @(negedge vif.clk);
      guard++;
      if(vif.resume_k_en === 1'b1 && vif.bus_idle !== 1'b0)
        bus_idle_during_device_k=1;
    end

    if(bus_idle_during_device_k)
      `uvm_error("BUS_IDLE_REMOTE_K", "bus_idle was high or unknown at start or during device resume K")
    `uvm_info("BUS_IDLE_REMOTE_K",$sformatf("Device K: bus_idle violation=%0b",bus_idle_during_device_k),UVM_LOW)

    k_stop = $realtime;

    if (vif.resume_k_en !== 1'b0) begin
      `uvm_fatal(
        "RWU_END",
        "Remote-wakeup K did not end"
      )
    end

    if (k_stop - k_start < 1_000_000_000.0 ||
        k_stop - k_start > 15_000_000_000.0) begin

      `uvm_error(
        "RWU_WIDTH",
        $sformatf(
          "Remote-wakeup K duration %0.3f ms",
          (k_stop - k_start) / 1_000_000_000.0
        )
      )

    end

    `uvm_info(
      "RWU_TIMING",
      $sformatf(
        "Idle boundary to device K: %0.6f ms; K width: %0.3f ms",
        (k_start - idle_start) / 1_000_000_000.0,
        (k_stop - k_start) / 1_000_000_000.0
      ),
      UVM_LOW
    )

    // Model host takeover and continued resume.

    repeat (480 * 20000)
      @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    hold_resume_se0_and_check_hs("Remote wakeup resume");

    if (vif.speed == HS)
      {vif.analog_dp, vif.analog_dm} = 2'b00;
    else
      {vif.analog_dp, vif.analog_dm} = j;

    repeat (100)
      @(negedge vif.clk);

    vif.diag_mode = 0;

    if (vif.phy_speed !== vif.speed) begin

      `uvm_error(
        "RWU_SPEED",
        "Operating speed was not restored after remote wakeup"
      )

    end

    send_rx(packet(8'hc3, 3));

    // Added scenario.

    check_false_resume_and_disconnect();

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// HS test modes
// ============================================================

// Check the project contract that wakeup_req is edge-qualified only while
// suspended. A request made in active state must not become a later wakeup.
class usb_phy_rwu_active_request_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rwu_active_request_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    logic [1:0] j_state,k_state;
    int guard, k_clocks, first_idle_clear;
    bit was_hs, switched_to_j, unwanted_k;
    bit idle_unknown, idle_rose_after_clear, disabled_edge_change, idle_low_seen;
    logic idle_at_k_observation, idle_before_edge, enable_at_edge;
    logic raw_idle_previous;
    bit raw_previous_seen, raw_k_seen;
    string raw_idle_path;
    uvm_hdl_data_t raw_idle_value;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    was_hs=(vif.speed==HS);
    if(vif.suspended !== 1'b0 || vif.phy_speed !== vif.speed)
      `uvm_fatal("RWU_ACTIVE_SETUP","Expected an active PHY at its negotiated speed")
    if(vif.speed==LS) begin j_state=2'b01; k_state=2'b10; end
    else begin j_state=2'b10; k_state=2'b01; end

    // Pulse wakeup_req while active and before any suspend entry.
    @(negedge vif.clk); vif.wakeup_req=1;
    repeat(4) @(negedge vif.clk);
    vif.wakeup_req=0;
    repeat(64) @(negedge vif.clk);
    if(vif.resume_k_en !== 1'b0)
      `uvm_error("RWU_ACTIVE_DRIVE","Active-state wakeup request caused device K")
    `uvm_info("RWU_ACTIVE_PULSE",$sformatf("capability=%0d pulse_clocks=4",vif.speed),UVM_LOW)

    // Establish quiet HS or FS/LS J and observe through the idle threshold.
    if(was_hs) begin
      {vif.analog_dp,vif.analog_dm}=2'b00; vif.hs_squelch=1;
      switched_to_j=0;
    end else begin
      {vif.analog_dp,vif.analog_dm}=j_state;
      switched_to_j=1;
    end
    unwanted_k=0; guard=0;
    while((vif.suspended !== 1'b1 || vif.bus_idle !== 1'b1) && guard<480*9000) begin
      @(negedge vif.clk); guard++;
      if(vif.resume_k_en !== 1'b0) unwanted_k=1;
      if(was_hs && !switched_to_j && vif.hs_term_en === 1'b0) begin
        {vif.analog_dp,vif.analog_dm}=j_state;
        switched_to_j=1;
      end
    end
    if(vif.suspended !== 1'b1 || vif.bus_idle !== 1'b1)
      `uvm_fatal("RWU_ACTIVE_IDLE","Suspend and bus_idle were not reached after the active request")
    // Give the state machine time to expose a mistakenly queued request.
    repeat(480*100) begin
      @(negedge vif.clk);
      if(vif.resume_k_en !== 1'b0) unwanted_k=1;
    end
    if(unwanted_k)
      `uvm_error("RWU_ACTIVE_QUEUED","Active-state request caused or preceded an unexpected later device K")
    `uvm_info("RWU_ACTIVE_IGNORED",$sformatf("capability=%0d idle_clocks=%0d unwanted_k=%0b",vif.speed,guard,unwanted_k),UVM_LOW)

    // Wakeup K is signaling rather than an SIE packet. Suppress collection
    // by the packet monitors while continuing explicit line/timing checks.
    @(negedge vif.clk); vif.diag_mode=1;
    // Verify the controller's registered output at the actual clock edge,
    // independently of the SIE-registered public bus_idle observation.
    raw_idle_path="top_tb.dut.bus_idle_fsm";
    if($value$plusargs("RWU_RAW_IDLE_PATH=%s",raw_idle_path)) begin end
    if(!uvm_hdl_check_path(raw_idle_path))
      `uvm_fatal("RWU_RAW_PATH",$sformatf("Cannot access %s; check hierarchy and simulator read access",raw_idle_path))
    raw_previous_seen=0; raw_k_seen=0; raw_idle_previous=1'bx;
    fork
      begin : observe_raw_wakeup_transition
        for(int sample_idx=0;sample_idx<256;sample_idx++) begin
          @(posedge vif.clk); #1fs;
          if(!uvm_hdl_read(raw_idle_path,raw_idle_value))
            `uvm_fatal("RWU_RAW_READ",$sformatf("Cannot read %s",raw_idle_path))
          if(vif.resume_k_en === 1'b1) begin
            raw_k_seen=1;
            if(raw_idle_value[0] !== 1'b0)
              `uvm_error("RWU_RAW_NOT_LOW",$sformatf("%s=%b at first post-NBA K edge",raw_idle_path,raw_idle_value[0]))
            if(!raw_previous_seen || raw_idle_previous !== 1'b1)
              `uvm_error("RWU_RAW_NO_FALL",$sformatf("Expected raw idle high on preceding sampled edge; seen=%0b previous=%b",raw_previous_seen,raw_idle_previous))
            `uvm_info("RWU_RAW_EDGE_RESULT",$sformatf("previous_raw=%b raw_at_K=%b resume_k_en=%b",raw_idle_previous,raw_idle_value[0],vif.resume_k_en),UVM_LOW)
            break;
          end
          raw_idle_previous=raw_idle_value[0];
          raw_previous_seen=1;
        end
      end
    join_none
    // A one-PHY-clock pulse is sampled on the intervening rising edge;
    // begin observing K immediately after the pulse is deasserted.
    @(negedge vif.clk); vif.wakeup_req=1;
    @(negedge vif.clk); vif.wakeup_req=0;
    guard=0;
    while(vif.resume_k_en !== 1'b1 && guard<480*100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.resume_k_en !== 1'b1)
      `uvm_fatal("RWU_FRESH_START","Fresh suspended-state request did not start device K")
    if(!raw_k_seen)
      `uvm_error("RWU_RAW_NO_SAMPLE","Raw controller idle monitor did not observe the K-entry edge")
    if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== k_state)
      `uvm_error("RWU_FRESH_DRIVE","Device did not drive the expected K state")
    // Model host K takeover, then terminate resume with SE0.
    {vif.analog_dp,vif.analog_dm}=k_state;
    // The controller clears its raw idle status at K entry; the public
    // SIE-registered output may retain the previous high for up to 8 clocks.
    // A prior high is allowed to persist, but a new rise is not allowed.
    k_clocks=0; idle_at_k_observation=vif.bus_idle;
    idle_unknown=$isunknown(vif.bus_idle);
    idle_low_seen=(vif.bus_idle === 1'b0);
    first_idle_clear=idle_low_seen ? 0 : -1;
    idle_rose_after_clear=0; disabled_edge_change=0;
    while(vif.resume_k_en === 1'b1 && k_clocks<480*16000) begin
      // Sample enable before the RTL update and idle afterward. This checks
      // the actual enabled edge rather than the post-edge enable value.
      @(posedge vif.clk);
      idle_before_edge=vif.bus_idle; enable_at_edge=vif.sie_clk_en;
      #1fs;
      if(vif.rst_n === 1'b1 && enable_at_edge === 1'b0 &&
         vif.bus_idle !== idle_before_edge) disabled_edge_change=1;
      @(negedge vif.clk); k_clocks++;
      if(vif.resume_k_en === 1'b1) begin
        if($isunknown(vif.bus_idle)) idle_unknown=1;
        else if(vif.bus_idle === 1'b0) begin
          if(!idle_low_seen) first_idle_clear=k_clocks;
          idle_low_seen=1;
        end else if(idle_low_seen) idle_rose_after_clear=1;
      end
    end
    `uvm_info("RWU_FRESH_IDLE_TIMING",$sformatf("initial=%b first_low_clocks=%0d unknown=%0b rose_after_low=%0b disabled_edge_change=%0b",idle_at_k_observation,first_idle_clear,idle_unknown,idle_rose_after_clear,disabled_edge_change),UVM_LOW)
    if(!idle_low_seen || first_idle_clear>8)
      `uvm_error("RWU_FRESH_IDLE_LATE",$sformatf("Public bus_idle did not clear within 8 PHY clocks: first_low=%0d",first_idle_clear))
    if(idle_unknown)
      `uvm_error("RWU_FRESH_IDLE_X","Public bus_idle was unknown during K")
    if(idle_rose_after_clear)
      `uvm_error("RWU_FRESH_IDLE_RISE","Public bus_idle reasserted after clearing during K")
    if(disabled_edge_change)
      `uvm_error("RWU_FRESH_IDLE_ENABLE","Public bus_idle changed at an edge without sie_clk_en")
    if(vif.resume_k_en !== 1'b0)
      `uvm_fatal("RWU_FRESH_END","Device K did not finish")
    if(k_clocks < 480*1000 || k_clocks > 480*15000)
      `uvm_error("RWU_FRESH_WIDTH",$sformatf("K duration=%0d PHY clocks",k_clocks))
    repeat(480*100) @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(128) @(negedge vif.clk);
    if(was_hs) begin vif.hs_squelch=1; end
    else {vif.analog_dp,vif.analog_dm}=j_state;
    repeat(4000) @(negedge vif.clk);
    if(vif.phy_speed !== vif.speed || vif.suspended !== 1'b0)
      `uvm_error("RWU_FRESH_RESUME",$sformatf("speed=%0d capability=%0d suspended=%b",vif.phy_speed,vif.speed,vif.suspended))
    @(negedge vif.clk); vif.diag_mode=0;
    p=packet(8'h5a,3); p.speed=vif.speed;
    send_rx(p);
    `uvm_info("RWU_ACTIVE_RESULT",$sformatf("capability=%0d unsolicited=%0b fresh_K_clocks=%0d",vif.speed,unwanted_k,k_clocks),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_hs_test_modes_test extends usb_base_test;

  `uvm_component_utils(usb_phy_hs_test_modes_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  // Reset before changing an active standard test mode. configure_speed()
  // deasserts test_mode_active while reset is asserted and renegotiates HS.
  task reset_for_test_mode();
    configure_speed(2);
    if (vif.phy_speed !== HS || vif.test_mode_active !== 1'b0)
      `uvm_fatal("TESTMODE_RESET", "HS reinitialization did not complete")
  endtask

  task check_inactive_and_unsupported();
    byte unsigned invalid_sel[8];
    usb_packet p;
    int tx_before;
    invalid_sel[0]=8'h00; invalid_sel[1]=8'h05;
    invalid_sel[2]=8'h06; invalid_sel[3]=8'h09;
    invalid_sel[4]=8'h0c; invalid_sel[5]=8'hc1;
    invalid_sel[6]=8'hfc; invalid_sel[7]=8'hff;
    // A valid selector must do nothing while its valid input is low.
    for(int mode=1;mode<=4;mode++) begin
      @(negedge vif.clk);
      vif.test_mode_active=1'b0; vif.test_sel=mode;
      repeat(80) @(negedge vif.clk);
      if(vif.tx_valid !== 1'b0 || vif.phy_speed !== HS || vif.suspended !== 1'b0)
        `uvm_error("TESTMODE_INACTIVE",$sformatf("selector=%02x valid=0 changed normal idle state",vif.test_sel))
      tx_before=env.scb.tx_observed.size();
      p=packet(8'h35,3); p.speed=HS; send_tx(p);
      if(env.scb.tx_observed.size()!=tx_before+1)
        `uvm_error("TESTMODE_INACTIVE_TX",$sformatf("selector=%02x expected one normal TX frame",vif.test_sel))
      `uvm_info("TESTMODE_INACTIVE",$sformatf("selector=%02x valid=0: normal TX checked",vif.test_sel),UVM_LOW)
    end

    // Reset between requests so the valid input is never dropped to exit
    // what might have become a test mode because of an incorrect decode.
    foreach(invalid_sel[i]) begin
      reset_for_test_mode();
      @(negedge vif.clk);
      vif.test_sel=invalid_sel[i]; vif.test_mode_active=1'b1;
      repeat(80) @(negedge vif.clk);
      if(vif.tx_valid !== 1'b0 || vif.phy_speed !== HS || vif.suspended !== 1'b0)
        `uvm_error("TESTMODE_RESERVED",$sformatf("unsupported selector=%02x changed normal idle state",invalid_sel[i]))
      tx_before=env.scb.tx_observed.size();
      p=packet(8'h5a,3); p.speed=HS; send_tx(p);
      if(env.scb.tx_observed.size()!=tx_before+1)
        `uvm_error("TESTMODE_RESERVED_TX",$sformatf("unsupported selector=%02x expected one normal TX frame",invalid_sel[i]))
      `uvm_info("TESTMODE_RESERVED",$sformatf("unsupported selector=%02x: normal TX checked",invalid_sel[i]),UVM_LOW)
    end
    reset_for_test_mode();
  endtask


  // Request Test_J during an HS packet. Capture the complete packet before
  // checking test-mode takeover; diagnostic traffic is deliberately kept out
  // of the normal scoreboard and checked directly here.
  task check_busy_takeover(int mode, bit request_during_eop);
    usb_packet p;
    usb_wire_frame f, test_f;
    logic [1:0] expected_symbols[$];
    byte unsigned decoded[$], test_expected[$];
    string decode_error;
    int guard, normal_bytes, frame_cycles, request_symbol;
    bit captured;
    logic [1:0] selected_line;

    if(mode!=1 && mode!=2 && mode!=4)
      `uvm_fatal("TESTMODE_BUSY_SETUP","Mode must be Test_J (1), Test_K (2), or Test_Packet (4)")
    selected_line=(mode==1)?2'b10:2'b01;

    reset_for_test_mode();
    vif.diag_mode=1;
    p=packet(8'h55,16); p.speed=HS;
    usb_model::encode(p,expected_symbols);
    // Normal HS EOP is the last eight symbols. Choose its third symbol
    // for the EOP case and SYNC symbol 3 for the existing busy cases.
    request_symbol=request_during_eop ? expected_symbols.size()-8+2 : 3;
    if(request_symbol<0 || request_symbol>=expected_symbols.size())
      `uvm_fatal("TESTMODE_BUSY_SETUP","Invalid request position")
    f=usb_wire_frame::type_id::create("busy_takeover_frame");
    f.speed=HS;
    captured=0;
    `uvm_info("TESTMODE_BUSY_CASE",$sformatf("Requesting Test_%s during %s at symbol=%0d",mode==1?"J":(mode==2?"K":"PACKET"),request_during_eop?"HS EOP":"HS SYNC",request_symbol),UVM_LOW)

    fork
      begin : busy_sie_source
        int wait_cycles;
        foreach(p.data[i]) begin
          @(negedge vif.clk);
          vif.sie_valid=1;
          vif.sie_data=p.data[i];
          vif.sie_sop=(i==0);
          vif.sie_eop=(i==p.data.size()-1);
          vif.sof=0;
          wait_cycles=0;
          do begin
            @(posedge vif.clk);
            wait_cycles++;
            if(wait_cycles>500000)
              `uvm_fatal("TESTMODE_BUSY_SIE_TIMEOUT","Packet byte was not accepted")
          end while(!(vif.rst_n && vif.sie_clk_en && vif.sie_ready));
        end
        @(negedge vif.clk);
        vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
      end

      begin : busy_wire_check
        guard=0;
        while(vif.tx_valid !== 1'b1 && guard<10000) begin
          @(negedge vif.clk); #1fs; guard++;
        end
        if(vif.tx_valid !== 1'b1)
          `uvm_fatal("TESTMODE_BUSY_START","Normal packet did not start")
        for(int i=0;i<expected_symbols.size();i++) begin
          if(vif.tx_valid !== 1'b1)
            `uvm_error("TESTMODE_BUSY_TRUNCATED",$sformatf("TX deasserted at sample %0d of %0d",i,expected_symbols.size()))
          f.samples.push_back({vif.dp,vif.dm});
          if({vif.dp,vif.dm} !== expected_symbols[i])
            `uvm_error("TESTMODE_BUSY_WIRE",$sformatf("sample=%0d expected=%b actual=%b",i,expected_symbols[i],{vif.dp,vif.dm}))
          if(i==request_symbol) begin
            // Selector and valid become stable together and stay high until reset.
            vif.test_sel=mode;
            vif.test_mode_active=1'b1;
          end
          @(negedge vif.clk); #1fs;
        end
        captured=1;
      end
    join

    if(!captured)
      `uvm_fatal("TESTMODE_BUSY_CAPTURE","Packet capture did not finish")
    decode_error=usb_wire_decoder::decode(f,0,decoded);
    if(decode_error!="")
      `uvm_error("TESTMODE_BUSY_DECODE",decode_error)
    if(decoded.size()!=p.data.size())
      `uvm_error("TESTMODE_BUSY_LENGTH",$sformatf("expected=%0d actual=%0d",p.data.size(),decoded.size()))
    else foreach(p.data[i])
      if(decoded[i] !== p.data[i])
        `uvm_error("TESTMODE_BUSY_DATA",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],decoded[i]))

    normal_bytes=decoded.size();
    if(mode==4) begin
      // Require the original frame to end before the test-packet generator
      // starts. The generated packet is decoded from the actual TX pins.
      guard=0;
      while(vif.tx_valid !== 1'b0 && guard<80) begin
        @(negedge vif.clk); #1fs; guard++;
      end
      if(vif.tx_valid !== 1'b0)
        `uvm_fatal("TESTMODE_BUSY_PKT_GAP","No idle interval after the normal packet")
      guard=0;
      while(vif.tx_valid !== 1'b1 && guard<10000) begin
        @(negedge vif.clk); #1fs; guard++;
      end
      if(vif.tx_valid !== 1'b1)
        `uvm_fatal("TESTMODE_BUSY_PKT_START","Test_Packet did not start after the normal packet")
      if(vif.sie_ready !== 1'b0)
        `uvm_error("TESTMODE_BUSY_PKT_READY","SIE was ready while Test_Packet owned TX")
      test_f=usb_wire_frame::type_id::create("busy_test_packet_frame");
      test_f.speed=HS;
      frame_cycles=0;
      while(vif.tx_valid === 1'b1 && frame_cycles<10000) begin
        test_f.samples.push_back({vif.dp,vif.dm});
        @(negedge vif.clk); #1fs; frame_cycles++;
      end
      if(vif.tx_valid !== 1'b0)
        `uvm_fatal("TESTMODE_BUSY_PKT_END","Generated test packet did not finish")
      test_expected.push_back(8'hc3);
      repeat(9)  test_expected.push_back(8'h00);
      repeat(8)  test_expected.push_back(8'haa);
      repeat(8)  test_expected.push_back(8'hee);
      test_expected.push_back(8'hfe);
      repeat(11) test_expected.push_back(8'hff);
      test_expected.push_back(8'h7f); test_expected.push_back(8'hbf);
      test_expected.push_back(8'hdf); test_expected.push_back(8'hef);
      test_expected.push_back(8'hf7); test_expected.push_back(8'hfb);
      test_expected.push_back(8'hfd); test_expected.push_back(8'hfc);
      test_expected.push_back(8'h7e); test_expected.push_back(8'hbf);
      test_expected.push_back(8'hdf); test_expected.push_back(8'hef);
      test_expected.push_back(8'hf7); test_expected.push_back(8'hfb);
      test_expected.push_back(8'hfd); test_expected.push_back(8'h7e);
      test_expected.push_back(8'hb6); test_expected.push_back(8'hce);
      decode_error=usb_wire_decoder::decode(test_f,0,decoded);
      if(decode_error!="") `uvm_error("TESTMODE_BUSY_PKT_DECODE",decode_error)
      if(decoded.size()!=test_expected.size())
        `uvm_error("TESTMODE_BUSY_PKT_LENGTH",$sformatf("expected=%0d actual=%0d",test_expected.size(),decoded.size()))
      else foreach(test_expected[i])
        if(decoded[i] !== test_expected[i])
          `uvm_error("TESTMODE_BUSY_PKT_DATA",$sformatf("byte=%0d expected=%02x actual=%02x",i,test_expected[i],decoded[i]))
      `uvm_info("TESTMODE_BUSY_PKT_RESULT",$sformatf("normal_bytes=%0d test_packet_bytes=%0d test_packet_samples=%0d",normal_bytes,decoded.size(),test_f.samples.size()),UVM_LOW)
    end else begin
      // After the captured EOP the requested J/K state must take over and
      // remain stable, preventing normal SIE handshakes.
      guard=0;
      while((vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== selected_line || vif.sie_ready !== 1'b0) && guard<80) begin
        @(negedge vif.clk); #1fs; guard++;
      end
      if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== selected_line || vif.sie_ready !== 1'b0)
        `uvm_error("TESTMODE_BUSY_TAKEOVER",$sformatf("Test mode %0d did not take over after packet completion",mode))
      repeat(100) begin
        @(negedge vif.clk); #1fs;
        if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== selected_line || vif.sie_ready !== 1'b0)
          `uvm_error("TESTMODE_BUSY_HOLD",$sformatf("Test mode %0d was not maintained after takeover",mode))
      end
    end
    `uvm_info("TESTMODE_BUSY_RESULT",$sformatf("mode=%0d request_during_eop=%0b request_symbol=%0d normal_packet_bytes=%0d normal_samples=%0d decoded_bytes=%0d",mode,request_during_eop,request_symbol,p.data.size(),f.samples.size(),normal_bytes),UVM_LOW)
    reset_for_test_mode();
  endtask


  // Hold a selected HS mode beyond the 5 ms bus-idle threshold.
  task check_long_mode_hold(int mode);
    bit bad, previous_tx;
    int frame_starts;
    bad=0; frame_starts=0; previous_tx=(vif.tx_valid === 1'b1);
    repeat(480*5100) begin
      @(negedge vif.clk);
      if(vif.test_mode_active !== 1'b1 || vif.test_sel !== mode ||
         vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 ||
         vif.suspended !== 1'b0 || vif.bus_idle !== 1'b0) bad=1;
      case(mode)
        2: if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b01 ||
              vif.sie_ready !== 1'b0) bad=1;
        3: if(vif.tx_valid !== 1'b0) bad=1;
        4: begin
          if(vif.sie_ready !== 1'b0 || $isunknown(vif.tx_valid)) bad=1;
          if(vif.tx_valid === 1'b1 && !previous_tx) frame_starts++;
          previous_tx=(vif.tx_valid === 1'b1);
        end
        default: bad=1;
      endcase
    end
    if(mode==4 && frame_starts<2)
      `uvm_error("TESTMODE_HOLD_REPEAT",$sformatf("Test_Packet started only %0d frames during hold",frame_starts))
    if(bad)
      `uvm_error("TESTMODE_HOLD_STATE",$sformatf("mode=%0d violated output, speed or idle expectations during 5.1 ms",mode))
    `uvm_info("TESTMODE_LONG_HOLD",$sformatf("mode=%0d violation=%0b observed_frame_starts=%0d",mode,bad,frame_starts),UVM_LOW)
  endtask


  // Check selector-first and simultaneous valid/selector requests.
  // Each active mode remains selected until reset_for_test_mode().
  task check_testmode_entry_order();
    int guard;
    bit premature_drive;

    // Test_J: selector is present first, with valid low.
    reset_for_test_mode();
    vif.diag_mode=1;
    @(negedge vif.clk);
    vif.test_sel=8'h01;
    vif.test_mode_active=1'b0;
    premature_drive=0;
    repeat(200) begin
      @(negedge vif.clk);
      if(vif.tx_valid !== 1'b0 || vif.phy_speed !== HS ||
         vif.suspended !== 1'b0) premature_drive=1;
    end
    if(premature_drive)
      `uvm_error("TESTMODE_ENTRY_EARLY","Selector alone changed HS idle behavior before valid")
    @(negedge vif.clk); vif.test_mode_active=1'b1;
    guard=0;
    while((vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b10 ||
           vif.sie_ready !== 1'b0) && guard<60) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b10 || vif.sie_ready !== 1'b0)
      `uvm_error("TESTMODE_ENTRY_J","Test_J did not take over within 60 PHY clocks of valid")
    `uvm_info("TESTMODE_ENTRY_RESULT",$sformatf("selector=01 order=selector_first premature=%0b clocks_to_J=%0d",premature_drive,guard),UVM_LOW)

    // Test_K: selector and valid change on the same testbench edge.
    reset_for_test_mode();
    vif.diag_mode=1;
    @(negedge vif.clk);
    vif.test_sel=8'h02;
    vif.test_mode_active=1'b1;
    guard=0;
    while((vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b01 ||
           vif.sie_ready !== 1'b0) && guard<60) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== 2'b01 || vif.sie_ready !== 1'b0)
      `uvm_error("TESTMODE_ENTRY_K","Test_K did not take over within 60 PHY clocks")
    `uvm_info("TESTMODE_ENTRY_RESULT",$sformatf("selector=02 order=simultaneous clocks_to_K=%0d",guard),UVM_LOW)
    reset_for_test_mode();
  endtask


  // Valid-looking selectors must not inhibit HS idle when valid is low.
  task check_inactive_selector_idle();
    int revert_clocks, j_idle_clocks;
    bit bad_tx, early_idle;

    for(int mode=1;mode<=4;mode++) begin
      reset_for_test_mode();
      vif.diag_mode=1; env.sie.mon.fault_mode=1;
      @(negedge vif.clk);
      vif.test_sel=mode; vif.test_mode_active=1'b0;
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=0;
      repeat(32) @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0)
        `uvm_error("TESTMODE_INACTIVE_IDLE_SETUP","bus_idle not cleared by HS activity")
      vif.hs_squelch=1;
      revert_clocks=0; bad_tx=0;
      while(vif.hs_term_en === 1'b1 && revert_clocks<480*3200) begin
        @(negedge vif.clk); revert_clocks++;
        if(vif.tx_valid !== 1'b0) bad_tx=1;
      end
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("TESTMODE_INACTIVE_REVERT",$sformatf("selector=%02x valid=0 prevented HS idle reversion",vif.test_sel))
      if(revert_clocks<480*3000 || revert_clocks>480*3125)
        `uvm_error("TESTMODE_INACTIVE_REVERT_TIMING",$sformatf("selector=%02x reversion=%0d clocks",vif.test_sel,revert_clocks))

      // The prior HS idle interval and the subsequent FS-J idle interval
      // use separate timer phases in this architecture.
      {vif.analog_dp,vif.analog_dm}=2'b10;
      j_idle_clocks=0; early_idle=0;
      while(vif.bus_idle !== 1'b1 && j_idle_clocks<480*5100) begin
        @(negedge vif.clk); j_idle_clocks++;
        if(vif.tx_valid !== 1'b0) bad_tx=1;
        if(vif.bus_idle === 1'b1 && j_idle_clocks<480*5000) early_idle=1;
      end
      if(vif.bus_idle !== 1'b1)
        `uvm_error("TESTMODE_INACTIVE_BUS_IDLE",$sformatf("selector=%02x valid=0 prevented bus_idle",vif.test_sel))
      if(early_idle || j_idle_clocks<480*5000)
        `uvm_error("TESTMODE_INACTIVE_EARLY",$sformatf("selector=%02x bus_idle after %0d J-idle clocks",vif.test_sel,j_idle_clocks))
      if(vif.suspended !== 1'b1 || bad_tx)
        `uvm_error("TESTMODE_INACTIVE_SUSPEND",$sformatf("selector=%02x suspended=%b unexpected_tx=%0b",vif.test_sel,vif.suspended,bad_tx))
      `uvm_info("TESTMODE_INACTIVE_IDLE_RESULT",$sformatf("selector=%02x active=0 revert_clocks=%0d J_idle_clocks=%0d suspended=%b bus_idle=%b unexpected_tx=%0b",vif.test_sel,revert_clocks,j_idle_clocks,vif.suspended,vif.bus_idle,bad_tx),UVM_LOW)
    end
    reset_for_test_mode();
  endtask


  // Exit each active test mode through reset, then score normal HS traffic.
  task check_mode_reset_recovery(int mode);
    usb_packet recovery_packet;
    int tx_before, rx_before;
    if(vif.test_mode_active !== 1'b1 || vif.test_sel !== mode)
      `uvm_error("TESTMODE_RESET_SETUP",$sformatf("Expected active mode=%0d before reset; active=%b selector=%02x",mode,vif.test_mode_active,vif.test_sel))
    // configure_speed asserts rst_n before it drops test_mode_active, then
    // reconnects and negotiates HS through the normal chirp sequence.
    reset_for_test_mode();
    if(vif.test_mode_active !== 1'b0 || vif.test_sel !== 8'h00 ||
       vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 || vif.tx_valid !== 1'b0)
      `uvm_error("TESTMODE_RESET_STATE",$sformatf("After reset: active=%b selector=%02x speed=%0d hs_term=%b tx_valid=%b",vif.test_mode_active,vif.test_sel,vif.phy_speed,vif.hs_term_en,vif.tx_valid))
    tx_before=env.scb.tx_observed.size();
    rx_before=env.scb.rx_observed.size();
    recovery_packet=packet(8'h69,3); recovery_packet.speed=HS;
    send_tx(recovery_packet);
    recovery_packet=packet(8'h5a,3); recovery_packet.speed=HS;
    send_rx(recovery_packet);
    if(env.scb.tx_observed.size()!=tx_before+1 || env.scb.rx_observed.size()!=rx_before+1)
      `uvm_error("TESTMODE_RESET_RECOVERY",$sformatf("mode=%0d expected one TX and RX; tx=%0d rx=%0d",mode,env.scb.tx_observed.size()-tx_before,env.scb.rx_observed.size()-rx_before))
    `uvm_info("TESTMODE_RESET_RESULT",$sformatf("mode=%0d reset complete; normal TX=%0d RX=%0d",mode,env.scb.tx_observed.size()-tx_before,env.scb.rx_observed.size()-rx_before),UVM_LOW)
  endtask


  // Unsupported selectors with low bits 3 must not act as Test_SE0_NAK.
  // Such an alias can be invisible to a short TX-only check, because the
  // NAK mode does not itself drive a TX packet.
  task check_invalid_nak_alias_idle();
    byte unsigned selector[3];
    int guard, idle_clocks;
    bit bad_tx;
    selector[0]=8'h0b; selector[1]=8'hc3; selector[2]=8'hfb;
    foreach(selector[i]) begin
      reset_for_test_mode();
      vif.diag_mode=1; env.sie.mon.fault_mode=1;
      @(negedge vif.clk);
      vif.test_sel=selector[i]; vif.test_mode_active=1'b1;
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=0;
      repeat(32) @(negedge vif.clk);
      vif.hs_squelch=1;
      guard=0; bad_tx=0;
      while(vif.hs_term_en === 1'b1 && guard<480*3200) begin
        @(negedge vif.clk); guard++;
        if(vif.tx_valid !== 1'b0) bad_tx=1;
      end
      if(vif.hs_term_en !== 1'b0) begin
        `uvm_error("TESTMODE_INVALID_NAK_REVERT",$sformatf("unsupported selector=%02x prevented HS idle reversion",selector[i]))
      end else begin
        if(guard<480*3000 || guard>480*3125)
          `uvm_error("TESTMODE_INVALID_NAK_TIMING",$sformatf("selector=%02x HS reversion after %0d clocks",selector[i],guard))
        // No valid test mode was entered. Withdraw the invalid request as
        // soon as HS termination is released, before the FS idle checks.
        vif.test_mode_active=1'b0;
        {vif.analog_dp,vif.analog_dm}=2'b10;
        idle_clocks=0;
        while(vif.bus_idle !== 1'b1 && idle_clocks<480*5100) begin
          @(negedge vif.clk); idle_clocks++;
          if(vif.tx_valid !== 1'b0) bad_tx=1;
        end
        if(vif.bus_idle !== 1'b1 || idle_clocks<480*5000 || vif.suspended !== 1'b1)
          `uvm_error("TESTMODE_INVALID_NAK_IDLE",$sformatf("selector=%02x J_idle_clocks=%0d bus_idle=%b suspended=%b",selector[i],idle_clocks,vif.bus_idle,vif.suspended))
        `uvm_info("TESTMODE_INVALID_NAK_RESULT",$sformatf("selector=%02x reversion_clocks=%0d J_idle_clocks=%0d unexpected_tx=%0b",selector[i],guard,idle_clocks,bad_tx),UVM_LOW)
      end
      if(bad_tx)
        `uvm_error("TESTMODE_INVALID_NAK_TX",$sformatf("selector=%02x unexpectedly enabled TX",selector[i]))
    end
    reset_for_test_mode();
  endtask


  // Sweep every unsupported 8-bit selector. Because none is allowed to
  // enter a mode, valid can be withdrawn after each unsuccessful request.
  // Check both observable TX behavior and the full-width decoder result.
  task check_all_unsupported_selectors();
    uvm_hdl_data_t decoded_value;
    int checked;
    bit bad_output;
    reset_for_test_mode();
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    if(!uvm_hdl_check_path("top_tb.dut.test_sel_eff"))
      `uvm_fatal("TESTMODE_SWEEP_PATH","Cannot observe top_tb.dut.test_sel_eff; check hierarchy and Xcelium access")
    checked=0;
    for(int sel=0;sel<256;sel++) begin
      if(sel>=1 && sel<=4) continue;
      @(negedge vif.clk);
      vif.test_mode_active=0; vif.test_sel=sel;
      repeat(4) @(negedge vif.clk);
      if(!uvm_hdl_read("top_tb.dut.test_sel_eff",decoded_value))
        `uvm_fatal("TESTMODE_SWEEP_READ","Unable to read selector decoder")
      if(decoded_value[2:0] !== 3'b000)
        `uvm_fatal("TESTMODE_SWEEP_INACTIVE",$sformatf("selector=%02x valid=0 decoded=%b",sel,decoded_value[2:0]))
      @(negedge vif.clk); vif.test_mode_active=1;
      repeat(4) @(negedge vif.clk);
      if(!uvm_hdl_read("top_tb.dut.test_sel_eff",decoded_value))
        `uvm_fatal("TESTMODE_SWEEP_READ","Unable to read selector decoder")
      if(decoded_value[2:0] !== 3'b000)
        `uvm_fatal("TESTMODE_SWEEP_DECODE",$sformatf("unsupported selector=%02x decoded=%b",sel,decoded_value[2:0]))
      bad_output=0;
      repeat(160) begin
        @(negedge vif.clk);
        if(vif.tx_valid !== 1'b0 || vif.phy_speed !== HS ||
           vif.hs_term_en !== 1'b1 || vif.suspended !== 1'b0 ||
           vif.bus_idle !== 1'b0) bad_output=1;
      end
      if(bad_output)
        `uvm_fatal("TESTMODE_SWEEP_OUTPUT",$sformatf("unsupported selector=%02x affected normal HS behavior",sel))
      checked++;
    end
    if(checked!=252)
      `uvm_error("TESTMODE_SWEEP_COUNT",$sformatf("expected 252 unsupported values, checked=%0d",checked))
    `uvm_info("TESTMODE_SWEEP_RESULT",$sformatf("checked=%0d unsupported selectors with valid=0 and valid=1",checked),UVM_LOW)
    reset_for_test_mode();
  endtask

  // The preceding checks leave the second packet completed and TX inactive.
  // Check the gap and the full decoded contents of three further packets.
  task check_additional_test_packets(input byte unsigned expected[$]);
    usb_wire_frame frame;
    byte unsigned decoded_more[$];
    string decode_error;
    realtime previous_end, next_start, gap_ps;
    int guard;
    for(int n=0;n<3;n++) begin
      if(vif.tx_valid !== 1'b0)
        `uvm_fatal("TEST_PKT_MORE_SETUP",$sformatf("TX was not idle before repeat %0d",n))
      previous_end=$realtime; guard=0;
      while(vif.tx_valid !== 1'b1 && guard<61000) begin
        @(negedge vif.clk); guard++;
      end
      next_start=$realtime; gap_ps=next_start-previous_end;
      if(vif.tx_valid !== 1'b1)
        `uvm_fatal("TEST_PKT_MORE_TIMEOUT",$sformatf("repeat=%0d did not start",n))
      if(gap_ps>125_000_000.0)
        `uvm_error("TEST_PKT_MORE_GAP",$sformatf("repeat=%0d gap=%0.3f us exceeds 125 us",n,gap_ps/1_000_000.0))
      if(guard<88)
        `uvm_error("TEST_PKT_MORE_GAP_DESIGN",$sformatf("repeat=%0d idle clocks=%0d below project minimum 88",n,guard))
      frame=usb_wire_frame::type_id::create("additional_test_packet"); frame.speed=HS;
      guard=0;
      while(vif.tx_valid === 1'b1 && guard<10000) begin
        frame.samples.push_back({vif.dp,vif.dm});
        @(negedge vif.clk); guard++;
      end
      if(vif.tx_valid !== 1'b0)
        `uvm_fatal("TEST_PKT_MORE_END",$sformatf("repeat=%0d did not finish",n))
      decode_error=usb_wire_decoder::decode(frame,0,decoded_more);
      if(decode_error!="") `uvm_error("TEST_PKT_MORE_DECODE",decode_error)
      if(decoded_more.size()!=expected.size())
        `uvm_error("TEST_PKT_MORE_LENGTH",$sformatf("repeat=%0d expected=%0d got=%0d",n,expected.size(),decoded_more.size()))
      else foreach(expected[i])
        if(decoded_more[i] !== expected[i])
          `uvm_error("TEST_PKT_MORE_DATA",$sformatf("repeat=%0d byte=%0d expected=%02x actual=%02x",n,i,expected[i],decoded_more[i]))
      `uvm_info("TEST_PKT_MORE_RESULT",$sformatf("repeat=%0d gap_us=%0.6f decoded_bytes=%0d",n,gap_ps/1_000_000.0,decoded_more.size()),UVM_LOW)
    end
  endtask


  task run_phase(uvm_phase phase);

    usb_wire_frame f;

    byte unsigned decoded[$];
    byte unsigned expected[$];

    string err;

    int guard;

    longint end_cycle;
    longint next_start;
    longint cycle;
    longint unsigned packet_request_cycle;
    realtime gap_start_ps, gap_end_ps, gap_ps;
    bit hold_bad;

    phase.raise_objection(this);

    initialize();

    if (vif.speed != HS) begin
      `uvm_fatal(
        "TESTMODE_SPEED",
        "Run this test with USB_SPEED=2"
      )
    end

    check_inactive_and_unsupported();
    check_all_unsupported_selectors();
    check_invalid_nak_alias_idle();
    check_inactive_selector_idle();
    check_busy_takeover(1,0);
    check_busy_takeover(2,0);
    check_busy_takeover(4,0);
    check_busy_takeover(1,1);
    check_busy_takeover(2,1);
    check_busy_takeover(4,1);
    check_testmode_entry_order();
    vif.diag_mode = 1;

    // Test_J and Test_K. Each mode is entered after reset.

    for (int mode = 1; mode <= 2; mode++) begin

      if(mode != 1) begin
        reset_for_test_mode();
        vif.diag_mode = 1;
      end
      @(negedge vif.clk);
      vif.test_sel = mode;
      vif.test_mode_active = 1'b1;

      repeat (60)
        @(negedge vif.clk);

      repeat (100) begin

        @(negedge vif.clk);

        if (
          vif.tx_valid !== 1'b1 ||
          {vif.dp, vif.dm} !==
            ((mode == 1) ? 2'b10 : 2'b01) ||
          vif.sie_ready !== 1'b0
        ) begin

          `uvm_error(
            "TEST_JK",
            $sformatf(
              "Incorrect Test_J/Test_K behavior for mode %0d",
              mode
            )
          )

        end

      end

      // Long enough to expose an incorrect HS idle/revert or bus_idle.
      hold_bad=0;
      if(mode==1) begin
        repeat(480*5100) begin
          @(negedge vif.clk);
          if(vif.bus_idle !== 1'b0 || vif.suspended !== 1'b0 ||
             vif.phy_speed !== HS || vif.tx_valid !== 1'b1 ||
             {vif.dp,vif.dm} !== 2'b10) hold_bad=1;
        end
        if(hold_bad)
          `uvm_error("TESTMODE_HOLD","Test_J, HS state or bus_idle was incorrect during 5.1 ms hold")
        `uvm_info("TESTMODE_HOLD",$sformatf("Test_J held for 5.1 ms; violation=%0b",hold_bad),UVM_LOW)
      end else begin
        check_long_mode_hold(2);
      end
      check_mode_reset_recovery(mode);
    end

    reset_for_test_mode();
    vif.diag_mode = 1;

    // Test_SE0_NAK: PHY receive portion.

    @(negedge vif.clk);
    vif.test_sel = 8'h03;
    vif.test_mode_active = 1'b1;

    repeat (80)
      @(negedge vif.clk);

    if (vif.tx_valid !== 1'b0 ||
        vif.suspended !== 1'b0) begin

      `uvm_error(
        "TEST_NAK",
        "PHY was not in the expected HS receive/idle state"
      )

    end

    check_long_mode_hold(3);
    vif.diag_mode = 0;

    send_rx(packet(8'h69, 3));

    check_mode_reset_recovery(3);
    reset_for_test_mode();
    vif.diag_mode = 1;

    // Test_Packet.

    @(negedge vif.clk);
    vif.test_sel = 8'h04;
    vif.test_mode_active = 1'b1;
    packet_request_cycle = vif.cycle_count;

    expected.push_back(8'hc3);

    repeat (9)
      expected.push_back(8'h00);

    repeat (8)
      expected.push_back(8'haa);

    repeat (8)
      expected.push_back(8'hee);

    expected.push_back(8'hfe);

    repeat (11)
      expected.push_back(8'hff);

    expected.push_back(8'h7f);
    expected.push_back(8'hbf);
    expected.push_back(8'hdf);
    expected.push_back(8'hef);
    expected.push_back(8'hf7);
    expected.push_back(8'hfb);
    expected.push_back(8'hfd);

    expected.push_back(8'hfc);
    expected.push_back(8'h7e);
    expected.push_back(8'hbf);
    expected.push_back(8'hdf);
    expected.push_back(8'hef);
    expected.push_back(8'hf7);
    expected.push_back(8'hfb);
    expected.push_back(8'hfd);
    expected.push_back(8'h7e);

    expected.push_back(8'hb6);
    expected.push_back(8'hce);

    f = usb_wire_frame::type_id::create(
      "test_packet_frame"
    );

    f.speed = HS;

    guard = 0;

    while (vif.tx_valid !== 1'b1 &&
           guard < 10000) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.tx_valid !== 1'b1) begin
      `uvm_fatal(
        "TEST_PKT",
        "Test_Packet did not start"
      )
    end

    // Designer contract: idle-path Test_Packet starts within 112 PHY clocks.
    // This request follows reset_for_test_mode(), before any SIE TX request.
    if ((vif.cycle_count - packet_request_cycle) > 112)
      `uvm_error("TEST_PKT_ENTRY_TIMEOUT",
        $sformatf("Test_Packet first TX started after %0d PHY clocks; maximum is 112 for an idle TX path", vif.cycle_count - packet_request_cycle))
    `uvm_info("TEST_PKT_ENTRY_LATENCY",
      $sformatf("Idle-path Test_Packet request to first TX=%0d PHY clocks; limit=112", vif.cycle_count-packet_request_cycle), UVM_LOW)
    guard = 0;
    cycle = 0;

    while (vif.tx_valid === 1'b1 &&
           guard < 10000) begin

      f.samples.push_back({vif.dp, vif.dm});

      @(negedge vif.clk);

      guard++;
      cycle++;

    end

    if (vif.tx_valid !== 1'b0) begin
      `uvm_fatal(
        "TEST_PKT",
        "First Test_Packet did not finish"
      )
    end

    err = usb_wire_decoder::decode(
      f,
      0,
      decoded
    );

    if (err != "") begin
      `uvm_error(
        "TEST_PKT_DECODE",
        err
      )
    end

    if (decoded.size() != expected.size()) begin

      `uvm_error(
        "TEST_PKT_COUNT",
        $sformatf(
          "Decoded %0d bytes; expected %0d",
          decoded.size(),
          expected.size()
        )
      )

    end else begin

      foreach (expected[i]) begin

        if (decoded[i] !== expected[i]) begin

          `uvm_error(
            "TEST_PKT_DATA",
            $sformatf(
              "Byte %0d expected=%02x actual=%02x",
              i,
              expected[i],
              decoded[i]
            )
          )

        end

      end

    end

    // Observe gap from the first sampled idle clock to the next frame.
    end_cycle = vif.cycle_count;
    gap_start_ps = $realtime;
    guard = 0;
    // Permit observing slightly beyond 125 us so an excessive gap can be
    // reported explicitly instead of being treated as a short timeout.
    while (vif.tx_valid !== 1'b1 && guard < 61000) begin
      @(negedge vif.clk);
      guard++;
    end
    next_start = vif.cycle_count;
    gap_end_ps = $realtime;
    gap_ps = gap_end_ps-gap_start_ps;
    if(vif.tx_valid !== 1'b1)
      `uvm_fatal("TEST_PKT_GAP_TIMEOUT","Next Test_Packet did not start within the observation window")
    if(gap_ps > 125_000_000.0)
      `uvm_error("TEST_PKT_GAP_MAX",$sformatf("Test_Packet gap=%0.3f us exceeds 125 us",gap_ps/1_000_000.0))
    // This minimum is the project's configured-generator check. USB 2.0
    // section 7.1.18.2 explicitly associates the 88-bit same-direction
    // minimum with hosts, so do not label it a universal device requirement.
    if(next_start-end_cycle < 88)
      `uvm_error("TEST_PKT_GAP_MIN_DESIGN",$sformatf("Test_Packet gap=%0d PHY clocks; project minimum=88",next_start-end_cycle))
    `uvm_info("TEST_PKT_GAP_RESULT",$sformatf("idle_clocks=%0d gap_us=%0.6f",next_start-end_cycle,gap_ps/1_000_000.0),UVM_LOW)

    // Decode and check the second packet as well as the first packet.
    f=usb_wire_frame::type_id::create("second_test_packet_frame");
    f.speed=HS;
    guard=0;
    while(vif.tx_valid === 1'b1 && guard<10000) begin
      f.samples.push_back({vif.dp,vif.dm});
      @(negedge vif.clk);
      guard++;
    end
    if(vif.tx_valid !== 1'b0)
      `uvm_fatal("TEST_PKT_SECOND_END","Second Test_Packet did not finish")
    err=usb_wire_decoder::decode(f,0,decoded);
    if(err!="") `uvm_error("TEST_PKT_SECOND_DECODE",err)
    if(decoded.size()!=expected.size())
      `uvm_error("TEST_PKT_SECOND_COUNT",$sformatf("expected=%0d actual=%0d",expected.size(),decoded.size()))
    else foreach(expected[i])
      if(decoded[i] !== expected[i])
        `uvm_error("TEST_PKT_SECOND_DATA",$sformatf("byte=%0d expected=%02x actual=%02x",i,expected[i],decoded[i]))
    `uvm_info("TEST_PKT_SECOND_RESULT",$sformatf("decoded_bytes=%0d expected_bytes=%0d",decoded.size(),expected.size()),UVM_LOW)

    check_additional_test_packets(expected);
    check_long_mode_hold(4);
    check_mode_reset_recovery(4);

    @(negedge vif.clk);

    vif.rst_n      = 0;
    vif.connect_en = 0;
    vif.test_mode_active = 1'b0;
    vif.test_sel   = 8'h00;

    repeat (24)
      @(negedge vif.clk);

    vif.rst_n = 1;

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// LS/FS receive stuffing-error drain test
// ============================================================

class usb_phy_control_rx_drain_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_control_rx_drain_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] bits[$];
    logic [1:0] previous;
    logic [1:0] j;

    int ones;
    int choice;
    int cpb;
    int guard;
    int samples;

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS) begin
      `uvm_fatal(
        "DRAIN_SCOPE",
        "Run this test at LS or FS; HS EOP-like behavior differs"
      )
    end

    p = packet(8'hff, 16);

    usb_model::encode(p, bits);

    previous = bits[7];
    ones     = 1;
    choice   = -1;

    for (int i = 8; i < bits.size() - 3; i++) begin

      if (ones == 6) begin
        choice = i;
        break;
      end

      if (bits[i] === previous)
        ones++;
      else
        ones = 0;

      previous = bits[i];

    end

    if (choice < 0) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "No stuffed transition was found"
      )
    end

    if (bits[choice] === bits[choice - 1]) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "Expected stuffed transition is missing in the source packet"
      )
    end

    bits[choice] = bits[choice - 1];

    while (bits.size() > choice + 1)
      void'(bits.pop_back());

    cpb = usb_model::clocks_per_bit(vif.speed);

    j = usb_model::symbol(vif.speed, 1);

    env.sie.mon.clear_fault_observation();
    env.sie.mon.fault_mode = 1;

    foreach (bits[i]) begin

      @(negedge vif.clk);

      {vif.analog_dp, vif.analog_dm} = bits[i];

      repeat (cpb - 1)
        @(negedge vif.clk);

    end

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = bits[choice];

    guard = 0;

    while (vif.ctrl_drain !== 1'b1 &&
           guard < cpb * 6 + 100) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.ctrl_drain !== 1'b1) begin
      `uvm_fatal(
        "DRAIN_ENTRY",
        "Stuffing violation did not enter drain"
      )
    end

    if (vif.ctrl_sync_search_en !== 1'b0) begin
      `uvm_error(
        "DRAIN_SEARCH",
        "SYNC search was enabled during drain"
      )
    end

    if (bits[choice] === j) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "Expected K before the idle-J sequence"
      )
    end

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = j;

    guard   = 0;
    samples = 0;

    while (vif.ctrl_drain === 1'b1 &&
           guard < cpb * 24) begin

      @(posedge vif.clk);

      if (vif.cdr_strobe === 1'b1 &&
          vif.ctrl_line_j === 1'b1)
        samples++;

      #1fs;

      if (samples < 16 &&
          vif.ctrl_drain !== 1'b1) begin

        `uvm_error(
          "DRAIN_EARLY",
          $sformatf(
            "Drain cleared after %0d recovered J samples",
            samples
          )
        )

      end

      guard++;

    end

    if (vif.ctrl_drain !== 1'b0) begin
      `uvm_fatal(
        "DRAIN_TIMEOUT",
        "Drain did not clear after idle J"
      )
    end

    if (samples != 16) begin

      `uvm_error(
        "DRAIN_BOUNDARY",
        $sformatf(
          "Expected 16 recovered J samples; observed %0d",
          samples
        )
      )

    end

    repeat (4000)
      @(negedge vif.clk);

    if (!env.sie.mon.saw_stuff ||
        !env.sie.mon.saw_error) begin

      `uvm_error(
        "DRAIN_STATUS",
        "Missing rx_stuff_err or RxError at receive end"
      )

    end

    env.sie.mon.fault_mode = 0;

    clean_recovery();

    phase.drop_objection(this);

  endtask

endclass
// Digital bus_idle timing and activity checks. Run separately for LS, FS,
// and HS capability; HS first negotiates through the normal chirp flow.
class usb_phy_bus_idle_test extends usb_base_test;
  `uvm_component_utils(usb_phy_bus_idle_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  // Compare before/after NBA at every PHY edge during this test. The SIE
  // output may change only when sie_clk_en is high at the updating edge.
  bit idle_monitor_done;
  int unsigned idle_hold_low_checks, idle_hold_high_checks;
  int unsigned idle_hold_violations;
  task monitor_bus_idle_enable();
    logic reset_before, enable_before, value_before;
    while(!idle_monitor_done) begin
      @(posedge vif.clk);
      reset_before=vif.rst_n;
      enable_before=vif.sie_clk_en;
      value_before=vif.bus_idle;
      #1fs;
      if(reset_before === 1'b1 && vif.rst_n === 1'b1 && enable_before === 1'b0) begin
        if(value_before === 1'b0) idle_hold_low_checks++;
        if(value_before === 1'b1) idle_hold_high_checks++;
        if($isunknown(value_before) || $isunknown(vif.bus_idle) || value_before !== vif.bus_idle) begin
          idle_hold_violations++;
          if(idle_hold_violations==1)
            `uvm_error("BUS_IDLE_SIE_HOLD",$sformatf("bus_idle changed or became unknown on a disabled edge: before=%b after=%b",value_before,vif.bus_idle))
        end
      end
    end
  endtask


  // Sweep the last-activity boundary across the 480-clock microsecond tick.
  // The reference tick phase is reconstructed from reset release using the
  // supplied 480 MHz tick generator; it does not rely on an internal force.
  task check_bus_idle_phase(int capability, int tick_phase);
    longint unsigned anchor_cycle, relative_cycle;
    int guard;
    realtime idle_start, elapsed_ps;
    logic [1:0] j_state, k_state;

    anchor_cycle=0;
    fork
      begin
        configure_speed(capability);
      end
      begin
        @(negedge vif.rst_n);
        @(posedge vif.rst_n);
        @(posedge vif.clk); #1fs;
        // First active PHY edge after reset; cycle_count has updated.
        anchor_cycle=vif.cycle_count;
      end
    join
    if(anchor_cycle==0)
      `uvm_fatal("BUS_IDLE_PHASE_SETUP","Missing tick reference after reset")
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    if(capability==2) begin
      j_state=usb_model::symbol(FS,1);
      k_state=usb_model::symbol(FS,0);
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=0;
      repeat(32) @(negedge vif.clk);
      vif.hs_squelch=1;
      guard=0;
      while(vif.hs_term_en === 1'b1 && guard<480*3200) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("BUS_IDLE_PHASE_REVERT","HS did not revert before the FS-J idle phase")
    end else begin
      j_state=usb_model::symbol(vif.speed,1);
      k_state=usb_model::symbol(vif.speed,0);
    end
    // The K pulse is shorter than the 2.5 us qualified-resume filter.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    repeat(32) @(negedge vif.clk);
    guard=0;
    relative_cycle=(vif.cycle_count-anchor_cycle)%480;
    while(relative_cycle != tick_phase && guard<480) begin
      @(negedge vif.clk); guard++;
      relative_cycle=(vif.cycle_count-anchor_cycle)%480;
    end
    if(relative_cycle != tick_phase)
      `uvm_fatal("BUS_IDLE_PHASE_ALIGN",$sformatf("Could not reach phase=%0d",tick_phase))
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_PHASE_SETUP","bus_idle was not low after activity")
    {vif.analog_dp,vif.analog_dm}=j_state;
    idle_start=$realtime;
    guard=0;
    while(vif.bus_idle !== 1'b1 && guard<480*5100) begin
      @(negedge vif.clk); guard++;
    end
    elapsed_ps=$realtime-idle_start;
    if(vif.bus_idle !== 1'b1)
      `uvm_error("BUS_IDLE_PHASE_TIMEOUT",$sformatf("phase=%0d bus_idle did not assert",tick_phase))
    if(elapsed_ps < 5_000_000_000.0)
      `uvm_error("BUS_IDLE_PHASE_EARLY",$sformatf("phase=%0d elapsed=%0.6f ms",tick_phase,elapsed_ps/1_000_000_000.0))
    if(vif.suspended !== 1'b1)
      `uvm_error("BUS_IDLE_PHASE_SUSPEND",$sformatf("phase=%0d suspended=%b",tick_phase,vif.suspended))
    `uvm_info("BUS_IDLE_PHASE_RESULT",$sformatf("capability=%0d phase=%0d elapsed_ms=%0.6f suspended=%b bus_idle=%b",capability,tick_phase,elapsed_ps/1_000_000_000.0,vif.suspended,vif.bus_idle),UVM_LOW)
  endtask


  // Exercise activity just before or near the 5.01-ms idle threshold.
  // Each case independently restarts the device and measures a fresh J idle
  // interval following a short K pulse; no internal DUT timer is used.
  task check_activity_near_threshold(int capability, int idle_us);
    logic [1:0] j_state, k_state;
    int guard;
    bit early_idle;

    configure_speed(capability);
    vif.diag_mode=1;
    env.sie.mon.fault_mode=1;
    if(capability==2) begin
      j_state=usb_model::symbol(FS,1);
      k_state=usb_model::symbol(FS,0);
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=1;
      guard=0;
      while(vif.hs_term_en === 1'b1 && guard<480*3200) begin
        @(negedge vif.clk); guard++;
      end
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("BUS_IDLE_BOUNDARY_SETUP","HS termination did not release")
    end else begin
      j_state=usb_model::symbol(vif.speed,1);
      k_state=usb_model::symbol(vif.speed,0);
    end
    // Reset idle qualification with a pulse shorter than the resume filter.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    repeat(32) @(negedge vif.clk);
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    repeat(480*idle_us) @(negedge vif.clk);
    if(idle_us < 5000 && vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_BOUNDARY_EARLY",$sformatf("bus_idle=%b at %0d us before activity",vif.bus_idle,idle_us))
    if($isunknown(vif.bus_idle))
      `uvm_error("BUS_IDLE_BOUNDARY_UNKNOWN",$sformatf("bus_idle unknown at %0d us",idle_us))

    // Activity must clear a previously asserted indicator within the
    // existing synchronization/SIE observation budget.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    guard=0;
    while(vif.bus_idle !== 1'b0 && guard<64) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_BOUNDARY_CLEAR",$sformatf("bus_idle failed to clear after activity at %0d us",idle_us))
    repeat(32) @(negedge vif.clk);
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    early_idle=0;
    repeat(480*5000-1) begin
      @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0) early_idle=1;
    end
    if(early_idle)
      `uvm_error("BUS_IDLE_BOUNDARY_RESTART",$sformatf("bus_idle asserted early after activity at %0d us",idle_us))
    guard=0;
    while(vif.bus_idle !== 1'b1 && guard<480*110) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_error("BUS_IDLE_BOUNDARY_TIMEOUT",$sformatf("bus_idle did not reassert after activity at %0d us",idle_us))
    `uvm_info("BUS_IDLE_BOUNDARY_RESULT",$sformatf("capability=%0d activity_us=%0d early=%0b assert_after_5ms_clocks=%0d",capability,idle_us,early_idle,guard),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    logic [1:0] j_state, k_state;
    int reversion_clocks, idle_clocks, clear_clocks;
    bit was_hs, early_idle, hold_bad;
    int gate_wait;

    phase.raise_objection(this);
    idle_monitor_done=0; idle_hold_low_checks=0;
    idle_hold_high_checks=0; idle_hold_violations=0;
    fork
      monitor_bus_idle_enable();
    join_none
    initialize();
    was_hs=(vif.speed==HS);
    if(vif.phy_speed !== vif.speed)
      `uvm_fatal("BUS_IDLE_SETUP",$sformatf("capability=%0d active=%0d",vif.speed,vif.phy_speed))
    if(was_hs) begin
      j_state=usb_model::symbol(FS,1);
      k_state=usb_model::symbol(FS,0);
    end else begin
      j_state=usb_model::symbol(vif.speed,1);
      k_state=usb_model::symbol(vif.speed,0);
    end
    vif.diag_mode=1;
    env.sie.mon.fault_mode=1;
    reversion_clocks=0; early_idle=0;

    if(was_hs) begin
      // Explicit HS activity clears the shared idle timer.
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=2'b00;
      vif.hs_squelch=0;
      repeat(32) @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0)
        `uvm_error("BUS_IDLE_ACTIVITY","bus_idle not low with HS signal present")
      vif.hs_squelch=1;
      while(vif.hs_term_en === 1'b1 && reversion_clocks<480*3200) begin
        @(negedge vif.clk); reversion_clocks++;
        if(vif.bus_idle !== 1'b0) early_idle=1;
      end
      if(early_idle)
        `uvm_error("BUS_IDLE_HS_EARLY","bus_idle was high or unknown during HS idle before reversion")
      if(vif.hs_term_en !== 1'b0)
        `uvm_fatal("BUS_IDLE_REVERT","HS termination failed to release")
      if(reversion_clocks<480*3000 || reversion_clocks>480*3125)
        `uvm_error("BUS_IDLE_REVERT_TIMING",$sformatf("HS reversion after %0d clocks",reversion_clocks))
      // On HS revert present FS J to model the suspend branch. The shared
      // idle timer restarts; measure 5 ms from this new J boundary.
      {vif.analog_dp,vif.analog_dm}=j_state;
    end else begin
      // Qualified non-J activity clears the previous LS/FS idle count.
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=k_state;
      repeat(480*4) @(negedge vif.clk);
      if(vif.bus_idle !== 1'b0)
        `uvm_error("BUS_IDLE_ACTIVITY","bus_idle not low after LS/FS bus activity")
      {vif.analog_dp,vif.analog_dm}=j_state;
    end

    idle_clocks=0; early_idle=0;
    while(vif.bus_idle !== 1'b1 && idle_clocks<480*5100) begin
      @(negedge vif.clk); idle_clocks++;
      if(vif.bus_idle === 1'b1 && idle_clocks<480*5000) early_idle=1;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_fatal("BUS_IDLE_TIMEOUT",$sformatf("bus_idle did not assert within %0d clocks",idle_clocks))
    if(early_idle || idle_clocks<480*5000)
      `uvm_error("BUS_IDLE_EARLY",$sformatf("bus_idle asserted after %0d clocks; minimum is 5 ms",idle_clocks))
    if(vif.suspended !== 1'b1)
      `uvm_error("BUS_IDLE_SUSPEND","Expected suspend to have been reached during the idle interval")
    `uvm_info("BUS_IDLE_ASSERT",$sformatf("capability=%0d HS_revert_clocks=%0d J_idle_clocks=%0d total_clocks=%0d suspended=%b",vif.speed,reversion_clocks,idle_clocks,reversion_clocks+idle_clocks,vif.suspended),UVM_LOW)

    // A K transition marks new bus activity. Allow for synchronization and
    // the SIE-enable registered output; do not require pin-level zero delay.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    clear_clocks=0;
    while(vif.bus_idle !== 1'b0 && clear_clocks<64) begin
      @(negedge vif.clk); clear_clocks++;
    end
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_CLEAR",$sformatf("bus_idle did not clear within %0d clocks of activity",clear_clocks))
    `uvm_info("BUS_IDLE_CLEAR",$sformatf("bus_idle cleared %0d clocks after K was driven",clear_clocks),UVM_LOW)

    // Keep SIE updates disabled while the internal idle timer advances.
    // The registered bus_idle output must stay low until an enabled edge.
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=j_state;
    vif.sie_gate=0;
    hold_bad=0;
    repeat(480*5100) begin
      @(negedge vif.clk);
      if(vif.sie_clk_en !== 1'b0 || vif.bus_idle !== 1'b0) hold_bad=1;
    end
    if(hold_bad)
      `uvm_error("BUS_IDLE_GATE_HOLD","bus_idle or sie_clk_en changed unexpectedly while SIE updates were gated")
    @(negedge vif.clk); vif.sie_gate=1;
    gate_wait=0;
    while(vif.bus_idle !== 1'b1 && gate_wait<64) begin
      @(negedge vif.clk); gate_wait++;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_error("BUS_IDLE_GATE_RELEASE","bus_idle did not update after SIE enable resumed")
    `uvm_info("BUS_IDLE_GATE_RESULT",$sformatf("speed=%0d hold_violation=%0b clocks_to_assert_after_enable=%0d",vif.speed,hold_bad,gate_wait),UVM_LOW)

    // Check the falling update once more with SIE enable running normally.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    gate_wait=0;
    while(vif.bus_idle !== 1'b0 && gate_wait<64) begin
      @(negedge vif.clk); gate_wait++;
    end
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_GATE_CLEAR","bus_idle did not clear after activity with SIE enabled")

    // Establish bus_idle=1 before reset, so reset clearing is not vacuous.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    gate_wait=0;
    while(vif.bus_idle !== 1'b1 && gate_wait<480*5200) begin
      @(negedge vif.clk); gate_wait++;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_fatal("BUS_IDLE_RESET_SETUP","Could not establish bus_idle=1 before reset")
    @(negedge vif.clk); vif.rst_n=0;
    vif.test_mode_active=0; vif.test_sel=8'h00;
    repeat(32) @(negedge vif.clk);
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_RESET","bus_idle did not clear in reset")
    `uvm_info("BUS_IDLE_RESET_FROM_HIGH","Reset cleared an asserted bus_idle",UVM_LOW)

    // Release reset disconnected, then reconnect at J. HS-capable devices
    // reattach at FS; this case verifies only the digital idle indication.
    @(negedge vif.clk); vif.connect_en=0;
    vif.rst_n=1;
    repeat(64) @(negedge vif.clk);
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_DETACH","bus_idle did not stay low while disconnected")
    @(negedge vif.clk); vif.connect_en=1;
    gate_wait=0;
    while(vif.bus_idle !== 1'b1 && gate_wait<480*5200) begin
      @(negedge vif.clk); gate_wait++;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_fatal("BUS_IDLE_DETACH_SETUP","Could not establish bus_idle=1 after reconnect")
    @(negedge vif.clk); vif.connect_en=0;
    gate_wait=0;
    while(vif.bus_idle !== 1'b0 && gate_wait<64) begin
      @(negedge vif.clk); gate_wait++;
    end
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_DETACH_CLEAR","bus_idle did not clear after disconnect")
    repeat(32) @(negedge vif.clk);
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_DETACH_HOLD","bus_idle did not remain low while disconnected")
    `uvm_info("BUS_IDLE_DETACH_FROM_HIGH",$sformatf("Disconnect cleared asserted bus_idle in %0d clocks",gate_wait),UVM_LOW)
    `uvm_info("BUS_IDLE_RESULT",$sformatf("speed=%0d reversion_clocks=%0d J_idle_clocks=%0d clear_clocks=%0d",vif.speed,reversion_clocks,idle_clocks,clear_clocks),UVM_LOW)
    check_bus_idle_phase(int'(vif.speed),0);
    check_bus_idle_phase(int'(vif.speed),120);
    check_bus_idle_phase(int'(vif.speed),240);
    check_bus_idle_phase(int'(vif.speed),360);
    check_bus_idle_phase(int'(vif.speed),479);
    check_activity_near_threshold(int'(vif.speed),4999);
    check_activity_near_threshold(int'(vif.speed),5000);
    check_activity_near_threshold(int'(vif.speed),5009);
    @(negedge vif.clk); vif.rst_n=0; vif.connect_en=0;
    idle_monitor_done=1;
    @(negedge vif.clk);
    wait fork;
    if(idle_hold_low_checks==0 || idle_hold_high_checks==0)
      `uvm_error("BUS_IDLE_SIE_COVER",$sformatf("Need disabled-edge checks at both values: low=%0d high=%0d",idle_hold_low_checks,idle_hold_high_checks))
    `uvm_info("BUS_IDLE_SIE_RESULT",$sformatf("disabled_low=%0d disabled_high=%0d violations=%0d",idle_hold_low_checks,idle_hold_high_checks,idle_hold_violations),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
// REQ-034: test-mode requests must be ignored outside HS operation.
// PHY-48: measure from a real HS peer-packet activity boundary to bus_idle.
// The nominal window below is a project timing check, not a USB timing limit.
class usb_phy_bus_idle_hs_post_packet_test extends usb_base_test;
  `uvm_component_utils(usb_phy_bus_idle_hs_post_packet_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    realtime last_hs_activity, fs_j_start, total_ps, fs_idle_ps;
    int guard, rx_before;
    bit saw_signal, saw_quiet, early_or_unknown;

    phase.raise_objection(this);
    initialize();
    if(vif.speed != HS || vif.phy_speed !== HS || vif.hs_term_en !== 1'b1)
      `uvm_fatal("BUS_IDLE_PACKET_SETUP","Run with USB_SPEED=2 and successful HS negotiation")

    p=packet(8'h5a,3); p.speed=HS;
    rx_before=env.scb.rx_observed.size();
    saw_signal=0; saw_quiet=0; last_hs_activity=0;
    // The peer drives hs_squelch low for the packet and high at its end.
    // Observe after the falling-edge drive to avoid a testbench race.
    fork
      begin
        send_rx(p);
      end
      begin
        guard=0;
        while(!saw_quiet && guard<200000) begin
          @(negedge vif.clk); #1fs; guard++;
          if(vif.hs_squelch === 1'b0) saw_signal=1;
          if(saw_signal && vif.hs_squelch === 1'b1) begin
            saw_quiet=1; last_hs_activity=$realtime;
          end
        end
        if(!saw_quiet)
          `uvm_fatal("BUS_IDLE_PACKET_BOUNDARY","Did not observe HS packet signal and return to quiet")
      end
    join
    if(env.scb.rx_observed.size()!=rx_before+1)
      `uvm_error("BUS_IDLE_PACKET_RX","Expected the preceding HS packet at the SIE")
    if(vif.bus_idle !== 1'b0)
      `uvm_error("BUS_IDLE_PACKET_EARLY","bus_idle was not low immediately after the HS packet")

    // Keep HS quiet until the PHY reverts, then model the external line
    // transitioning to FS J at the released termination boundary.
    guard=0; early_or_unknown=0;
    while(vif.hs_term_en === 1'b1 && guard<480*3200) begin
      @(negedge vif.clk); guard++;
      if(vif.bus_idle !== 1'b0) early_or_unknown=1;
    end
    if(vif.hs_term_en !== 1'b0)
      `uvm_fatal("BUS_IDLE_PACKET_REVERT","HS termination did not release")
    if(early_or_unknown)
      `uvm_error("BUS_IDLE_PACKET_HS_EARLY","bus_idle high or unknown before HS revert")
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=usb_model::symbol(FS,1);
    fs_j_start=$realtime;
    guard=0;
    while(vif.bus_idle !== 1'b1 && guard<480*5100) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.bus_idle !== 1'b1)
      `uvm_fatal("BUS_IDLE_PACKET_TIMEOUT","bus_idle did not assert after FS J idle")
    total_ps=$realtime-last_hs_activity;
    fs_idle_ps=$realtime-fs_j_start;
    if(fs_idle_ps < 5_000_000_000.0)
      `uvm_error("BUS_IDLE_PACKET_FS_EARLY",$sformatf("FS idle=%0.6f ms",fs_idle_ps/1_000_000_000.0))
    // A +/-20 us project window accommodates tick phase, observation and
    // nominal clock tolerance around the documented 8.06-ms timing.
    if(total_ps < 8_040_000_000.0 || total_ps > 8_080_000_000.0)
      `uvm_error("BUS_IDLE_PACKET_TOTAL",$sformatf("HS packet end to bus_idle=%0.6f ms; project window=8.040..8.080 ms",total_ps/1_000_000_000.0))
    `uvm_info("BUS_IDLE_PACKET_RESULT",$sformatf("HS packet end to bus_idle=%0.6f ms, FS J idle=%0.6f ms",total_ps/1_000_000_000.0,fs_idle_ps/1_000_000_000.0),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_testmode_control_corner_test extends usb_base_test;
  `uvm_component_utils(usb_phy_testmode_control_corner_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    logic [1:0] j_state, k_state;
    bit early_idle, unexpected_tx, saw_suspend;
    int selected_speed;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    selected_speed=int'(vif.speed);
    if(vif.speed != LS && vif.speed != FS)
      `uvm_fatal("TESTMODE_LSFS_SCOPE","Run with USB_SPEED=0 (LS) or USB_SPEED=1 (FS)")
    j_state=usb_model::symbol(vif.speed,1);
    k_state=usb_model::symbol(vif.speed,0);

    for(int mode=1;mode<=4;mode++) begin
      // Reset between requests so active and selector stay stable until reset.
      if(mode>1) configure_speed(selected_speed);
      @(negedge vif.clk);
      vif.test_sel=mode;
      vif.test_mode_active=1'b1;
      repeat(80) @(negedge vif.clk);
      if(vif.tx_valid !== 1'b0 || vif.phy_speed !== vif.speed || vif.hs_term_en !== 1'b0)
        `uvm_error("TESTMODE_LSFS_IDLE",$sformatf("speed=%0d selector=%02x tx_valid=%b active=%0d hs_term=%b",vif.speed,vif.test_sel,vif.tx_valid,vif.phy_speed,vif.hs_term_en))

      // A real packet must still be accepted and decoded by the scoreboard.
      p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
      p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);

      `uvm_info("TESTMODE_LSFS_ACTIVE_CHARACTERIZATION",$sformatf("speed=%0d selector=%02x active=1: normal TX and RX exercised; suspend/idle behavior is outside interface contract",vif.speed,vif.test_sel),UVM_LOW)

      // Reset before deasserting an active request. Reapply the same selector
      // with valid low; this is the specified normal LS/FS operating condition.
      configure_speed(selected_speed);
      @(negedge vif.clk);
      vif.test_sel=mode;
      vif.test_mode_active=1'b0;
      repeat(80) @(negedge vif.clk);
      if(vif.tx_valid !== 1'b0 || vif.phy_speed !== vif.speed || vif.hs_term_en !== 1'b0)
        `uvm_error("TESTMODE_LSFS_INACTIVE_IDLE",$sformatf("speed=%0d selector=%02x valid=0 changed normal idle behavior",vif.speed,vif.test_sel))
      p=packet(8'h35,3); p.speed=vif.phy_speed; send_tx(p);
      p=packet(8'h96,3); p.speed=vif.phy_speed; send_rx(p);

      // With valid low, selectors must not inhibit suspend or bus_idle.
      // Create a fresh activity boundary and maintain J for 5.1 ms.
      vif.diag_mode=1; env.sie.mon.fault_mode=1;
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
      repeat(480*4) @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=j_state;
      early_idle=0; unexpected_tx=0; saw_suspend=0;
      for(int i=0;i<480*5100;i++) begin
        @(negedge vif.clk);
        if(i<480*5000 && vif.bus_idle === 1'b1) early_idle=1;
        if(vif.tx_valid !== 1'b0) unexpected_tx=1;
        if(vif.suspended === 1'b1) saw_suspend=1;
      end
      if(early_idle)
        `uvm_error("TESTMODE_LSFS_EARLY_IDLE",$sformatf("speed=%0d selector=%02x bus_idle before 5 ms",vif.speed,vif.test_sel))
      if(unexpected_tx)
        `uvm_error("TESTMODE_LSFS_DRIVE",$sformatf("speed=%0d selector=%02x unexpectedly drove TX",vif.speed,vif.test_sel))
      if(!saw_suspend || vif.suspended !== 1'b1 || vif.bus_idle !== 1'b1)
        `uvm_error("TESTMODE_LSFS_INHIBIT",$sformatf("speed=%0d selector=%02x active=0 expected suspend=1 bus_idle=1; got suspend=%b bus_idle=%b",vif.speed,vif.test_sel,vif.suspended,vif.bus_idle))
      `uvm_info("TESTMODE_LSFS_RESULT",$sformatf("speed=%0d selector=%02x active=0 suspended=%b bus_idle=%b tx_unexpected=%0b",vif.speed,vif.test_sel,vif.suspended,vif.bus_idle,unexpected_tx),UVM_LOW)
    end
    // End the final request under reset.
    @(negedge vif.clk); vif.rst_n=0;
    vif.test_mode_active=0; vif.test_sel=8'h00;
    repeat(24) @(negedge vif.clk);
    phase.drop_objection(this);
  endtask
endclass

// PHY-39: a short bus-activity pulse while a wakeup request is pending must
// restart the continuous-idle requirement. The request is not repeated.
class usb_phy_rwu_idle_restart_test extends usb_phy_suspend_resume_wakeup_test;
  `uvm_component_utils(usb_phy_rwu_idle_restart_test)

  function new(string n,uvm_component p);
    super.new(n,p);
  endfunction

  task run_phase(uvm_phase phase);
    logic [1:0] j_state,k_state;
    realtime idle_start,k_start,k_stop;
    int guard, before_rx, before_tx;
    bit early_k, left_suspend;
    usb_packet p;

    phase.raise_objection(this);
    initialize();
    if(vif.speed==LS) begin j_state=2'b01; k_state=2'b10; end
    else begin j_state=2'b10; k_state=2'b01; end
    wait_suspend();
    if(vif.suspended !== 1'b1 || vif.resume_k_en !== 1'b0)
      `uvm_fatal("RWU_RESTART_SETUP","PHY was not suspended with device K inactive")

    // Pulse once while suspended. The pending request must survive the
    // sub-filter activity, but it must not bypass the restarted idle timer.
    @(negedge vif.clk); vif.diag_mode=1;
    @(negedge vif.clk); vif.wakeup_req=1;
    @(negedge vif.clk); vif.wakeup_req=0;
    early_k=0;
    repeat(480*1900) begin
      @(negedge vif.clk);
      if(vif.resume_k_en !== 1'b0) early_k=1;
    end
    if(early_k)
      `uvm_error("RWU_RESTART_PRE_GLITCH","Device K started before the activity pulse")
    if(vif.suspended !== 1'b1)
      `uvm_fatal("RWU_RESTART_PRE_SUSP","PHY was not suspended before the activity pulse")

    // A 32-clock K pulse is shorter than the controller's 2.5-us K filter,
    // but it is long enough to be seen as activity by the idle counter.
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k_state;
    left_suspend=0;
    repeat(32) begin
      @(negedge vif.clk);
      if(vif.resume_k_en !== 1'b0) early_k=1;
      if(vif.suspended !== 1'b1) left_suspend=1;
    end
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=j_state;
    idle_start=$realtime;
    guard=0;
    while(vif.resume_k_en !== 1'b1 && guard<480*5200) begin
      @(negedge vif.clk); guard++;
      if(vif.suspended !== 1'b1 && vif.resume_k_en !== 1'b1) left_suspend=1;
    end
    if(vif.resume_k_en !== 1'b1)
      `uvm_fatal("RWU_RESTART_TIMEOUT","Pending request did not start K after renewed idle")
    k_start=$realtime;
    if(early_k)
      `uvm_error("RWU_RESTART_EARLY","Device K was observed before the renewed idle interval")
    if(left_suspend)
      `uvm_error("RWU_RESTART_GLITCH","Short activity caused an unexpected exit from suspend")
    if(k_start-idle_start < 5_000_000_000.0)
      `uvm_error("RWU_RESTART_MIN",$sformatf("Device K started %0.6f ms after renewed idle; minimum is 5 ms",(k_start-idle_start)/1_000_000_000.0))
    if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== k_state)
      `uvm_error("RWU_RESTART_DRIVE","Device did not drive the expected K state")

    // Model the host continuing K after device signaling, then end resume.
    {vif.analog_dp,vif.analog_dm}=k_state;
    guard=0;
    while(vif.resume_k_en === 1'b1 && guard<480*16000) begin
      @(negedge vif.clk); guard++;
    end
    k_stop=$realtime;
    if(vif.resume_k_en !== 1'b0)
      `uvm_fatal("RWU_RESTART_K_TIMEOUT","Device K did not finish")
    if(k_stop-k_start < 1_000_000_000.0 || k_stop-k_start > 15_000_000_000.0)
      `uvm_error("RWU_RESTART_WIDTH",$sformatf("Device K width=%0.3f ms",(k_stop-k_start)/1_000_000_000.0))
    repeat(480*20010) @(negedge vif.clk);
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    if(vif.speed==HS) vif.hs_squelch=1;
    repeat(128) @(negedge vif.clk);
    if(vif.speed!=HS) {vif.analog_dp,vif.analog_dm}=j_state;
    guard=0;
    while((vif.phy_speed !== vif.speed || vif.suspended !== 1'b0) && guard<480*20) begin
      @(negedge vif.clk); guard++;
    end
    if(vif.phy_speed !== vif.speed || vif.suspended !== 1'b0)
      `uvm_error("RWU_RESTART_RESUME",$sformatf("capability=%0d active=%0d suspended=%b",vif.speed,vif.phy_speed,vif.suspended))
    repeat(4000) @(negedge vif.clk);
    @(negedge vif.clk); vif.diag_mode=0;
    before_rx=env.scb.rx_observed.size(); before_tx=env.scb.tx_observed.size();
    p=packet(8'h5a,3); p.speed=vif.phy_speed; send_rx(p);
    p=packet(8'h69,3); p.speed=vif.phy_speed; send_tx(p);
    if(env.scb.rx_observed.size()!=before_rx+1 || env.scb.tx_observed.size()!=before_tx+1)
      `uvm_error("RWU_RESTART_RECOVERY",$sformatf("RX=%0d TX=%0d",env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx))
    `uvm_info("RWU_RESTART_RESULT",$sformatf("capability=%0d idle_to_K_ms=%0.6f K_width_ms=%0.3f RX=%0d TX=%0d",vif.speed,(k_start-idle_start)/1_000_000_000.0,(k_stop-k_start)/1_000_000_000.0,env.scb.rx_observed.size()-before_rx,env.scb.tx_observed.size()-before_tx),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
