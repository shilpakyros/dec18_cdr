// Additional matrix tests; no internal RTL force is used.

class usb_phy_cdr_sample_cadence_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_cdr_sample_cadence_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction

  task run_phase(uvm_phase phase);

    usb_packet p;

    int cpb;
    int samples;
    int gap;
    int previous;

    bit bad_gap;

    phase.raise_objection(this);

    initialize();

    cpb = usb_model::clocks_per_bit(vif.speed);

    for (int phase_index = 0; phase_index < 8; phase_index++) begin

      p = packet(8'h00, 16);

      samples  = 0;
      previous = -1;
      bad_gap  = 0;

      fork

        timed_packet(
          p,
          0.0,
          0.0,
          phase_index * 200.0
        );

        begin

          repeat (20 * cpb)
            @(posedge vif.clk);

          for (int t = 0; t < 80 * cpb; t++) begin

            @(posedge vif.clk);

            if (vif.cdr_strobe === 1'b1) begin

              samples++;

              if (previous >= 0) begin

                gap = t - previous;

                if (gap < cpb - 2 || gap > cpb + 2)
                  bad_gap = 1;

              end

              previous = t;

            end

          end

        end

      join

      if (samples < 78 || samples > 82 || bad_gap) begin

        `uvm_error(
          "CDR_CADENCE",
          $sformatf(
            "phase %0d: samples=%0d bad_gap=%0b",
            phase_index,
            samples,
            bad_gap
          )
        )

      end

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_sie_stability_matrix_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_sie_stability_matrix_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task one_violation(int kind);

    int guard;
    int before_count;

    vif.diag_mode = 1;

    // Start a one-byte packet so a second SOP will stall
    // while it transmits.

    @(negedge vif.clk);

    vif.sie_data  = 8'h00;
    vif.sie_sop   = 1;
    vif.sie_eop   = 1;
    vif.sie_valid = 1;

    guard = 0;

    do begin

      @(posedge vif.clk);
      guard++;

      if (guard > 500000)
        `uvm_fatal(
          "HANDSHAKE_TIMEOUT",
          "Opening byte not accepted"
        )

    end while (!(vif.sie_clk_en && vif.sie_ready));

    @(negedge vif.clk);

    vif.sie_valid = 0;
    vif.sie_sop   = 0;
    vif.sie_eop   = 0;

    guard = 0;

    while (vif.tx_valid !== 1'b1) begin

      @(negedge vif.clk);
      guard++;

      if (guard > 500000)
        `uvm_fatal(
          "TX_TIMEOUT",
          "Opening packet did not start"
        )

    end

    @(negedge vif.clk);

    vif.sie_valid = 1;
    vif.sie_data  = 8'h12;
    vif.sie_sop   = 1;
    vif.sie_eop   = 1;

    guard = 0;

    do begin

      @(posedge vif.clk);
      guard++;

      if (guard > 500000)
        `uvm_fatal(
          "STALL_TIMEOUT",
          "No enabled stalled edge observed"
        )

    end while (!(vif.sie_clk_en && !vif.sie_ready));

    before_count = vif.sie_violation_count;

    @(negedge vif.clk);

    case (kind)
      0: vif.sie_valid = 0;
      1: vif.sie_data  = 8'h34;
      2: vif.sie_sop   = 0;
      3: vif.sie_eop   = 0;
      4: vif.sie_data  = 8'hxx;
    endcase

    repeat (4)
      @(negedge vif.clk);

    if (vif.sie_violation_count <= before_count)
      `uvm_error(
        "SIE_MATRIX",
        $sformatf(
          "Violation case %0d was not detected",
          kind
        )
      )

    vif.sie_valid = 0;
    vif.sie_sop   = 0;
    vif.sie_eop   = 0;
    vif.sie_data  = 0;

    repeat (
      100 * usb_model::clocks_per_bit(vif.speed) + 100
    )
      @(negedge vif.clk);

    if (vif.tx_valid !== 0)
      `uvm_error(
        "SIE_HANG",
        "TX remains active after violated handshake"
      )

    vif.rst_n = 0;

    repeat (20)
      @(negedge vif.clk);

    vif.rst_n = 1;

    repeat (40)
      @(negedge vif.clk);

    configure_speed(int'(vif.speed));

    send_tx(packet(8'h5a));

  endtask


  task run_phase(uvm_phase phase);

    phase.raise_objection(this);

    initialize();

    for (int kind = 0; kind < 5; kind++)
      one_violation(kind);

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// TX underrun test
//
// LS/FS:
//   - Test underrun after 1, 2 and 4 accepted bytes.
//   - Check internal underrun indication.
//   - Check default eight-one unstuffed abort and LS/FS EOP.
//   - Ask the independent wire decoder to reject the frame
//     specifically because the stuffed zero is missing.
//   - Send one clean scoreboard-checked recovery packet.
//
// HS:
//   - Retain the existing single-byte underrun/EOP case.
//   - HS CRC complement remains a protocol/SIE responsibility.
// ============================================================

class usb_phy_tx_underrun_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_tx_underrun_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task check_one_underrun(int byte_count);

    logic [1:0] samples[$];
    logic [1:0] symbols[$];

    usb_wire_frame frame;

    byte unsigned decoded[$];

    string decode_error;

    bit observed_underrun;
    bit finished;

    int cpb;
    int guard;
    int expected_len;
    int eop_start;
    int accepted_count;

    cpb = usb_model::clocks_per_bit(vif.speed);

    observed_underrun = 0;
    finished          = 0;
    accepted_count    = 0;

    samples.delete();
    symbols.delete();
    decoded.delete();

    vif.diag_mode = 1;

    `uvm_info(
      "UNDERRUN_CASE",
      $sformatf(
        "Starting underrun case: speed=%0d accepted_bytes=%0d",
        vif.speed,
        byte_count
      ),
      UVM_LOW
    )

    fork

      // Capture the actual DUT wire samples.

      begin

        guard = 0;

        while (vif.tx_valid !== 1'b1) begin

          @(negedge vif.clk);
          guard++;

          if (guard > 500000)
            `uvm_fatal(
              "UNDERRUN_TIMEOUT",
              "TX did not start"
            )

        end

        while (vif.tx_valid === 1'b1) begin

          samples.push_back({vif.dp, vif.dm});

          @(negedge vif.clk);

          if (samples.size() > 500000)
            `uvm_fatal(
              "UNDERRUN_TIMEOUT",
              "TX failed to end"
            )

        end

        finished = 1;

      end

      // Present byte_count bytes. None is marked with EOP.
      // After the final accepted byte, withhold the next byte.

      begin

        for (int byte_index = 0;
             byte_index < byte_count;
             byte_index++) begin

          int accept_guard;

          accept_guard = 0;

          @(negedge vif.clk);

          vif.sie_valid = 1;
          vif.sie_data  = 8'h00;
          vif.sie_sop   = (byte_index == 0);
          vif.sie_eop   = 0;

          do begin

            @(posedge vif.clk);
            accept_guard++;

            if (accept_guard > 500000)
              `uvm_fatal(
                "UNDERRUN_TIMEOUT",
                $sformatf(
                  "SIE byte %0d was not accepted",
                  byte_index
                )
              )

          end while (!(vif.sie_clk_en && vif.sie_ready));

          accepted_count++;

        end

        @(negedge vif.clk);

        vif.sie_valid = 0;
        vif.sie_sop   = 0;
        vif.sie_eop   = 0;

      end

      // Observe the existing internal underrun tap.

      begin

        while (!finished) begin

          @(posedge vif.clk);

          if (vif.tx_underrun)
            observed_underrun = 1;

        end

      end

    join

    if (accepted_count != byte_count) begin

      `uvm_error(
        "UNDERRUN_ACCEPT",
        $sformatf(
          "Expected %0d accepted bytes; observed %0d",
          byte_count,
          accepted_count
        )
      )

    end

    if (!observed_underrun)
      `uvm_error(
        "UNDERRUN",
        "Internal underrun pulse was not observed"
      )

    if (samples.size() % cpb)
      `uvm_error(
        "UNDERRUN_WIDTH",
        "Partial symbol in abort frame"
      )

    // Convert PHY-clock samples into line symbols.

    for (int i = 0; i + cpb <= samples.size(); i += cpb) begin

      for (int k = 1; k < cpb; k++) begin

        if (samples[i + k] !== samples[i])
          `uvm_error(
            "UNDERRUN_SYMBOL",
            "Line changed inside a bit time"
          )

      end

      symbols.push_back(samples[i]);

    end

    // For the selected all-zero bytes:
    //
    // LS/FS:
    //   8 SYNC + 8*byte_count data + 8 abort + 3 EOP
    //
    // HS:
    //   32 SYNC + 8 data + 8 EOP
    //
    // The HS case below is deliberately limited to one byte,
    // preserving the previously implemented HS behavior.

    if (vif.speed == HS)
      expected_len = 48;
    else
      expected_len = 8 + 8 * byte_count + 8 + 3;

    if (symbols.size() != expected_len) begin

      `uvm_error(
        "UNDERRUN_LENGTH",
        $sformatf(
          "speed=%0d byte_count=%0d got=%0d expected=%0d symbols",
          vif.speed,
          byte_count,
          symbols.size(),
          expected_len
        )
      )

    end else if (vif.speed == HS) begin

      eop_start = symbols.size() - 8;

      if (symbols[eop_start] === symbols[eop_start - 1])
        `uvm_error(
          "UNDERRUN_HS_EOP",
          "No initial HS EOP transition"
        )

      for (int i = eop_start + 1;
           i < symbols.size();
           i++) begin

        if (symbols[i] !== symbols[eop_start])
          `uvm_error(
            "UNDERRUN_HS_EOP",
            "HS EOP level was not held"
          )

      end

    end else begin

      eop_start = symbols.size() - 3;

      if (
        symbols[eop_start]     !== 2'b00 ||
        symbols[eop_start + 1] !== 2'b00 ||
        symbols[eop_start + 2] !== usb_model::symbol(vif.speed, 1)
      )
        `uvm_error(
          "UNDERRUN_EOP",
          "Invalid LS/FS EOP after abort"
        )

      // With the architecture default ABORT_ONES=8,
      // all eight abort symbols must remain at the preceding
      // line level because NRZ ones create no transition.

      for (int i = eop_start - 8;
           i < eop_start;
           i++) begin

        if (symbols[i] !== symbols[eop_start - 9])
          `uvm_error(
            "UNDERRUN_ABORT",
            "Expected eight unstuffed NRZ ones"
          )

      end

    end

    // Independently decode the captured TX frame.
    //
    // The LS/FS abort must be rejected specifically as a
    // missing stuffed zero, not accepted as a clean packet.

    frame = usb_wire_frame::type_id::create(
      "underrun_frame"
    );

    frame.speed = vif.phy_speed;

    foreach (samples[i])
      frame.samples.push_back(samples[i]);

    decode_error = usb_wire_decoder::decode(
      frame,
      1'b0,
      decoded
    );

    if (vif.speed != HS) begin

      if (
        decode_error.len() < 20 ||
        decode_error.substr(0, 19) != "missing stuffed zero"
      ) begin

        `uvm_error(
          "UNDERRUN_DECODE",
          $sformatf(
            "Expected independent decoder to report missing stuffed zero; got '%s'",
            decode_error
          )
        )

      end else begin

        `uvm_info(
          "UNDERRUN_DECODE",
          $sformatf(
            "Expected stuffing violation detected: %s",
            decode_error
          ),
          UVM_LOW
        )

      end

    end else begin

      // In HS, this test preserves the existing observation
      // that the PHY terminates with an ordinary HS EOP.
      // Protocol CRC-complement checking is outside this test.

      if (decode_error != "") begin

        `uvm_error(
          "UNDERRUN_HS_DECODE",
          $sformatf(
            "HS frame decoder returned '%s'",
            decode_error
          )
        )

      end

    end

    `uvm_info(
      "UNDERRUN_RESULT",
      $sformatf(
        "speed=%0d accepted=%0d symbols=%0d underrun=%0b",
        vif.speed,
        accepted_count,
        symbols.size(),
        observed_underrun
      ),
      UVM_LOW
    )

    repeat (100)
      @(negedge vif.clk);

    vif.diag_mode = 0;

    // One clean recovery packet per fault case.
    // The existing scoreboard plans and compares it.

    send_tx(packet(8'h5a));

  endtask


  task run_phase(uvm_phase phase);

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS) begin

      check_one_underrun(1);

    end else begin

      check_one_underrun(1);
      check_one_underrun(2);
      check_one_underrun(4);

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_rx_line_fault_matrix_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_rx_line_fault_matrix_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] b[$];

    int sync_len;
    int index;

    phase.raise_objection(this);

    initialize();

    sync_len = (vif.speed == HS) ? 32 : 8;

    for (int pos = 0; pos < 3; pos++) begin

      p = packet(8'ha5, 16);

      usb_model::encode(p, b);

      case (pos)
        0:       index = sync_len + 4;
        1:       index = sync_len + 60;
        default: index = sync_len + 116;
      endcase

      b[index] = 2'b11;

      fault_cg.sample(int'(vif.speed), 1, pos);

      observe_begin();

      drive_symbols(
        b,
        2083.333333 * usb_model::clocks_per_bit(vif.speed)
      );

      observe_end();

      if (!env.sie.mon.saw_line &&
          !env.sie.mon.saw_error)
        `uvm_error(
          "LINE_MATRIX",
          $sformatf(
            "SE1 at position %0d produced no line/aggregate error",
            pos
          )
        )

      clean_recovery();

    end

    if (vif.speed != HS) begin

      p = packet(8'h00, 2);

      usb_model::encode(p, b);

      // Replace EOP J with K.

      b[b.size() - 1] = usb_model::symbol(vif.speed, 0);

      fault_cg.sample(int'(vif.speed), 1, 2);

      observe_begin();

      drive_symbols(
        b,
        2083.333333 * usb_model::clocks_per_bit(vif.speed)
      );

      observe_end();

      if (!env.sie.mon.saw_line &&
          !env.sie.mon.saw_error)
        `uvm_error(
          "BAD_EOP",
          "SE0-to-K EOP produced no line/aggregate error"
        )

      clean_recovery();

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_tx_no_sop_discard_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_tx_no_sop_discard_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    bit saw_tx;

    int cpb;

    phase.raise_objection(this);

    initialize();

    vif.diag_mode = 1;

    cpb = usb_model::clocks_per_bit(vif.speed);

    saw_tx = 0;

    fork

      begin

        int guard;

        guard = 0;

        @(negedge vif.clk);

        vif.sie_valid = 1;
        vif.sie_data  = 8'h33;
        vif.sie_sop   = 0;
        vif.sie_eop   = 0;

        do begin

          @(posedge vif.clk);
          guard++;

          if (guard > 500000)
            `uvm_fatal(
              "NON_SOP_TIMEOUT",
              "Non-SOP byte was not acknowledged"
            )

        end while (!(vif.sie_clk_en && vif.sie_ready));

        @(negedge vif.clk);

        vif.sie_valid = 0;

      end

      begin

        repeat (40 * cpb + 100) begin

          @(negedge vif.clk);

          if (vif.tx_valid === 1'b1)
            saw_tx = 1;

        end

      end

    join

    if (saw_tx)
      `uvm_error(
        "NON_SOP",
        "Non-SOP idle head generated a packet"
      )

    vif.diag_mode = 0;

    send_tx(packet(8'ha5));

    phase.drop_objection(this);

  endtask

endclass


// v8 + USB source-rate boundary test.
// HS retimer assumes phase-locked input.

class usb_phy_cdr_v8_rate_phase_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_cdr_v8_rate_phase_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    real limit_ppm;
    real offset_ppm;

    phase.raise_objection(this);

    initialize();

    limit_ppm = (vif.speed == LS) ? 15000.0 :
                (vif.speed == FS) ? 2500.0 :
                                    0.0;

    for (int sign = -1; sign <= 1; sign++) begin

      if (vif.speed == HS && sign != 0)
        continue;

      offset_ppm = sign * limit_ppm;

      for (int p = 0; p < 8; p++) begin

        timed_packet(
          packet(8'h55, 16),
          offset_ppm,
          0.0,
          p * 200.0
        );

      end

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_rx_stuff_fault_matrix_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_rx_stuff_fault_matrix_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] b[$];
    logic [1:0] prev;

    int candidates[$];

    int sync_len;
    int end_len;
    int ones;
    int choice;

    phase.raise_objection(this);

    initialize();

    sync_len = (vif.speed == HS) ? 32 : 8;
    end_len  = (vif.speed == HS) ? 8 : 3;

    for (int position = 0; position < 3; position++) begin

      p = packet(8'hff, 16);

      usb_model::encode(p, b);

      candidates.delete();

      ones = 1;
      prev = b[sync_len - 1];

      for (
        int i = sync_len;
        i < b.size() - end_len;
        i++
      ) begin

        if (ones == 6) begin

          if (b[i] === prev)
            `uvm_fatal(
              "STUFF_SETUP",
              "Nominal model lacks expected stuffed transition"
            )

          candidates.push_back(i);

          ones = 0;
          prev = b[i];

        end else begin

          if (b[i] === prev)
            ones++;
          else
            ones = 0;

          prev = b[i];

        end

      end

      if (candidates.size() < 3)
        `uvm_fatal(
          "STUFF_SETUP",
          "Insufficient stuffing positions in source"
        )

      case (position)

        0:
          choice = candidates[0];

        1:
          choice = candidates[candidates.size() / 2];

        default:
          choice = candidates[candidates.size() - 1];

      endcase

      b[choice] = b[choice - 1];

      fault_cg.sample(
        int'(vif.speed),
        2,
        position
      );

      observe_begin();

      drive_symbols(
        b,
        2083.333333 * usb_model::clocks_per_bit(vif.speed)
      );

      observe_end();

      if (
        vif.speed != HS &&
        !env.sie.mon.saw_stuff &&
        !env.sie.mon.saw_error
      )
        `uvm_error(
          "STUFF_MATRIX",
          $sformatf(
            "No error for LS/FS stuffed-bit violation position %0d",
            position
          )
        )

      if (
        vif.speed == HS &&
        !env.sie.mon.saw_active
      )
        `uvm_error(
          "HS_EOP",
          $sformatf(
            "No HS packet activity for violation position %0d",
            position
          )
        )

      if (env.sie.mon.fault_bytes.size() > p.data.size())
        `uvm_error(
          "FAULT_GHOST",
          "Fault packet generated more bytes than transmitted"
        )

      for (
        int j = 0;
        j < env.sie.mon.fault_bytes.size() &&
        j < p.data.size();
        j++
      ) begin

        if (env.sie.mon.fault_bytes[j] !== p.data[j])
          `uvm_error(
            "FAULT_PREFIX",
            $sformatf(
              "Fault packet byte %0d did not match valid prefix",
              j
            )
          )

      end

      clean_recovery();

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_cdr_out_of_range_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_cdr_out_of_range_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    logic [1:0] b[$];

    usb_packet p;

    real ppm;
    real period_ps;

    int cpb;

    phase.raise_objection(this);

    initialize();

    cpb = usb_model::clocks_per_bit(vif.speed);

    for (int sign = -1; sign <= 1; sign += 2) begin

      ppm = sign * (
        (vif.speed == LS) ? 30000.0 :
        (vif.speed == FS) ? 5000.0  :
                            10000.0
      );

      p = packet(8'h55, 16);

      usb_model::encode(p, b);

      period_ps =
        2083.333333 * cpb * (1.0 + ppm / 1000000.0);

      observe_begin();

      drive_symbols(
        b,
        period_ps,
        0.0,
        700.0
      );

      observe_end();

      `uvm_info(
        "CDR_OUT_OF_RANGE",
        $sformatf(
          "speed=%0d ppm=%0f rx_bytes=%0d error=%0b; characterization only",
          vif.speed,
          ppm,
          env.sie.mon.fault_bytes.size(),
          env.sie.mon.saw_error
        ),
        UVM_LOW
      )

      clean_recovery();

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_rx_missing_eop_recovery_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_rx_missing_eop_recovery_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    logic [1:0] b[$];

    usb_packet p;

    int end_len;
    int cpb;
    int count_before;

    phase.raise_objection(this);

    initialize();

    cpb = usb_model::clocks_per_bit(vif.speed);

    p = packet(8'h00, 8);

    usb_model::encode(p, b);

    end_len = (vif.speed == HS) ? 8 : 3;

    repeat (end_len)
      void'(b.pop_back());

    observe_begin();

    drive_symbols(
      b,
      2083.333333 * cpb
    );

    repeat (40 * cpb + 4000)
      @(negedge vif.clk);

    if (vif.rx_active !== 0)
      `uvm_error(
        "MISSING_EOP_TIMEOUT",
        "RX stayed active after source returned to idle"
      )

    count_before = env.sie.mon.fault_bytes.size();

    repeat (20 * cpb)
      @(negedge vif.clk);

    if (
      env.sie.mon.fault_bytes.size() != count_before
    )
      `uvm_error(
        "GHOST_RX",
        "Extra RX data appeared after idle"
      )

    env.sie.mon.fault_mode = 0;

    clean_recovery();

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_rx_zero_byte_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_rx_zero_byte_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] b[$];

    phase.raise_objection(this);

    initialize();

    // SYNC followed immediately by EOP is an interface corner,
    // not a complete valid USB packet containing a PID.

    p = usb_packet::type_id::create("empty_rx");

    p.speed = vif.speed;
    p.sof   = 0;

    usb_model::encode(p, b);

    observe_begin();

    drive_symbols(
      b,
      2083.333333 * usb_model::clocks_per_bit(vif.speed)
    );

    observe_end();

    if (!env.sie.mon.saw_active)
      `uvm_error(
        "ZERO_RX",
        "Empty frame produced no RxActive interval"
      )

    if (env.sie.mon.fault_bytes.size() != 0)
      `uvm_error(
        "ZERO_RX",
        "Empty frame generated unexpected RX bytes"
      )

    if (env.sie.mon.saw_error)
      `uvm_error(
        "ZERO_RX",
        "Empty frame unexpectedly asserted RxError"
      )

    clean_recovery();

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_rx_dribble_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_rx_dribble_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] b[$];

    int eop;

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS)
      `uvm_fatal(
        "DRIBBLE_SCOPE",
        "This test is for LS/FS dribble only"
      )

    p = packet(8'h00);

    usb_model::encode(p, b);

    eop = b.size() - 3;

    // Add one extra no-transition symbol before EOP.

    b.insert(eop, b[eop - 1]);

    env.scb.expected_rx++;
    env.scb.write_peer_rx(p);

    drive_symbols(
      b,
      2083.333333 * usb_model::clocks_per_bit(vif.speed)
    );

    repeat (4000)
      @(negedge vif.clk);

    clean_recovery();

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_tx_back_to_back_gap_test extends usb_base_test;

  `uvm_component_utils(usb_phy_tx_back_to_back_gap_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet_seq a;
    usb_packet_seq b;

    int before_n;
    int cpb;

    longint gap;

    phase.raise_objection(this);

    initialize();

    cpb = usb_model::clocks_per_bit(vif.speed);

    for (int delta = 0; delta < 4; delta++) begin

      before_n = env.scb.tx_observed.size();

      a = usb_packet_seq::type_id::create("a");
      a.pkt = packet(8'hfc);

      b = usb_packet_seq::type_id::create("b");
      b.pkt = packet(8'h55);

      env.scb.expected_tx += 2;

      a.start(env.sie.sqr);

      repeat (delta * cpb)
        @(negedge vif.clk);

      b.start(env.sie.sqr);

      repeat (100 * cpb + 100)
        @(negedge vif.clk);

      if (env.scb.tx_observed.size() != before_n + 2)
        `uvm_error(
          "B2B",
          "Missing packet in TX gap sweep"
        )
      else begin

        gap =
          longint'(env.scb.tx_observed[before_n + 1].start_cycle)
          - longint'(env.scb.tx_observed[before_n].end_cycle)
          - 1;

        if (gap < 2 * cpb)
          `uvm_error(
            "B2B_GAP",
            $sformatf(
              "Released gap %0d clocks below rev3 minimum %0d",
              gap,
              2 * cpb
            )
          )

      end

    end

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_tx_double_sop_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_tx_double_sop_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task push_raw(
    byte unsigned value,
    bit sop,
    bit eop
  );

    int guard;

    guard = 0;

    @(negedge vif.clk);

    vif.sie_valid = 1;
    vif.sie_data  = value;
    vif.sie_sop   = sop;
    vif.sie_eop   = eop;

    do begin

      @(posedge vif.clk);
      guard++;

      if (guard > 500000)
        `uvm_fatal(
          "DOUBLE_SOP_TIMEOUT",
          "Raw SIE byte was not acknowledged"
        )

    end while (!(vif.sie_clk_en && vif.sie_ready));

  endtask


  task run_phase(uvm_phase phase);

    bit done;

    int underruns;
    int cpb;

    phase.raise_objection(this);

    initialize();

    cpb = usb_model::clocks_per_bit(vif.speed);

    vif.diag_mode = 1;

    done      = 0;
    underruns = 0;

    fork

      begin

        while (!done) begin

          @(posedge vif.clk);

          if (vif.tx_underrun)
            underruns++;

        end

      end

    join_none

    push_raw(8'h00, 1, 0);
    push_raw(8'h55, 1, 1);

    @(negedge vif.clk);

    vif.sie_valid = 0;
    vif.sie_sop   = 0;
    vif.sie_eop   = 0;

    repeat (150 * cpb + 100)
      @(negedge vif.clk);

    done = 1;

    if (underruns < 1)
      `uvm_error(
        "DOUBLE_SOP",
        "Missing underrun when a new SOP cuts short the packet"
      )

    if (vif.tx_valid !== 0)
      `uvm_error(
        "DOUBLE_SOP",
        "TX remained active beyond watchdog"
      )

    vif.diag_mode = 0;

    send_tx(packet(8'h5a));

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_sie_ready_dependent_valid_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_sie_ready_dependent_valid_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    int transfers;
    bit saw_unknown;

    transfers   = 0;
    saw_unknown = 0;

    phase.raise_objection(this);

    initialize();

    vif.diag_mode = 1;

    @(negedge vif.clk);

    vif.sie_data = 8'h55;
    vif.sie_sop  = 1;
    vif.sie_eop  = 1;

    repeat (400) begin

      @(negedge vif.clk);

      if ($isunknown(vif.sie_ready)) begin
        saw_unknown  = 1;
        vif.sie_valid = 0;
      end else begin
        vif.sie_valid = vif.sie_ready;
      end

      @(posedge vif.clk);

      if (vif.sie_clk_en &&
          vif.sie_valid &&
          vif.sie_ready)
        transfers++;

    end

    `uvm_info(
      "READY_DEPENDENT",
      $sformatf(
        "out-of-contract response: transfers=%0d ready_unknown=%0b",
        transfers,
        saw_unknown
      ),
      UVM_LOW
    )

    @(negedge vif.clk);

    vif.sie_valid = 0;
    vif.sie_sop   = 0;
    vif.sie_eop   = 0;

    vif.rst_n = 0;

    repeat (20)
      @(negedge vif.clk);

    vif.rst_n = 1;

    repeat (40)
      @(negedge vif.clk);

    configure_speed(int'(vif.speed));

    send_tx(packet(8'h5a));

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_sie_valid_after_eop_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_sie_valid_after_eop_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    int transfers;
    int guard;
    int cpb;

    phase.raise_objection(this);

    initialize();

    vif.diag_mode = 1;

    cpb = usb_model::clocks_per_bit(vif.speed);

    transfers = 0;
    guard     = 0;

    @(negedge vif.clk);

    vif.sie_valid = 1;
    vif.sie_data  = 8'h55;
    vif.sie_sop   = 1;
    vif.sie_eop   = 1;

    do begin

      @(posedge vif.clk);
      guard++;

      if (guard > 500000)
        `uvm_fatal(
          "HELD_VALID_TIMEOUT",
          "First packet not accepted"
        )

    end while (!(vif.sie_clk_en && vif.sie_ready));

    repeat (32) begin

      @(posedge vif.clk);

      if (vif.sie_clk_en && vif.sie_ready)
        transfers++;

    end

    @(negedge vif.clk);

    vif.sie_valid = 0;
    vif.sie_sop   = 0;
    vif.sie_eop   = 0;

    repeat (150 * cpb + 100)
      @(negedge vif.clk);

    if (vif.tx_valid !== 0)
      `uvm_error(
        "HELD_VALID_HANG",
        "TX did not return to idle"
      )

    `uvm_info(
      "HELD_VALID",
      $sformatf(
        "Extra enabled handshakes while valid held=%0d",
        transfers
      ),
      UVM_LOW
    )

    vif.diag_mode = 0;

    send_tx(packet(8'h5a));

    phase.drop_objection(this);

  endtask

endclass


class usb_phy_cdr_edge_jitter_characterization_test
  extends usb_fault_base;

  `uvm_component_utils(usb_phy_cdr_edge_jitter_characterization_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] b[$];

    real nominal_ps;
    real jitter_ps;

    phase.raise_objection(this);

    initialize();

    nominal_ps =
      2083.333333 * usb_model::clocks_per_bit(vif.speed);

    p = packet(8'h00, 16);

    usb_model::encode(p, b);

    for (int magnitude = 1; magnitude <= 3; magnitude++) begin

      jitter_ps = nominal_ps * 0.025 * magnitude;

      observe_begin();

      drive_symbols(
        b,
        nominal_ps,
        jitter_ps,
        350.0
      );

      observe_end();

      `uvm_info(
        "CDR_JITTER",
        $sformatf(
          "characterization speed=%0d alternating period offset=%0f ps received=%0d error=%0b",
          vif.speed,
          jitter_ps,
          env.sie.mon.fault_bytes.size(),
          env.sie.mon.saw_error
        ),
        UVM_LOW
      )

      clean_recovery();

    end

    phase.drop_objection(this);

  endtask

endclass
