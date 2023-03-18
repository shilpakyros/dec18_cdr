// PHY-17 supplement: guaranteed fault/position matrix in randomized order.
// Include after usb_fault_tests.sv inside usb_tb_pkg.
// Uses the existing run_fault() checks and scoreboard-checked recovery packet.
class usb_phy_rx_fault_matrix_fixed_test extends usb_phy_rx_random_fault_recovery_test;
  `uvm_component_utils(usb_phy_rx_fault_matrix_fixed_test)

  // Samples completed stimulus/recovery attempts; scoreboard and UVM
  // reports determine correctness. Exclusions represent impossible matrix
  // combinations, not waivers of failed tests.
  covergroup fault_position_cg with function sample(int speed, int kind, int pos);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_fault: coverpoint kind {
      bins broken_sync={0}; bins se1={1}; bins missing_stuff={2};
      bins missing_eop={3}; bins partial_byte={4}; bins malformed_eop={5};
      bins stuck_symbol={6};
    }
    cp_position: coverpoint pos {bins early={0}; bins middle={1}; bins late={2};}
    speed_fault_position: cross cp_speed, cp_fault, cp_position {
      // These faults have one applicable scenario location in this test.
      ignore_bins single_position = binsof(cp_fault) intersect {0,3,5} &&
                                    binsof(cp_position) intersect {1,2};
      // LS/FS SE0-to-K malformed EOP is not an HS EOP.
      ignore_bins hs_malformed_eop = binsof(cp_speed) intersect {2} &&
                                     binsof(cp_fault) intersect {5};
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    fault_position_cg=new();
  endfunction

  task run_phase(uvm_phase phase);
    int cases[$];
    int hits[7][3];
    int rounds, extra, idx, item, temp, kind, pos, length, total;
    speed_t capability;

    phase.raise_objection(this);
    initialize();
    capability = vif.speed;
    rounds = 1;
    extra = 0;
    if ($value$plusargs("FAULT_ROUNDS=%d", rounds)) begin end
    if ($value$plusargs("EXTRA_FAULTS=%d", extra)) begin end
    if (rounds < 1 || extra < 0)
      `uvm_fatal("PHY17_MATRIX_ARGS", "FAULT_ROUNDS must be >=1 and EXTRA_FAULTS >=0")
    foreach (hits[k,p]) hits[k][p] = 0;
    total = 0;

    // kind: 0 broken SYNC, 1 SE1, 2 stuffing, 3 missing EOP,
    // 4 partial byte, 5 LS/FS malformed EOP, 6 stuck symbol.
    // SYNC and EOP faults have one meaningful location; do not claim
    // early/middle/late coverage for those. Kind 5 is not applicable at HS.
    for (int k=0; k<7; k++) begin
      if (capability == HS && k == 5) continue;
      if (k == 0 || k == 3 || k == 5) cases.push_back(k*3);
      else for (int p=0; p<3; p++) cases.push_back(k*3+p);
    end

    for (int round=0; round<rounds; round++) begin
      // Fisher-Yates shuffle; seed is supplied through the simulator.
      for (int j=cases.size()-1; j>0; j--) begin
        idx = $urandom_range(j, 0);
        temp=cases[j]; cases[j]=cases[idx]; cases[idx]=temp;
      end
      foreach (cases[j]) begin
        item=cases[j]; kind=item/3; pos=item%3;
        if (vif.speed !== capability || vif.phy_speed !== capability)
          `uvm_fatal("PHY17_MATRIX_SPEED", $sformatf("Expected speed %0d, capability=%0d active=%0d", capability, vif.speed, vif.phy_speed))
        length=$urandom_range(24,8);
        `uvm_info("PHY17_MATRIX_CASE", $sformatf("round=%0d speed=%0d fault=%0d position=%0d length=%0d", round, capability, kind, pos, length), UVM_LOW)
        run_fault(kind,pos,length);
        fault_position_cg.sample(int'(capability),kind,pos);
        hits[kind][pos]++; total++;
      end
    end

    repeat (extra) begin
      idx=$urandom_range(cases.size()-1,0);
      item=cases[idx]; kind=item/3; pos=item%3;
      if (vif.speed !== capability || vif.phy_speed !== capability)
        `uvm_fatal("PHY17_MATRIX_SPEED", "Capability or operating speed changed")
      length=$urandom_range(24,8);
      run_fault(kind,pos,length);
      fault_position_cg.sample(int'(capability),kind,pos);
      hits[kind][pos]++; total++;
    end

    foreach (cases[j]) begin
      item=cases[j]; kind=item/3; pos=item%3;
      `uvm_info("PHY17_MATRIX_COVER", $sformatf("speed=%0d fault=%0d position=%0d cases=%0d", capability, kind, pos, hits[kind][pos]), UVM_LOW)
      if (hits[kind][pos] < rounds)
        `uvm_error("PHY17_MATRIX_MISSING", $sformatf("fault=%0d position=%0d count=%0d", kind, pos, hits[kind][pos]))
    end
    `uvm_info("PHY17_MATRIX_SUMMARY", $sformatf("speed=%0d matrix_cases=%0d rounds=%0d extra=%0d total=%0d", capability, cases.size(), rounds, extra, total), UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
