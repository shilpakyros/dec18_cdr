// PHY-17/41 supplement: variable-length SYNC-like tail after an LS/FS SE1.
// Include after usb_fault_tests.sv within usb_tb_pkg.
class usb_phy_rx_drain_tail_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_drain_tail_matrix_test)

  // A sample records an exercised SE1 tail and whether a clean packet was
  // observed. The normal scoreboard performs the later byte comparison.
  covergroup se1_tail_cg with function sample(int speed, int position,
                                               int tail_symbols, int recovery_observed);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1};}
    cp_position: coverpoint position {bins early={0}; bins middle={1}; bins late={2};}
    cp_tail: coverpoint tail_symbols {bins symbols_8={8}; bins symbols_16={16};
                                    bins symbols_24={24}; bins symbols_32={32};}
    cp_recovery: coverpoint recovery_observed {bins observed={1};}
    speed_position_tail_recovery: cross cp_speed,cp_position,cp_tail,cp_recovery;
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);
    se1_tail_cg=new();
  endfunction

  task run_tail_case(int position, int tail_symbols);
    usb_packet p;
    logic [1:0] bits[$], j_state, k_state, tail_state;
    int cpb, prefix_len, guard, before_rx;

    cpb=usb_model::clocks_per_bit(vif.speed);
    j_state=usb_model::symbol(vif.speed,1);
    k_state=usb_model::symbol(vif.speed,0);
    p=packet(8'h00,16);
    usb_model::encode(p,bits);
    case (position)
      0: prefix_len=8+8;
      1: prefix_len=8+56;
      default: prefix_len=8+112;
    endcase
    if (prefix_len >= bits.size()-3 || tail_symbols < 2)
      `uvm_fatal("PHY17_TAIL_SETUP", "Invalid encoded prefix or tail length")
    `uvm_info("PHY17_TAIL_CASE", $sformatf("speed=%0d position=%0d prefix_symbols=%0d tail_symbols=%0d",vif.speed,position,prefix_len,tail_symbols), UVM_LOW)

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
      @(negedge vif.clk); guard++;
    end
    if (vif.ctrl_drain !== 1'b1)
      `uvm_fatal("PHY17_TAIL_ENTRY", "SE1 did not enter drain")

    // Alternating K/J contains repeated SYNC-like transitions but no long
    // J-idle interval. End with K before beginning the idle rearm period.
    for (int i=0; i<tail_symbols; i++) begin
      tail_state = ((i%2)==0 || i==tail_symbols-1) ? k_state : j_state;
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=tail_state;
      repeat(cpb-1) begin
        @(negedge vif.clk);
        if (vif.ctrl_drain !== 1'b1 || vif.ctrl_sync_search_en !== 1'b0)
          `uvm_error("PHY17_TAIL_SEARCH", $sformatf("Drain/search changed during tail symbol=%0d drain=%b search=%b",i,vif.ctrl_drain,vif.ctrl_sync_search_en))
      end
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=j_state;
    guard=0;
    while (vif.ctrl_drain !== 1'b0 && guard < cpb*24+100) begin
      @(negedge vif.clk); guard++;
    end
    if (vif.ctrl_drain !== 1'b0)
      `uvm_fatal("PHY17_TAIL_REARM", "Drain failed to release on J idle")
    observe_end();
    if (!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY17_TAIL_STATUS", "SE1 did not produce line or aggregate error")
    if (env.sie.mon.fault_active_rises != 1 || vif.rx_active !== 1'b0)
      `uvm_error("PHY17_TAIL_GHOST", $sformatf("Active intervals=%0d final active=%b",env.sie.mon.fault_active_rises,vif.rx_active))
    before_rx=env.scb.rx_observed.size();
    clean_recovery();
    if (env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("PHY17_TAIL_RECOVERY", "Expected one clean recovery packet")
    se1_tail_cg.sample(int'(vif.speed),position,tail_symbols,
                       int'(env.scb.rx_observed.size()==before_rx+1));
    `uvm_info("PHY17_TAIL_RESULT", $sformatf("speed=%0d position=%0d tail_symbols=%0d rearm_clocks=%0d",vif.speed,position,tail_symbols,guard), UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    int cases[$], idx, temp, item, rounds;
    speed_t capability;
    phase.raise_objection(this);
    initialize();
    capability=vif.speed;
    if (capability==HS)
      `uvm_fatal("PHY17_TAIL_SCOPE", "This SE1 drain test applies to LS/FS; select USB_SPEED=0 or 1")
    rounds=1;
    if ($value$plusargs("TAIL_ROUNDS=%d",rounds)) begin end
    if (rounds<1) `uvm_fatal("PHY17_TAIL_ROUNDS", "TAIL_ROUNDS must be positive")
    for (int p=0;p<3;p++) for (int t=0;t<4;t++) cases.push_back(p*4+t);
    for (int r=0;r<rounds;r++) begin
      for (int i=cases.size()-1;i>0;i--) begin
        idx=$urandom_range(i,0); temp=cases[i]; cases[i]=cases[idx]; cases[idx]=temp;
      end
      foreach (cases[i]) begin
        if (vif.speed !== capability || vif.phy_speed !== capability)
          `uvm_fatal("PHY17_TAIL_SPEED", "Capability or active speed changed")
        item=cases[i];
        run_tail_case(item/4,8*(1+(item%4)));
      end
    end
    `uvm_info("PHY17_TAIL_SUMMARY", $sformatf("speed=%0d positions=3 tail_lengths=4 rounds=%0d cases=%0d",capability,rounds,rounds*cases.size()), UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
