// PHY-10: EOP after 1..7 data bits in a final partial byte.
// Include after usb_fault_tests.sv inside usb_tb_pkg. Faulted packets are
// observed separately; each is followed by a scoreboard-checked packet.
class usb_phy_rx_partial_byte_sweep_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_partial_byte_sweep_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_partial_case(int partial_bits);
    usb_packet p;
    logic [1:0] bits[$],last_symbol,eop_symbol;
    int sync_len,keep_symbols,before_rx;
    // 00 bytes have no stuffing in data: the first zero also clears the
    // one-count inherited from the final SYNC bit. Thus the cut position
    // is an exact unstuffed bit count rather than an estimated wire offset.
    p=packet(8'h00,8);
    usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8;
    keep_symbols=sync_len+3*8+partial_bits;
    if(partial_bits<1 || partial_bits>7 || bits.size()<=keep_symbols)
      `uvm_fatal("PARTIAL_SWEEP_SETUP","Invalid partial-bit count or source length")
    while(bits.size()>keep_symbols) void'(bits.pop_back());
    if(vif.speed==HS) begin
      last_symbol=bits[bits.size()-1];
      if(last_symbol===usb_model::symbol(HS,1)) eop_symbol=usb_model::symbol(HS,0);
      else if(last_symbol===usb_model::symbol(HS,0)) eop_symbol=usb_model::symbol(HS,1);
      else `uvm_fatal("PARTIAL_SWEEP_SETUP","Final data line state is not J/K")
      repeat(8) bits.push_back(eop_symbol);
    end else begin
      bits.push_back(2'b00);
      bits.push_back(2'b00);
      bits.push_back(usb_model::symbol(vif.speed,1));
    end
    `uvm_info("PARTIAL_SWEEP_CASE",$sformatf("speed=%0d complete_bytes=3 partial_bits=%0d symbols=%0d",vif.speed,partial_bits,bits.size()),UVM_LOW)
    observe_begin();
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    observe_end();
    if(!env.sie.mon.saw_align)
      `uvm_error("PARTIAL_SWEEP_ALIGN",$sformatf("No alignment status for %0d-bit partial byte",partial_bits))
    if(env.sie.mon.fault_active_rises!=1 || vif.rx_active!==1'b0)
      `uvm_error("PARTIAL_SWEEP_ACTIVE",$sformatf("partial_bits=%0d active_intervals=%0d active=%b",partial_bits,env.sie.mon.fault_active_rises,vif.rx_active))
    before_rx=env.scb.rx_observed.size();
    clean_recovery();
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("PARTIAL_SWEEP_RECOVERY",$sformatf("Expected one recovery packet after %0d-bit case",partial_bits))
    `uvm_info("PARTIAL_SWEEP_RESULT",$sformatf("speed=%0d partial_bits=%0d align=%0b fault_bytes=%0d",vif.speed,partial_bits,env.sie.mon.saw_align,env.sie.mon.fault_bytes.size()),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    for(int partial_bits=1;partial_bits<=7;partial_bits++) begin
      if(vif.speed!==capability || vif.phy_speed!==capability)
        `uvm_fatal("PARTIAL_SWEEP_SPEED","Capability or operating speed changed")
      run_partial_case(partial_bits);
    end
    `uvm_info("PARTIAL_SWEEP_SUMMARY",$sformatf("speed=%0d completed 1..7 partial bits",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
