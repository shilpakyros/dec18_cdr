// PHY-17/41: check bytes delivered before an LS/FS SE1 injection.
// Include after usb_fault_tests.sv inside usb_tb_pkg.
class usb_phy_rx_se1_prefix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_se1_prefix_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  // Translate an unstuffed data-bit index into a wire-symbol index. Starting
  // with the final SYNC 1, skip mandatory stuffed symbols exactly as the
  // source format requires. This mapping does not inspect DUT internals.
  function int data_bit_symbol(ref logic [1:0] symbols[$], int target);
    logic [1:0] prev,cur;
    int ones,bit_count;
    bit value;
    prev=symbols[7]; ones=1; bit_count=0;
    for(int i=8;i<symbols.size()-3;i++) begin
      cur=symbols[i];
      value=(cur==prev);
      prev=cur;
      if(ones==6) begin
        if(value!=0) return -1;
        ones=0;
      end else begin
        if(bit_count==target) return i;
        bit_count++;
        if(value) ones++; else ones=0;
      end
    end
    return -1;
  endfunction

  task run_case(int target, int position);
    usb_packet p;
    logic [1:0] bits[$];
    int symbol_index, before_rx, maximum_bytes;
    p=packet(8'h00,16);
    foreach(p.data[i]) p.data[i]=byte'(3+17*i);
    usb_model::encode(p,bits);
    symbol_index=data_bit_symbol(bits,target);
    if(symbol_index<8 || symbol_index>=bits.size()-3)
      `uvm_fatal("SE1_PREFIX_SETUP",$sformatf("No wire symbol for data bit %0d",target))
    bits[symbol_index]=2'b11;
    maximum_bytes=target/8;
    `uvm_info("SE1_PREFIX_CASE",$sformatf("speed=%0d position=%0d target_data_bit=%0d wire_symbol=%0d maximum_complete_prefix_bytes=%0d",vif.speed,position,target,symbol_index,maximum_bytes),UVM_LOW)
    observe_begin();
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    observe_end();
    if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("SE1_PREFIX_STATUS","SE1 produced no line or aggregate error")
    if(env.sie.mon.fault_active_rises!=1 || vif.rx_active!==1'b0)
      `uvm_error("SE1_PREFIX_GHOST",$sformatf("active_intervals=%0d active=%b",env.sie.mon.fault_active_rises,vif.rx_active))
    if(env.sie.mon.fault_bytes.size()>maximum_bytes)
      `uvm_error("SE1_PREFIX_COUNT",$sformatf("delivered=%0d maximum_before_fault=%0d",env.sie.mon.fault_bytes.size(),maximum_bytes))
    foreach(env.sie.mon.fault_bytes[i]) begin
      if(i>=p.data.size() || env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("SE1_PREFIX_BYTE",$sformatf("index=%0d observed=%02x expected=%02x",i,env.sie.mon.fault_bytes[i],p.data[i]))
    end
    before_rx=env.scb.rx_observed.size();
    clean_recovery();
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("SE1_PREFIX_RECOVERY","Expected one clean recovery packet")
    `uvm_info("SE1_PREFIX_RESULT",$sformatf("speed=%0d position=%0d fault_bit=%0d delivered_prefix_bytes=%0d maximum=%0d",vif.speed,position,target,env.sie.mon.fault_bytes.size(),maximum_bytes),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("SE1_PREFIX_SCOPE","Run with USB_SPEED=0 or 1; HS termination is separate")
    run_case(4,0);
    run_case(60,1);
    run_case(116,2);
    `uvm_info("SE1_PREFIX_SUMMARY",$sformatf("speed=%0d early/middle/late cases completed",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
