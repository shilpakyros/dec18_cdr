// PHY-18: observe LS/FS registered CDR strobe phase against peer symbols.
// Include after usb_fault_tests.sv in usb_tb_pkg. This test measures the
// registered output strobe; it is not an analog receiver jitter-mask test.
class usb_phy_cdr_sample_phase_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_sample_phase_test)
  // Coverage records the local strobe/count checks and packet observation;
  // the normal scoreboard still compares the packet in its checking phase.
  covergroup sample_phase_cg with function sample(int speed, int phase_index,
                                                  int rate_case, int pattern,
                                                  int local_ok);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:3]};}
    cp_rate: coverpoint rate_case {bins negative={0}; bins nominal={1}; bins positive={2};}
    cp_pattern: coverpoint pattern {bins bits_55={8'h55}; bins bits_aa={8'haa}; bins bits_ff={8'hff};}
    cp_local_ok: coverpoint local_ok {bins observed={1};}
    speed_phase_rate_pattern: cross cp_speed,cp_phase,cp_rate,cp_pattern,cp_local_ok;
  endgroup

  function new(string name,uvm_component parent);
    super.new(name,parent);
    sample_phase_cg=new();
  endfunction

  task run_phase_case(int phase_index, int rate_case, byte unsigned value);
    usb_packet p;
    logic [1:0] symbols[$],idle;
    int samples[], cpb, current_index, before_rx, errors, sample_total;
    real ppm, bit_period_ps, phase_ps, bit_start_ps, delta_ps;
    real min_percent,max_percent,percent;
    bit driving,unknown_strobe;
    cpb=usb_model::clocks_per_bit(vif.speed);
    case(rate_case) 0:ppm=-250.0; 1:ppm=0.0; default:ppm=250.0; endcase
    // ppm represents source frequency, not bit-period deviation.
    bit_period_ps=(2083.333333*cpb)/(1.0+ppm/1000000.0);
    phase_ps=phase_index*500.0;
    idle=usb_model::symbol(vif.speed,1);
    p=packet(value,8);
    usb_model::encode(p,symbols);
    samples=new[symbols.size()];
    foreach(samples[i]) samples[i]=0;
    current_index=-1; bit_start_ps=0.0; driving=1; unknown_strobe=0;
    min_percent=1000.0; max_percent=-1.0; sample_total=0; errors=0;
    before_rx=env.scb.rx_observed.size();
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    `uvm_info("CDR_PHASE_CASE",$sformatf("speed=%0d input_phase_ps=%0.1f frequency_ppm=%0.1f pattern=%02x symbol_period_ps=%0.3f",vif.speed,phase_ps,ppm,value,bit_period_ps),UVM_LOW)
    fork
      begin : peer_drive
        @(negedge vif.clk); #(phase_ps * 1ps);
        foreach(symbols[i]) begin
          current_index=i;
          bit_start_ps=$realtime;
          {vif.analog_dp,vif.analog_dm}=symbols[i];
          #(bit_period_ps * 1ps);
        end
        current_index=-1;
        {vif.analog_dp,vif.analog_dm}=idle;
        driving=0;
      end
      begin : strobe_measure
        while(driving) begin
          @(posedge vif.clk); #1fs;
          if(vif.cdr_strobe!==1'b0 && vif.cdr_strobe!==1'b1)
            unknown_strobe=1;
          // Ignore acquisition SYNC and EOP. Every wire data symbol,
          // including a stuffed zero, should have one registered sample.
          if(vif.cdr_strobe===1'b1 && current_index>=8 && current_index<symbols.size()-3) begin
            delta_ps=$realtime-bit_start_ps;
            percent=100.0*delta_ps/bit_period_ps;
            if(percent<min_percent) min_percent=percent;
            if(percent>max_percent) max_percent=percent;
            samples[current_index]++;
            sample_total++;
            if({vif.cdr_dp_out,vif.cdr_dm_out}!==symbols[current_index]) begin
              errors++;
              `uvm_error("CDR_PHASE_SYMBOL",$sformatf("index=%0d expected=%b observed=%b phase_percent=%0.2f",current_index,symbols[current_index],{vif.cdr_dp_out,vif.cdr_dm_out},percent))
            end
          end
        end
      end
    join
    repeat(4000) @(negedge vif.clk);
    for(int i=8;i<symbols.size()-3;i++) begin
      if(samples[i]!=1) begin
        errors++;
        `uvm_error("CDR_PHASE_COUNT",$sformatf("symbol=%0d strobes=%0d",i,samples[i]))
      end
    end
    if(unknown_strobe) `uvm_error("CDR_PHASE_X","CDR strobe was unknown while driving")
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("CDR_PHASE_PACKET",$sformatf("expected one RX packet, observed=%0d",env.scb.rx_observed.size()-before_rx))
    sample_phase_cg.sample(int'(vif.speed),phase_index,rate_case,int'(value),
                          int'(errors==0 && !unknown_strobe &&
                               env.scb.rx_observed.size()==before_rx+1));
    `uvm_info("CDR_PHASE_RESULT",$sformatf("speed=%0d input_phase_ps=%0.1f frequency_ppm=%0.1f pattern=%02x data_symbols=%0d strobes=%0d min_registered_phase_percent=%0.2f max_registered_phase_percent=%0.2f errors=%0d",vif.speed,phase_ps,ppm,value,symbols.size()-11,sample_total,min_percent,max_percent,errors),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    speed_t capability;
    byte unsigned patterns[3];
    phase.raise_objection(this);
    initialize(); capability=vif.speed;
    if(capability!=LS && capability!=FS)
      `uvm_fatal("CDR_PHASE_SCOPE","Use USB_SPEED=0 or 1; HS retimer has a separate contract")
    patterns[0]=8'h55; patterns[1]=8'haa; patterns[2]=8'hff;
    for(int phase_index=0;phase_index<4;phase_index++)
      for(int rate_case=0;rate_case<3;rate_case++)
        foreach(patterns[i]) begin
          if(vif.speed!==capability || vif.phy_speed!==capability)
            `uvm_fatal("CDR_PHASE_SPEED","Capability or operating speed changed")
          run_phase_case(phase_index,rate_case,patterns[i]);
        end
    `uvm_info("CDR_PHASE_SUMMARY",$sformatf("speed=%0d cases=36",capability),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
