// PHY-01 robustness: reserved capability 2'b11 falls back to FS in this RTL.
// Include after usb_fault_tests.sv within usb_tb_pkg. The reserved input is
// not a USB speed; traffic is checked in a separate diagnostic window.
class usb_phy_reserved_speed_fs_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_reserved_speed_fs_test)
  function new(string name,uvm_component parent);
    super.new(name,parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    usb_wire_frame frame;
    logic [1:0] symbols[$];
    byte unsigned decoded[$],rx_bytes[$];
    byte unsigned expected[3];
    string decode_error;
    int guard,rx_sops,rx_eops,before_tx,before_rx;
    bit source_done,wire_done,rx_done,bad_rx_status;
    phase.raise_objection(this);
    expected[0]=8'h3c; expected[1]=8'h55; expected[2]=8'ha5;
    // Set reserved capability before reset release; hold it for this test.
    @(negedge vif.clk);
    vif.rst_n=0; vif.sie_gate=1; vif.speed=speed_t'(2'b11);
    vif.connect_en=0; vif.hs_squelch=1; vif.wakeup_req=0;
    vif.test_mode_active=0; vif.test_sel=0;
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0; vif.sof=0;
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    {vif.analog_dp,vif.analog_dm}=usb_model::symbol(FS,1);
    repeat(20) @(negedge vif.clk);
    vif.rst_n=1; repeat(20) @(negedge vif.clk);
    vif.connect_en=1; repeat(160) @(negedge vif.clk);
    if(vif.speed!==speed_t'(2'b11) || vif.phy01_selected_speed!==FS || vif.phy_speed!==FS || vif.pu_en!==1'b1 || vif.hs_term_en!==1'b0)
      `uvm_fatal("RESERVED_FS_SETUP",$sformatf("capability=%0d selected=%0d active=%0d pu=%b term=%b",vif.speed,vif.phy01_selected_speed,vif.phy_speed,vif.pu_en,vif.hs_term_en))
    `uvm_info("RESERVED_FS_SETUP","Reserved capability held; selected and active speed are FS",UVM_LOW)

    // Drive TX by enabled SIE handshakes and decode the sampled wire at FS.
    frame=usb_wire_frame::type_id::create("reserved_fs_wire"); frame.speed=FS;
    source_done=0; wire_done=0;
    fork
      begin : send_reserved_tx
        for(int i=0;i<3;i++) begin
          @(negedge vif.clk);
          vif.sie_valid=1; vif.sie_data=expected[i]; vif.sie_sop=(i==0); vif.sie_eop=(i==2);
          guard=0;
          do begin
            @(posedge vif.clk); guard++;
            if(guard>100000) `uvm_fatal("RESERVED_FS_TX_HANDSHAKE","SIE byte timed out")
          end while(!(vif.sie_clk_en===1'b1 && vif.sie_ready===1'b1));
        end
        @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
        source_done=1;
      end
      begin : capture_reserved_tx
        int n;
        n=0;
        while(vif.tx_valid!==1'b1 && n<100000) begin @(negedge vif.clk); n++; end
        if(vif.tx_valid!==1'b1) `uvm_fatal("RESERVED_FS_TX_START","No TX frame")
        n=0;
        while(vif.tx_valid===1'b1 && n<100000) begin
          frame.samples.push_back({vif.dp,vif.dm});
          @(negedge vif.clk); n++;
        end
        if(vif.tx_valid!==1'b0) `uvm_fatal("RESERVED_FS_TX_END","TX did not release")
        wire_done=1;
      end
    join
    decode_error=usb_wire_decoder::decode(frame,0,decoded);
    if(!source_done || !wire_done || decode_error!="" || decoded.size()!=3)
      `uvm_error("RESERVED_FS_TX",$sformatf("source=%b wire=%b decode=%s bytes=%0d",source_done,wire_done,decode_error,decoded.size()))
    else foreach(expected[i]) if(decoded[i]!==expected[i])
      `uvm_error("RESERVED_FS_TX_BYTE",$sformatf("index=%0d expected=%02x actual=%02x",i,expected[i],decoded[i]))

    // Drive the FS peer waveform and independently collect enabled RX bytes.
    p=packet(8'h00,3); p.speed=FS;
    foreach(expected[i]) p.data[i]=expected[i];
    usb_model::encode(p,symbols);
    rx_done=0; rx_sops=0; rx_eops=0; bad_rx_status=0;
    fork
      begin
        drive_symbols(symbols,2083.333333*40);
        repeat(4000) @(negedge vif.clk);
        rx_done=1;
      end
      begin
        while(!rx_done) begin
          @(posedge vif.clk);
          if(vif.sie_clk_en===1'b1) begin
            if(vif.rx_active===1'b1 && vif.rx_error!==1'b0) bad_rx_status=1;
            if(vif.rx_valid===1'b1) begin
              rx_bytes.push_back(vif.data_out);
              if(vif.rx_sop===1'b1) rx_sops++;
              if(vif.rx_eop===1'b1) rx_eops++;
            end else if(vif.rx_sop===1'b1 || vif.rx_eop===1'b1) bad_rx_status=1;
          end
        end
      end
    join
    if(rx_bytes.size()!=3 || rx_sops!=1 || rx_eops!=1 || bad_rx_status || vif.rx_active!==1'b0)
      `uvm_error("RESERVED_FS_RX",$sformatf("bytes=%0d SOP=%0d EOP=%0d bad_status=%b active=%b",rx_bytes.size(),rx_sops,rx_eops,bad_rx_status,vif.rx_active))
    if(rx_bytes.size()==3) foreach(expected[i]) if(rx_bytes[i]!==expected[i])
      `uvm_error("RESERVED_FS_RX_BYTE",$sformatf("index=%0d expected=%02x actual=%02x",i,expected[i],rx_bytes[i]))
    if(vif.speed!==speed_t'(2'b11) || vif.phy_speed!==FS)
      `uvm_error("RESERVED_FS_CHANGED","Capability or active fallback changed during traffic")
    `uvm_info("RESERVED_FS_RESULT",$sformatf("wire_samples=%0d decoded_TX_bytes=%0d RX_bytes=%0d SOP=%0d EOP=%0d",frame.samples.size(),decoded.size(),rx_bytes.size(),rx_sops,rx_eops),UVM_LOW)

    // Restore the legal FS capability through reset and check normal paths.
    configure_speed(1);
    before_tx=env.scb.tx_observed.size(); before_rx=env.scb.rx_observed.size();
    send_tx(packet(8'h69,3)); send_rx(packet(8'h5a,3));
    if(env.scb.tx_observed.size()!=before_tx+1 || env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("RESERVED_FS_RECOVERY","Expected one scored TX and one scored RX packet")
    `uvm_info("RESERVED_FS_DONE","Reserved-speed diagnostic and legal FS recovery completed",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass
