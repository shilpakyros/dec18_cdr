# USB 2.0 PHY UVM regression list -- current shared testbench
# Format for MC_regression.py: <factory_registered_test> <repeat_count> <profile>
# ALL: 0,1,2 separate; LS_FS: 0,1 separate; HS: 2; MIXED: one run initially 1.
# Keep the corresponding source files included in usb_tb_pkg.sv.
# Runnability depends on the installed source versions and MC_regression.py.
# This list is not proof of compilation, functional correctness or coverage.
# The supplied MC_regression.py was not available for execution in this workspace.
#
# Newer usb_phy_elastic_random_stress_test fixes capability per run: use ALL.
# Original TX/RX random and CDR random tests can change configuration: MIXED.
# reset_clock_mode_test uses initial speed and later exercises speed changes.
# tx_data_rate_clk_test expects runner-provided USB_DEVICE_CLASS as described
# in the original list; check that the actual runner supplies it per speed.
#
# Excluded intentionally: base classes, legacy gap entries, and the hub-only
# usb_phy_testmode_hub_gap_test that intentionally reports UVM_FATAL.

# PHY plan / baseline
usb_phy_reset_clock_mode_test 1 ALL
usb_phy_tx_sie_protocol_test 1 ALL
usb_phy_tx_encoding_test 1 ALL
usb_phy_tx_eop_packet_test 1 ALL
usb_phy_cdr_lock_recovery_test 1 LS_FS
usb_phy_cdr_timing_stress_test 1 ALL
usb_phy_rx_valid_packet_test 1 ALL
usb_phy_rx_sync_guard_test 1 ALL
usb_phy_rx_eop_line_fault_test 1 ALL
usb_phy_rx_stuff_align_test 1 ALL
usb_phy_rx_bus_reset_test 1 ALL
usb_phy_rx_elastic_flow_test 1 ALL
usb_phy_rx_elastic_overflow_test 1 ALL
usb_phy_full_path_speed_test 1 ALL
usb_phy_tx_random_traffic_test 1 MIXED
usb_phy_rx_random_packet_test 1 MIXED
usb_phy_rx_random_fault_recovery_test 1 ALL
usb_phy_cdr_random_timing_test 1 MIXED
usb_phy_elastic_random_stress_test 1 ALL
usb_phy_mixed_path_random_regression_test 1 ALL
usb_phy_rx_encoding_error_test 1 ALL
usb_phy_rx_line_reset_error_test 1 ALL
usb_phy_rx_buffer_error_test 1 ALL
usb_phy_tx_data_rate_clk_test 1 ALL
usb_phy_tx_line_integrity_test 1 ALL
usb_phy_tx_inter_packet_gap_test 1 ALL
usb_phy_tx_max_length_test 1 ALL
usb_phy_tx_sie_contract_violation_test 1 ALL
usb_phy_tx_latency_phase_test 1 ALL

# Focused SIE fault smoke: supplied in user's original list. The source
# defining this class was not available for independent inspection here.
usb_phy_tx_unexpected_sop_smoke_test 1 ALL

# Control integration
usb_phy_attach_chirp_integration_test 1 ALL
usb_phy_suspend_resume_wakeup_test 1 ALL
usb_phy_hs_test_modes_test 1 HS
usb_phy_control_rx_drain_test 1 LS_FS
usb_phy_bus_idle_test 1 ALL
usb_phy_testmode_control_corner_test 1 LS_FS

# Original supplemental classes
usb_phy_cdr_edge_jitter_characterization_test 1 ALL
usb_phy_cdr_first_strobe_alignment_test 1 LS_FS
# The updated mux test also exercises LS and FS selection.
usb_phy_cdr_hs_retimer_mux_test 1 ALL
usb_phy_cdr_out_of_range_test 1 ALL
usb_phy_cdr_sample_cadence_test 1 ALL
usb_phy_cdr_timing_boundary_test 1 LS_FS
usb_phy_cdr_v8_rate_phase_test 1 ALL
usb_phy_hs_eop_sof_matrix_test 1 HS
usb_phy_mixed_fault_recovery_test 1 ALL
usb_phy_mixed_smoke_test 1 ALL
usb_phy_random_recovery_matrix_test 1 ALL
usb_phy_reset_clock_mode_v2_test 1 ALL
usb_phy_reset_inflight_test 1 ALL
usb_phy_reset_position_phase_cross_test 1 ALL
usb_phy_reset_rx_inflight_test 1 ALL
usb_phy_rx_byte_exhaustive_test 1 ALL
usb_phy_rx_dribble_test 1 LS_FS
usb_phy_rx_fault_recovery_matrix_test 1 ALL
usb_phy_rx_input_phase_sweep_test 1 ALL
usb_phy_rx_line_fault_matrix_test 1 ALL
usb_phy_rx_missing_eop_recovery_test 1 ALL
usb_phy_rx_random_test 1 ALL
usb_phy_rx_reset_phase_matrix_test 1 ALL
usb_phy_rx_reset_position_phase_cross_test 1 ALL
usb_phy_rx_stuff_fault_matrix_test 1 ALL
usb_phy_rx_test 1 ALL
usb_phy_rx_zero_byte_test 1 ALL
usb_phy_sie_phase_matrix_test 1 ALL
usb_phy_sie_ready_dependent_valid_test 1 ALL
usb_phy_sie_stability_matrix_test 1 ALL
usb_phy_sie_valid_after_eop_test 1 ALL
usb_phy_sync_tolerance_matrix_test 1 ALL
usb_phy_tx_back_to_back_gap_test 1 ALL
usb_phy_tx_byte_exhaustive_test 1 ALL
usb_phy_tx_double_sop_test 1 ALL
usb_phy_tx_no_sop_discard_test 1 ALL
usb_phy_tx_random_test 1 ALL
usb_phy_tx_reset_phase_matrix_test 1 ALL
usb_phy_tx_test 1 ALL
usb_phy_tx_underrun_test 1 ALL

# Control / power / chirp
usb_phy_rwu_active_request_test 1 ALL
usb_phy_bus_idle_hs_post_packet_test 1 HS
usb_phy_rwu_idle_restart_test 1 ALL
usb_phy_chirp_filter_margin_test 1 HS
usb_phy_hs_revert_k_resume_test 1 HS
usb_phy_hs_idle_activity_restart_test 1 HS
usb_phy_hs_capability_fs_selector_test 1 HS
usb_phy_testmode_entry_phase_test 1 HS
usb_phy_bus_idle_observed_tick_test 1 LS_FS

# CDR / reset / cross-feature
usb_phy_cdr_reset_transition_test 1 MIXED
usb_phy_fsls_reset_filter_boundary_test 1 LS_FS
usb_phy_cross_feature_directed_test 1 ALL
usb_phy_tx_reset_symbol_test 1 ALL
usb_phy_tx_reset_observed_coverage_test 1 ALL
usb_phy_cdr_fixed_random_test 1 LS_FS
usb_phy_cdr_sample_phase_test 1 LS_FS
usb_phy_cdr_edge_tracking_test 1 LS_FS

# RX drain / fault / reset additions
usb_phy_rx_hs_eop_recovery_test 1 HS
usb_phy_rx_drain_hw_reset_test 1 LS_FS
usb_phy_rx_drain_disconnect_test 1 LS_FS
usb_phy_rx_sie_phase_matrix_test 1 ALL
usb_phy_rx_drain_tail_matrix_test 1 LS_FS
usb_phy_rx_fault_matrix_fixed_test 1 ALL
usb_phy_rx_fixed_random_test 1 ALL
usb_phy_rx_se1_prefix_test 1 LS_FS
usb_phy_rx_partial_byte_sweep_test 1 ALL
usb_phy_lsfs_dribble_sweep_test 1 LS_FS
usb_phy_rx_reset_eop_test 1 ALL
usb_phy_hs_sync_even_sweep_test 1 HS
usb_phy_rx_sync_reject_boundary_test 1 ALL
usb_phy_lsfs_eop_min_width_test 1 LS_FS
usb_phy_lsfs_stuff_drain_tail_test 1 LS_FS
usb_phy_rx_exact_reset_phase_test 1 ALL

# Elastic buffer / fixed random / mixed observation
usb_phy_eb_active_stall_phase_test 1 ALL
usb_phy_eb_pointer_wrap_test 1 ALL
usb_phy_tx_fixed_random_test 1 ALL
usb_phy_mixed_fixed_matrix_test 1 ALL
usb_phy_mixed_traffic_coverage_test 1 ALL
# This robustness test sets reserved capability itself and later restores FS.
usb_phy_reserved_speed_fs_test 1 MIXED

