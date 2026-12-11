# ==============================================================================
# ModelSim / QuestaSim Automation Script (run.do) for AHB Wrapper Testbench
# Usage:
#   GUI Mode  : vsim -do run.do
#   Batch Mode: vsim -c -do run.do
# ==============================================================================

# Quit any existing simulation session cleanly
quit -sim

# Create and map the work library
if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

# Compile Verilog/SystemVerilog sources using the file list
# Ensure files.f includes ahb_wrapper_rconvcotm.v and tb_ahb_rconvcotm_loader.v
vlog -sv +acc -f files.f

# Launch simulation with full visibility (+acc) for hierarchical probing
vsim -voptargs="+acc" work.tb_ahb_rconvcotm_loader

# Log all internal signals recursively in case you inspect waves later
log -r /*

# Only add waveform dividers if running in GUI mode (not -c batch mode)
if {![batch_mode]} {
    view wave
    delete wave *

    add wave -divider "AHB-Lite Bus & Interrupts"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hclk
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hresetn
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hsel
    add wave -position insertpoint -radix hex sim:/tb_ahb_rconvcotm_loader/ahb_haddr16
    add wave -position insertpoint -radix binary sim:/tb_ahb_rconvcotm_loader/ahb_htrans
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hwrite
    add wave -position insertpoint -radix hex sim:/tb_ahb_rconvcotm_loader/ahb_hwdata
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hready
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hreadyout
    add wave -position insertpoint -radix hex sim:/tb_ahb_rconvcotm_loader/ahb_hrdata
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/ahb_hresp
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/irq_result
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/irq_error
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/irq_merged

    add wave -divider "AHB Wrapper Handshake & Stall Logic"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/sw_rst
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/wr_data
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/wr_control
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/rd_result
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/core_ready
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/stream_valid
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/stall
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/stall_cnt
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/drop_word
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/result_pending
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/error_flag

    add wave -divider "Core Resets & Controller FSM"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/accel_rst
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_rst
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_rst_accepted
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_controller/current_state
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/init_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/start_compute
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/params_read_rdy
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/clause_read_rdy
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/weight_read_rdy
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_data_read_rdy
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/params_cfg_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/clause_cfg_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/weight_cfg_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_cfg_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/cfg_done

    add wave -divider "Decoded Model Parameters"
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_patch_size
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_stride
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_clause_limit
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_classes
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_weight_limit
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_img_width
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/cfg_img_height

    add wave -divider "Clause & Weight Loader Bus"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/clause_wr_en
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/clause_wr_id
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/clause_wr_word
    add wave -position insertpoint -radix hex sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/clause_wr_data
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/weight_wr_en
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/weight_wr_clause
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/weight_wr_word
    add wave -position insertpoint -radix hex sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/u_clause_weight_loader/weight_wr_data

    add wave -divider "Image Scanner & Residue Stream"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/mem_img_stream_en
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_col_valid
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_block_id
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_wc
    add wave -position insertpoint -radix binary sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_col_data
    add wave -position insertpoint -radix binary sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/u_tm_datapath/residues
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_scan_done

    add wave -divider "Inference & Handshake Outputs"
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/img_inference_done
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/result_valid
    add wave -position insertpoint -radix unsigned sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/result
    add wave -position insertpoint sim:/tb_ahb_rconvcotm_loader/dut/u_rconvcotm/result_read

    configure wave -namecolwidth 320
    configure wave -valuecolwidth 100
}

# Run simulation until $finish
run -all

# Zoom full in GUI mode
if {![batch_mode]} {
    wave zoom full
}
