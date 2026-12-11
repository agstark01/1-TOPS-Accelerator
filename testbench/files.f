// =============================================================================
// RTL & Verification File List (files.f)
// =============================================================================

// Include directories
+incdir+.
+incdir+../src
+incdir+../testbench

// -----------------------------------------------------------------------------
// 1. RTL Design Source Files (../src)
// -----------------------------------------------------------------------------
// Datapath & Memory Submodules
../src/buffer.v
../src/remapunit.v
../src/img_memory.v
../src/clause_weight_loader.v
../src/conv_units_column.v
../src/tm_datapath.v
../src/tm_controller.v

// Top-Level Accelerator Core
../src/rconvcotm.v

// Leaf Compute Modules (keep active when `define USE_LEAF_STUBS is disabled)
../src/pxpos_pyposs_vpatch_idx_calulator.v
../src/xmatch_ymatch_unit.v
../src/class_rule_extractor.v
../src/convolution.v
../src/class_sum_argmax.v

// AHB-Lite Bus Wrapper
../src/ahb_wrapper_rconvcotm.v

// -----------------------------------------------------------------------------
// 2. Testbench Files (../testbench)
// -----------------------------------------------------------------------------
../testbench/tb_ahb_rconvcotm_loader.v
