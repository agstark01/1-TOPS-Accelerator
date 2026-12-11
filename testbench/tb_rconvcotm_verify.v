`timescale 1ns/1ps
// =====================================================================================================================
// tb_rconvcotm_verify : self-checking, stage-by-stage verification of rconvcotm against the TMU software model
// ---------------------------------------------------------------------------------------------------------------------
// Device under test : rconvcotm (top level: tm_controller + img_memory + tm_datapath). The AHB wrapper is not used.
// Software model    : TMU TMCoalescedClassifier. Golden values come only from TMU functions (notebook cells F1-F4),
//                     stimulus from notebook cell F4b.
//
// Stages compared (sample by sample, inside the simulation):
//   M1  clause include memory   conv_units_column.clause_pad          vs  clause_bank.get_literals()            (once)
//   M2  clause weights          conv_units_column.weight_word_reg     vs  weight_banks[c].get_weights()          (once)
//   S0  image memory            img_memory.mem                        vs  input image (binarized)
//   S1  patch extraction        window of each compute unit + Y/X     vs  clause_bank.prepare_X()  (676 x 118 bits)
//                               thermometer codes, in TMU literal order
//   S2  patch-wise clause out   convolution: fire_q & eval_match      vs  calculate_clause_outputs_patchwise()
//   S3  clause outputs          conv_units_column.clause_op           vs  calculate_clause_outputs_predict()
//   S4  class sums              class_sum_argmax.sum_q (per class)    vs  predict(return_class_sums=True)
//   S5  predicted class         rconvcotm.result                      vs  predict()
// Additional checks: every one of the 676 patches is evaluated exactly once per sample (patch coverage), no X/Z on
// any captured stage, no stream overflow error, per-sample watchdog.
//
// Files (run the simulation from the notebook folder):
//   INDIR   (cell F4b): params.hex, clauses.hex, weights.hex, images.hex
//   GOLDDIR (cell F4) : ta_include.txt, weights.txt, patch_literals.txt, patchwise.txt, clause_out.txt,
//                       class_sums.txt, pred.txt, labels.txt     (cell F1: W_BITS = 9, CS_BITS = 9 + clog2(NCL))
//   OUTDIR  (written) : hw_*.txt in the same format as GOLDDIR (for notebook cells F6-F11), tb_report.txt
//
// Icarus : iverilog -g2012 -o tb.vvp -s tb_rconvcotm_verify tb_rconvcotm_verify.v <rtl>/*.v  &&  vvp -n tb.vvp
//          (exclude ahb_wrapper_rconvcotm.v or keep -s; parameters with -P tb_rconvcotm_verify.NSAMP=100 etc.)
// Vivado : add this file as simulation source, top = tb_rconvcotm_verify, copy the three folders next to the xsim run dir.
//
// NCL must equal the number of clauses of the TMU model AND the MAX_CLAUSEN the core is built with (the core clamps the
// clause count to MAX_CLAUSEN; clauses above it would be lost silently).
// =====================================================================================================================
module tb_rconvcotm_verify;
    // ------------------------------------------------------------------ configuration
    parameter NCL      = 140;            // clauses (TMU number_of_clauses = MAX_CLAUSEN of the core) 1120
    parameter NCLS     = 10;             // classes
    parameter NSAMP    = 20;             // samples (= N_SAMPLES of the notebook)
    parameter H        = 28;             // image size (square)
    parameter K        = 5;              // patch size (3, 5 or 7)
    parameter STRIDE   = 1;              // TMU convolution uses stride 1
    parameter PHYS     = 32;             // physical image size of the core (rconvcotm IMG_WIDTH / IMG_HEIGHT)
    parameter MAXCYC   = 200000;         // watchdog: clock cycles per sample
    parameter CHECK    = 1;              // 1: compare with GOLDDIR inside the simulation, 0: only dump OUTDIR
    parameter INDIR    = "/home/23EC01002/BoppuSirCode/TestingIII/tb_inputs/";
    parameter GOLDDIR  = "/home/23EC01002/BoppuSirCode/TestingIII/sw_golden/";
    parameter OUTDIR   = "/home/23EC01002/BoppuSirCode/TestingIII/hw_results/";

    localparam NPX   = H - K + 1;        // patches per row = per column (26)
    localparam NP    = NPX * NPX;        // patches per image (676)
    localparam NPOS  = H - K;            // thermometer bits per axis (25)
    localparam NFEAT = 2 * NPOS + K * K; // 59
    localparam NLIT  = 2 * NFEAT;        // 118
    localparam TW    = PHYS - 3;         // thermometer width inside the core (29)
    localparam CSW   = 9 + $clog2(NCL);  // class-sum width of class_sum_argmax (SUM_W = 17 for 200 clauses)
    localparam WPC   = (NCLS + 2) / 3;   // packed weight words per clause (4)

    // ------------------------------------------------------------------ DUT
    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg         i_rst_n = 1'b0, accel_rst = 1'b0, init_done = 1'b0, start_compute = 1'b0;
    reg         result_read = 1'b0, img_rst = 1'b0;
    reg         params_valid = 1'b0, clause_valid = 1'b0, weight_valid = 1'b0, img_data_valid = 1'b0;
    reg  [31:0] model_params = 32'd0, clause_write = 32'd0, weight_write = 32'd0, img_data = 32'd0;
    wire        params_read_rdy, clause_read_rdy, weight_read_rdy, img_data_read_rdy;
    wire        params_cfg_done, clause_cfg_done, weight_cfg_done, img_cfg_done, cfg_done;
    wire        img_scan_done, img_inference_done, result_valid;
    wire [3:0]  result;
    wire        clause_overflow_err, weight_overflow_err, img_overflow_err;

    rconvcotm #(.MAX_CLAUSEN(NCL), .MAX_CLASSN(NCLS), .IMG_WIDTH(PHYS), .IMG_HEIGHT(PHYS)) dut (
        .clk(clk), .i_rst_n(i_rst_n), .accel_rst(accel_rst),
        .init_done(init_done), .start_compute(start_compute), .result_read(result_read), .img_rst(img_rst),
        .params_valid(params_valid), .model_params(model_params), .params_ld_done(1'b0), .params_read_rdy(params_read_rdy),
        .clause_valid(clause_valid), .clause_write(clause_write), .clause_ld_done(1'b0), .clause_read_rdy(clause_read_rdy),
        .weight_valid(weight_valid), .weight_write(weight_write), .weight_ld_done(1'b0), .weight_read_rdy(weight_read_rdy),
        .img_data_valid(img_data_valid), .img_data(img_data), .img_ld_done(1'b0), .img_data_read_rdy(img_data_read_rdy),
        .params_cfg_done(params_cfg_done), .clause_cfg_done(clause_cfg_done), .weight_cfg_done(weight_cfg_done),
        .img_cfg_done(img_cfg_done), .cfg_done(cfg_done), .img_scan_done(img_scan_done),
        .img_inference_done(img_inference_done), .result(result), .result_valid(result_valid),
        .clause_overflow_err(clause_overflow_err), .weight_overflow_err(weight_overflow_err),
        .img_overflow_err(img_overflow_err));

    // ------------------------------------------------------------------ hierarchical tap points (edit here if renamed)
    `define DP   dut.u_tm_datapath
    `define PC   dut.u_tm_datapath.u_pxpos_pyposs_vpatch_idx_calulator
    `define CSA  dut.u_tm_datapath.u_class_sum_argmax
    `define COL0 dut.u_tm_datapath.g_col[0].u_conv_units_column

    // ------------------------------------------------------------------ stimulus (cell F4b)
    reg [31:0] params_mem [0:0];
    reg [31:0] clause_mem [0:NCL*8-1];
    reg [31:0] weight_mem [0:NCL*WPC-1];
    reg [31:0] image_mem  [0:NSAMP*H-1];

    // ------------------------------------------------------------------ golden values (cell F4)
    reg [NLIT-1:0] g_ta   [0:NCL-1];
    reg [8:0]      g_w    [0:NCL*NCLS-1];          // clause-major: clause k, class c at k*NCLS + c
    reg [NLIT-1:0] g_lit  [0:NSAMP*NP-1];
    reg [NCL-1:0]  g_pw   [0:NSAMP*NP-1];
    reg [NCL-1:0]  g_co   [0:NSAMP-1];
    reg [CSW-1:0]  g_cs   [0:NSAMP*NCLS-1];
    reg [3:0]      g_pred [0:NSAMP-1];
    reg [3:0]      g_lab  [0:NSAMP-1];

    // ------------------------------------------------------------------ hardware capture, per sample
    reg [NLIT-1:0]  h_lit  [0:NP-1];               // S1
    reg [NCL-1:0]   h_pw   [0:NP-1];               // S2
    integer         h_cnt  [0:NP-1];               // evaluations per patch (coverage)
    reg [CSW-1:0]   h_cs   [0:NCLS-1];             // S4
    reg [NCL-1:0]   h_co;                          // S3
    reg [3:0]       h_pred;                        // S5
    integer         therm_err;                     // thermometer bits set outside the image range

    // ------------------------------------------------------------------ patch events
    // A compute unit k completes a window on the column where conv_enable & cu_active[k] is 1 (cycle t). The window
    // register holds the full patch, and fire_q / eval_match of every clause are valid, in cycle t+1. The patch
    // position is taken from the core's thermometer codes in cycle t and registered with the event.
    reg  [7:0]      evt_q;
    reg  [TW-1:0]   yth_q [0:7];
    reg  [TW-1:0]   xth_q;
    integer         pid_q [0:7];
    integer         kk;

    function integer popc(input [TW-1:0] t);
        integer i;
        begin popc = 0; for (i = 0; i < TW; i = i + 1) popc = popc + t[i]; end
    endfunction

    always @(posedge clk) begin
        for (kk = 0; kk < 8; kk = kk + 1) begin
            evt_q[kk] <= `DP.conv_enable & `DP.cu_active[kk];
            yth_q[kk] <= `PC.ypos_flat[kk*TW +: TW];
            pid_q[kk] <= popc(`PC.ypos_flat[kk*TW +: TW]) * NPX + popc(`PC.xpos);
        end
        xth_q <= `PC.xpos;
    end

    // S1: literal vector of the patch as held by the hardware, in TMU order:
    //     [Y thermometer (NPOS)] [X thermometer (NPOS)] [pixels row-major, K*K] [negation of all 59]
    // The window shifts each new column into bit 0, so image column x+c of row r is conv_unit[r][K-1-c].
    task automatic cap_patch(input integer pid, input [TW-1:0] yt, input [TW-1:0] xt,
                             input [6:0] w0, input [6:0] w1, input [6:0] w2, input [6:0] w3,
                             input [6:0] w4, input [6:0] w5, input [6:0] w6);
        reg [NLIT-1:0] v; reg [6:0] row; integer t, r, c;
        begin
            v = {NLIT{1'b0}};
            for (t = 0; t < NPOS; t = t + 1) begin v[t] = yt[t]; v[NPOS + t] = xt[t]; end
            for (r = 0; r < K; r = r + 1) begin
                case (r) 0: row = w0; 1: row = w1; 2: row = w2; 3: row = w3; 4: row = w4; 5: row = w5; default: row = w6; endcase
                for (c = 0; c < K; c = c + 1) v[2*NPOS + r*K + c] = row[K-1-c];
            end
            for (t = 0; t < NFEAT; t = t + 1) v[NFEAT + t] = ~v[t];
            if ((yt >> NPOS) != 0 || (xt >> NPOS) != 0) therm_err = therm_err + 1;
            if (pid >= 0 && pid < NP) begin h_lit[pid] = v; h_cnt[pid] = h_cnt[pid] + 1; end
            else therm_err = therm_err + 1;
        end
    endtask

    always @(posedge clk) if (evt_q[0]) cap_patch(pid_q[0], yth_q[0], xth_q, `COL0.u_convolution_0.conv_unit[0], `COL0.u_convolution_0.conv_unit[1], `COL0.u_convolution_0.conv_unit[2], `COL0.u_convolution_0.conv_unit[3], `COL0.u_convolution_0.conv_unit[4], `COL0.u_convolution_0.conv_unit[5], `COL0.u_convolution_0.conv_unit[6]);
    always @(posedge clk) if (evt_q[1]) cap_patch(pid_q[1], yth_q[1], xth_q, `COL0.u_convolution_1.conv_unit[0], `COL0.u_convolution_1.conv_unit[1], `COL0.u_convolution_1.conv_unit[2], `COL0.u_convolution_1.conv_unit[3], `COL0.u_convolution_1.conv_unit[4], `COL0.u_convolution_1.conv_unit[5], `COL0.u_convolution_1.conv_unit[6]);
    always @(posedge clk) if (evt_q[2]) cap_patch(pid_q[2], yth_q[2], xth_q, `COL0.u_convolution_2.conv_unit[0], `COL0.u_convolution_2.conv_unit[1], `COL0.u_convolution_2.conv_unit[2], `COL0.u_convolution_2.conv_unit[3], `COL0.u_convolution_2.conv_unit[4], `COL0.u_convolution_2.conv_unit[5], `COL0.u_convolution_2.conv_unit[6]);
    always @(posedge clk) if (evt_q[3]) cap_patch(pid_q[3], yth_q[3], xth_q, `COL0.u_convolution_3.conv_unit[0], `COL0.u_convolution_3.conv_unit[1], `COL0.u_convolution_3.conv_unit[2], `COL0.u_convolution_3.conv_unit[3], `COL0.u_convolution_3.conv_unit[4], `COL0.u_convolution_3.conv_unit[5], `COL0.u_convolution_3.conv_unit[6]);
    always @(posedge clk) if (evt_q[4]) cap_patch(pid_q[4], yth_q[4], xth_q, `COL0.u_convolution_4.conv_unit[0], `COL0.u_convolution_4.conv_unit[1], `COL0.u_convolution_4.conv_unit[2], `COL0.u_convolution_4.conv_unit[3], `COL0.u_convolution_4.conv_unit[4], `COL0.u_convolution_4.conv_unit[5], `COL0.u_convolution_4.conv_unit[6]);
    always @(posedge clk) if (evt_q[5]) cap_patch(pid_q[5], yth_q[5], xth_q, `COL0.u_convolution_5.conv_unit[0], `COL0.u_convolution_5.conv_unit[1], `COL0.u_convolution_5.conv_unit[2], `COL0.u_convolution_5.conv_unit[3], `COL0.u_convolution_5.conv_unit[4], `COL0.u_convolution_5.conv_unit[5], `COL0.u_convolution_5.conv_unit[6]);
    always @(posedge clk) if (evt_q[6]) cap_patch(pid_q[6], yth_q[6], xth_q, `COL0.u_convolution_6.conv_unit[0], `COL0.u_convolution_6.conv_unit[1], `COL0.u_convolution_6.conv_unit[2], `COL0.u_convolution_6.conv_unit[3], `COL0.u_convolution_6.conv_unit[4], `COL0.u_convolution_6.conv_unit[5], `COL0.u_convolution_6.conv_unit[6]);
    always @(posedge clk) if (evt_q[7]) cap_patch(pid_q[7], yth_q[7], xth_q, `COL0.u_convolution_7.conv_unit[0], `COL0.u_convolution_7.conv_unit[1], `COL0.u_convolution_7.conv_unit[2], `COL0.u_convolution_7.conv_unit[3], `COL0.u_convolution_7.conv_unit[4], `COL0.u_convolution_7.conv_unit[5], `COL0.u_convolution_7.conv_unit[6]);

    // S2: patch-wise output of clause g = the value convolution.clause_op takes (fire_q & eval_match), all 200 columns
    genvar g;
    generate for (g = 0; g < NCL; g = g + 1) begin : tap
        always @(posedge clk) begin
            if (evt_q[0] && pid_q[0] >= 0 && pid_q[0] < NP) h_pw[pid_q[0]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_0.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_0.eval_match;
            if (evt_q[1] && pid_q[1] >= 0 && pid_q[1] < NP) h_pw[pid_q[1]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_1.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_1.eval_match;
            if (evt_q[2] && pid_q[2] >= 0 && pid_q[2] < NP) h_pw[pid_q[2]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_2.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_2.eval_match;
            if (evt_q[3] && pid_q[3] >= 0 && pid_q[3] < NP) h_pw[pid_q[3]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_3.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_3.eval_match;
            if (evt_q[4] && pid_q[4] >= 0 && pid_q[4] < NP) h_pw[pid_q[4]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_4.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_4.eval_match;
            if (evt_q[5] && pid_q[5] >= 0 && pid_q[5] < NP) h_pw[pid_q[5]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_5.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_5.eval_match;
            if (evt_q[6] && pid_q[6] >= 0 && pid_q[6] < NP) h_pw[pid_q[6]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_6.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_6.eval_match;
            if (evt_q[7] && pid_q[7] >= 0 && pid_q[7] < NP) h_pw[pid_q[7]][g] = `DP.g_col[g].u_conv_units_column.u_convolution_7.fire_q & `DP.g_col[g].u_conv_units_column.u_convolution_7.eval_match;
        end
    end endgenerate

    // S4: class sums from the serial sweep of class_sum_argmax
    always @(posedge clk) if (`CSA.sum_vld) h_cs[`CSA.sum_cls] = `CSA.sum_q;

    // M1 / M2 read-back taps
    wire [NLIT-1:0] h_ta [0:NCL-1];
    wire [31:0]     h_ww [0:NCL*4-1];
    generate for (g = 0; g < NCL; g = g + 1) begin : rdbk
        assign h_ta[g]       = `DP.g_col[g].u_conv_units_column.clause_pad[NLIT-1:0];
        assign h_ww[g*4 + 0] = `DP.g_col[g].u_conv_units_column.weight_word_reg[0];
        assign h_ww[g*4 + 1] = `DP.g_col[g].u_conv_units_column.weight_word_reg[1];
        assign h_ww[g*4 + 2] = `DP.g_col[g].u_conv_units_column.weight_word_reg[2];
        assign h_ww[g*4 + 3] = `DP.g_col[g].u_conv_units_column.weight_word_reg[3];
    end endgenerate

    // ------------------------------------------------------------------ helpers
    function integer ndiff(input [255:0] a, input [255:0] b, input integer n);   // bits that differ or are X/Z
        integer i;
        begin ndiff = 0; for (i = 0; i < n; i = i + 1) if (a[i] !== b[i]) ndiff = ndiff + 1; end
    endfunction

    function integer first_diff(input [255:0] a, input [255:0] b, input integer n);
        integer i;
        begin first_diff = -1; for (i = n - 1; i >= 0; i = i - 1) if (a[i] !== b[i]) first_diff = i; end
    endfunction

    function [8*8-1:0] lit_name(input integer l);   // short literal name for reports
        integer f;
        begin
            f = (l < NFEAT) ? l : l - NFEAT;
            if (f < NPOS)            lit_name = "Ythermo";
            else if (f < 2 * NPOS)   lit_name = "Xthermo";
            else                     lit_name = "pixel";
        end
    endfunction

    // valid/ready word transfer: data and valid change at the falling edge, ready is sampled at the falling edge
    // (stable), the word is taken at the next rising edge
    task send(input integer which, input [31:0] d);
        begin
            @(negedge clk);
            case (which)
                0: begin model_params = d; params_valid   = 1'b1; end
                1: begin clause_write = d; clause_valid   = 1'b1; end
                2: begin weight_write = d; weight_valid   = 1'b1; end
                default: begin img_data = d; img_data_valid = 1'b1; end
            endcase
            while (!((which == 0 && params_read_rdy) || (which == 1 && clause_read_rdy) ||
                     (which == 2 && weight_read_rdy) || (which == 3 && img_data_read_rdy))) @(negedge clk);
            @(negedge clk);
            params_valid = 1'b0; clause_valid = 1'b0; weight_valid = 1'b0; img_data_valid = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------ main sequence
    integer fd_lit, fd_pw, fd_co, fd_cs, fd_pred, fd_ta, fd_w, fd_rep;
    integer s, i, p, c, k, r, cyc, d, f;
    integer m0, m1y, m1x, m1p, m2, m3, m4, m5, cov_bad;
    integer f0p, f1p, f1l, f2p, f2c, f3c, f4c;
    integer tot_m1, tot_m2, pass_s0, pass_s1, pass_s2, pass_s3, pass_s4, pass_s5, pass_cov, pass_all, hw_ok, sw_ok;
    reg [8:0]  wv;
    reg [31:0] memrow;
    reg [8*12-1:0] first_fail;

    initial begin
        $readmemh({INDIR, "params.hex"},  params_mem);
        $readmemh({INDIR, "clauses.hex"}, clause_mem);
        $readmemh({INDIR, "weights.hex"}, weight_mem);
        $readmemh("/home/23EC01002/BoppuSirCode/TestingIII/tb_inputs/images.hex",  image_mem);
        if (CHECK) begin
            $readmemb({GOLDDIR, "ta_include.txt"},     g_ta);
            $readmemh({GOLDDIR, "weights.txt"},        g_w);
            $readmemb({GOLDDIR, "patch_literals.txt"}, g_lit);
            $readmemb({GOLDDIR, "patchwise.txt"},      g_pw);
            $readmemb({GOLDDIR, "clause_out.txt"},     g_co);
            $readmemh({GOLDDIR, "class_sums.txt"},     g_cs);
            $readmemh({GOLDDIR, "pred.txt"},           g_pred);
            $readmemh({GOLDDIR, "labels.txt"},         g_lab);
        end
        fd_lit  = $fopen({OUTDIR, "hw_patch_literals.txt"}, "w");
        fd_pw   = $fopen({OUTDIR, "hw_patchwise.txt"},      "w");
        fd_co   = $fopen({OUTDIR, "hw_clause_out.txt"},     "w");
        fd_cs   = $fopen({OUTDIR, "hw_class_sums.txt"},     "w");
        fd_pred = $fopen({OUTDIR, "hw_pred.txt"},           "w");
        fd_ta   = $fopen({OUTDIR, "hw_ta_include.txt"},     "w");
        fd_w    = $fopen({OUTDIR, "hw_weights.txt"},        "w");
        fd_rep  = $fopen({OUTDIR, "tb_report.txt"},         "w");
        if (fd_lit == 0 || fd_rep == 0) begin $display("ERROR: cannot write to %s (create the folder)", OUTDIR); $finish; end

        tot_m1 = 0; tot_m2 = 0; pass_s0 = 0; pass_s1 = 0; pass_s2 = 0; pass_s3 = 0; pass_s4 = 0; pass_s5 = 0;
        pass_cov = 0; pass_all = 0; hw_ok = 0; sw_ok = 0;

        // ---------------- reset and model load
        repeat (3) @(posedge clk); i_rst_n = 1'b1; @(posedge clk); init_done = 1'b1;
        send(0, params_mem[0]);
        for (i = 0; i < NCL * 8;   i = i + 1) send(1, clause_mem[i]);
        for (i = 0; i < NCL * WPC; i = i + 1) send(2, weight_mem[i]);
        repeat (4) @(posedge clk);

        // ---------------- M1, M2 (once)
        for (k = 0; k < NCL; k = k + 1) begin
            $fwrite(fd_ta, "%b\n", h_ta[k]);
            if (CHECK) begin
                d = ndiff(h_ta[k], g_ta[k], NLIT); tot_m1 = tot_m1 + d;
                if (d != 0 && tot_m1 == d) $fdisplay(fd_rep, "M1 first mismatch: clause %0d literal %0d", k, first_diff(h_ta[k], g_ta[k], NLIT));
            end
            for (c = 0; c < NCLS; c = c + 1) begin
                wv = h_ww[k*4 + c/3] >> (9 * (c % 3));
                $fwrite(fd_w, "%03X%s", wv, (c == NCLS - 1) ? "\n" : " ");
                if (CHECK && wv !== g_w[k*NCLS + c]) begin
                    if (tot_m2 == 0) $fdisplay(fd_rep, "M2 first mismatch: clause %0d class %0d sw=%0d hw=%0d", k, c, $signed(g_w[k*NCLS + c]), $signed(wv));
                    tot_m2 = tot_m2 + 1;
                end
            end
        end
        $fclose(fd_ta); $fclose(fd_w);

        $fdisplay(fd_rep, "M1 clause include memory (%0d x %0d bits): %s (%0d mismatches)", NCL, NLIT, tot_m1 == 0 ? "PASS" : "FAIL", tot_m1);
        $fdisplay(fd_rep, "M2 clause weights        (%0d x %0d)     : %s (%0d mismatches)", NCL, NCLS, tot_m2 == 0 ? "PASS" : "FAIL", tot_m2);
        $display ("M1 clause include memory (%0d x %0d bits): %s (%0d mismatches)", NCL, NLIT, tot_m1 == 0 ? "PASS" : "FAIL", tot_m1);
        $display ("M2 clause weights        (%0d x %0d)     : %s (%0d mismatches)", NCL, NCLS, tot_m2 == 0 ? "PASS" : "FAIL", tot_m2);
        $display ("sample label sw hw |  S0  S1:Y  S1:X S1:pix   S2   S3   S4   S5  cov | first fail   status");
        $fdisplay(fd_rep, "sample label sw hw |  S0  S1:Y  S1:X S1:pix   S2   S3   S4   S5  cov | first fail   status");

        // ---------------- per sample
        for (s = 0; s < NSAMP; s = s + 1) begin
            for (p = 0; p < NP; p = p + 1) begin h_lit[p] = {NLIT{1'bx}}; h_pw[p] = {NCL{1'bx}}; h_cnt[p] = 0; end
            for (c = 0; c < NCLS; c = c + 1) h_cs[c] = {CSW{1'bx}};
            therm_err = 0;

            for (i = 0; i < H; i = i + 1) send(3, image_mem[s*H + i]);

            // S0: image memory against the input rows
            m0 = 0; f0p = -1;
            for (r = 0; r < H; r = r + 1) begin
                memrow = dut.u_img_memory.mem[r];
                d = ndiff(memrow, image_mem[s*H + r], H);
                if (d != 0 && f0p < 0) f0p = r;
                m0 = m0 + d;
            end

            wait (cfg_done); @(negedge clk); start_compute = 1'b1; @(negedge clk); start_compute = 1'b0;
            cyc = 0;
            while (!result_valid && cyc < MAXCYC) begin @(posedge clk); cyc = cyc + 1; end
            if (!result_valid) begin
                $display("ERROR: sample %0d: no result after %0d cycles", s, MAXCYC);
                $fdisplay(fd_rep, "ERROR: sample %0d: no result after %0d cycles", s, MAXCYC);
                $finish;
            end
            @(posedge clk);
            h_co = `DP.col_clause_op;
            h_pred = result;

            // dump (same format as the golden files)
            for (p = 0; p < NP; p = p + 1) begin $fwrite(fd_lit, "%b\n", h_lit[p]); $fwrite(fd_pw, "%b\n", h_pw[p]); end
            $fwrite(fd_co, "%b\n", h_co);
            for (c = 0; c < NCLS; c = c + 1) $fwrite(fd_cs, "%0h%s", h_cs[c], (c == NCLS - 1) ? "\n" : " ");
            $fwrite(fd_pred, "%0d\n", h_pred);

            // stage comparison
            cov_bad = 0;
            for (p = 0; p < NP; p = p + 1) if (h_cnt[p] != 1) cov_bad = cov_bad + 1;
            cov_bad = cov_bad + therm_err;
            if (cov_bad == 0) pass_cov = pass_cov + 1;

            if (CHECK) begin
                m1y = 0; m1x = 0; m1p = 0; m2 = 0; m3 = 0; m4 = 0; m5 = 0;
                f1p = -1; f1l = -1; f2p = -1; f2c = -1; f3c = -1; f4c = -1;
                for (p = 0; p < NP; p = p + 1) begin
                    for (i = 0; i < NLIT; i = i + 1) if (h_lit[p][i] !== g_lit[s*NP + p][i]) begin
                        f = (i < NFEAT) ? i : i - NFEAT;
                        if (f < NPOS) m1y = m1y + 1; else if (f < 2 * NPOS) m1x = m1x + 1; else m1p = m1p + 1;
                        if (f1p < 0) begin f1p = p; f1l = i; end
                    end
                    d = ndiff(h_pw[p], g_pw[s*NP + p], NCL);
                    if (d != 0 && f2p < 0) begin f2p = p; f2c = first_diff(h_pw[p], g_pw[s*NP + p], NCL); end
                    m2 = m2 + d;
                end
                m3 = ndiff(h_co, g_co[s], NCL);
                if (m3 != 0) f3c = first_diff(h_co, g_co[s], NCL);
                for (c = 0; c < NCLS; c = c + 1) if (h_cs[c] !== g_cs[s*NCLS + c]) begin m4 = m4 + 1; if (f4c < 0) f4c = c; end
                m5 = (h_pred !== g_pred[s]) ? 1 : 0;

                first_fail = (m0 != 0) ? "S0 image" : (m1y + m1x + m1p != 0) ? "S1 patches" : (m2 != 0) ? "S2 patchwise" :
                             (m3 != 0) ? "S3 clause" : (m4 != 0) ? "S4 classsum" : (m5 != 0) ? "S5 pred" :
                             (cov_bad != 0) ? "coverage" : "-";
                if (m0 == 0) pass_s0 = pass_s0 + 1;
                if (m1y + m1x + m1p == 0) pass_s1 = pass_s1 + 1;
                if (m2 == 0) pass_s2 = pass_s2 + 1;
                if (m3 == 0) pass_s3 = pass_s3 + 1;
                if (m4 == 0) pass_s4 = pass_s4 + 1;
                if (m5 == 0) pass_s5 = pass_s5 + 1;
                if (m0 + m1y + m1x + m1p + m2 + m3 + m4 + m5 + cov_bad == 0) pass_all = pass_all + 1;
                if (h_pred == g_lab[s]) hw_ok = hw_ok + 1;
                if (g_pred[s] == g_lab[s]) sw_ok = sw_ok + 1;

                $display ("%6d %5d %2d %2d | %3d %5d %5d %6d %5d %4d %4d %4d %4d | %-12s %s", s, g_lab[s], g_pred[s], h_pred,
                          m0, m1y, m1x, m1p, m2, m3, m4, m5, cov_bad, first_fail, (first_fail == "-") ? "PASS" : "FAIL");
                $fdisplay(fd_rep, "%6d %5d %2d %2d | %3d %5d %5d %6d %5d %4d %4d %4d %4d | %-12s %s", s, g_lab[s], g_pred[s], h_pred,
                          m0, m1y, m1x, m1p, m2, m3, m4, m5, cov_bad, first_fail, (first_fail == "-") ? "PASS" : "FAIL");
                // first mismatch location of every failing stage
                if (f0p >= 0) $fdisplay(fd_rep, "       S0 first mismatch: image row %0d", f0p);
                if (f1p >= 0) $fdisplay(fd_rep, "       S1 first mismatch: patch %0d (y=%0d,x=%0d) literal %0d (%0s) sw=%b hw=%b",
                                        f1p, f1p / NPX, f1p % NPX, f1l, lit_name(f1l), g_lit[s*NP + f1p][f1l], h_lit[f1p][f1l]);
                if (f2p >= 0) $fdisplay(fd_rep, "       S2 first mismatch: patch %0d (y=%0d,x=%0d) clause %0d sw=%b hw=%b",
                                        f2p, f2p / NPX, f2p % NPX, f2c, g_pw[s*NP + f2p][f2c], h_pw[f2p][f2c]);
                if (f3c >= 0) $fdisplay(fd_rep, "       S3 first mismatch: clause %0d sw=%b hw=%b", f3c, g_co[s][f3c], h_co[f3c]);
                if (f4c >= 0) $fdisplay(fd_rep, "       S4 first mismatch: class %0d sw=%0d hw=%0d", f4c,
                                        $signed(g_cs[s*NCLS + f4c]), $signed(h_cs[f4c]));
                if (cov_bad != 0) $fdisplay(fd_rep, "       coverage: %0d patches not evaluated exactly once / out of range", cov_bad);
            end else begin
                $display("%6d   -    - %2d | dumped (CHECK=0), coverage errors %0d", s, h_pred, cov_bad);
            end

            if (clause_overflow_err || weight_overflow_err || img_overflow_err)
                $display("WARNING: stream overflow error flags c/w/i = %b%b%b", clause_overflow_err, weight_overflow_err, img_overflow_err);

            // next image: read the result, then img_rst (accepted in DONE after result_read)
            @(negedge clk); result_read = 1'b1; img_rst = 1'b1;
            @(negedge clk); result_read = 1'b0; img_rst = 1'b0;
        end

        // ---------------- summary
        $fclose(fd_lit); $fclose(fd_pw); $fclose(fd_co); $fclose(fd_cs); $fclose(fd_pred);
        if (CHECK) begin
            $display ("---------------------------------------------------------------------------------------");
            $display ("SUMMARY (%0d samples) | samples passing per stage", NSAMP);
            $display ("  M1 %s  M2 %s  S0 %0d  S1 %0d  S2 %0d  S3 %0d  S4 %0d  S5 %0d  coverage %0d",
                      tot_m1 == 0 ? "PASS" : "FAIL", tot_m2 == 0 ? "PASS" : "FAIL",
                      pass_s0, pass_s1, pass_s2, pass_s3, pass_s4, pass_s5, pass_cov);
            $display ("  end-to-end PASS: %0d / %0d | accuracy sw %0d/%0d, hw %0d/%0d",
                      pass_all, NSAMP, sw_ok, NSAMP, hw_ok, NSAMP);
            if (pass_all == NSAMP && tot_m1 == 0 && tot_m2 == 0) begin
                $display ("  VERDICT: HARDWARE MATCHES SOFTWARE AT ALL STAGES");
                $fdisplay(fd_rep, "VERDICT: HARDWARE MATCHES SOFTWARE AT ALL STAGES");
            end else begin
                $display ("  VERDICT: MISMATCH - see %0stb_report.txt", OUTDIR);
                $fdisplay(fd_rep, "VERDICT: MISMATCH");
            end
            $fdisplay(fd_rep, "SUMMARY: M1 %s M2 %s | S0 %0d S1 %0d S2 %0d S3 %0d S4 %0d S5 %0d coverage %0d of %0d | end-to-end %0d of %0d | acc sw %0d hw %0d",
                      tot_m1 == 0 ? "PASS" : "FAIL", tot_m2 == 0 ? "PASS" : "FAIL",
                      pass_s0, pass_s1, pass_s2, pass_s3, pass_s4, pass_s5, pass_cov, NSAMP, pass_all, NSAMP, sw_ok, hw_ok);
        end
        $fclose(fd_rep);
        $finish;
    end
endmodule
