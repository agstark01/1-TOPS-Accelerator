`timescale 1ns / 1ps

// =============================================================================
// MCU-Style AHB-Lite Loader & Inference Testbench for ahb_wrapper_rconvcotm
// =============================================================================
module tb_ahb_rconvcotm_loader;

    // -------------------------------------------------------------------------
    // Accelerator & Dataset Parameters
    // -------------------------------------------------------------------------
    parameter CONFIG_DATA_WIDTH = 32;
    parameter IMG_HEIGHT        = 28;
    parameter IMG_WIDTH         = 28;
    parameter MAX_CLASSN        = 10;
    parameter MAX_CLAUSEN       = 140;
    parameter CLAUSE_WIDTH      = 256;
    parameter CLASSES_PER_WORD  = 3;
    parameter WORDS_PER_CLAUSE  = CLAUSE_WIDTH / CONFIG_DATA_WIDTH; // 8 words/clause
    parameter WEIGHT_WORDS_MAX  = (MAX_CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD; // 4 words/clause

    parameter NUM_TEST_IMGS     = 15;
    parameter IMG_FILE_ROWS     = 28;  // per image in images.hex (set to 28 if tightly packed)
    parameter WATCHDOG_CYCLES   = 200000;

    // -------------------------------------------------------------------------
    // AHB-Lite Memory Map (Matches ahb_wrapper_rconvcotm)
    // -------------------------------------------------------------------------
    localparam [15:0] ADDR_DATA    = 16'h0000; // 0x00-0x7F (W)
    localparam [15:0] ADDR_CONTROL = 16'h0080; // 0x80      (W)
    localparam [15:0] ADDR_STATUS  = 16'h0080; // 0x80      (R)
    localparam [15:0] ADDR_RESULT  = 16'h0084; // 0x84      (R)
    localparam [15:0] ADDR_ID      = 16'h0088; // 0x88      (R)

    localparam [1:0]  HTRANS_IDLE   = 2'b00;
    localparam [1:0]  HTRANS_NONSEQ = 2'b10;

    // -------------------------------------------------------------------------
    // AHB-Lite Bus & Interrupt Signals
    // -------------------------------------------------------------------------
    reg         ahb_hclk;
    reg         ahb_hresetn;
    reg         ahb_hsel;
    reg  [15:0] ahb_haddr16;
    reg  [1:0]  ahb_htrans;
    reg         ahb_hwrite;
    reg  [31:0] ahb_hwdata;
    wire        ahb_hreadyout;
    wire [31:0] ahb_hrdata;
    wire        ahb_hresp;

    wire        irq_result;
    wire        irq_error;
    wire        irq_merged;

    // Single-slave system: connect hready directly to hreadyout
    wire        ahb_hready = ahb_hreadyout;

    // -------------------------------------------------------------------------
    // Testbench Stimulus & Ground-Truth Buffers
    // -------------------------------------------------------------------------
    reg [31:0] param_word_mem;
    reg [31:0] clause_mem  [0:MAX_CLAUSEN * WORDS_PER_CLAUSE - 1];
    reg [31:0] weight_mem  [0:MAX_CLAUSEN * WEIGHT_WORDS_MAX - 1];
    reg [31:0] image_mem_r [0:NUM_TEST_IMGS * IMG_FILE_ROWS - 1];
    reg [31:0] image_mem   [0:IMG_HEIGHT - 1];
    reg [3:0]  label_mem   [0:NUM_TEST_IMGS - 1];

    integer err_count     = 0;
    integer correct_count = 0;
    integer cycle_counter = 0;

    // -------------------------------------------------------------------------
    // Clock Generation (100 MHz) & Cycle Counter
    // -------------------------------------------------------------------------
    initial ahb_hclk = 1'b0;
    always #5 ahb_hclk = ~ahb_hclk;

    always @(posedge ahb_hclk or negedge ahb_hresetn) begin
        if (!ahb_hresetn)
            cycle_counter <= 0;
        else
            cycle_counter <= cycle_counter + 1;
    end

    // Monitor unexpected error interrupt
    always @(posedge ahb_hclk) begin
        if (ahb_hresetn && irq_error) begin
            $display("[%0t] [ERROR IRQ] Wrapper asserted irq_error (transfer dropped or stall timeout)!", $time);
            err_count = err_count + 1;
        end
    end

    // -------------------------------------------------------------------------
    // DUT Instantiation: AHB-Lite Wrapper around rconvcotm
    // -------------------------------------------------------------------------
    ahb_wrapper_rconvcotm #(
        .MAX_CLAUSEN (MAX_CLAUSEN),
        .MAX_CLASSN  (MAX_CLASSN),
        .STALL_LIMIT (8)
    ) dut (
        .ahb_hclk      (ahb_hclk),
        .ahb_hresetn   (ahb_hresetn),
        .ahb_hsel      (ahb_hsel),
        .ahb_haddr16   (ahb_haddr16),
        .ahb_htrans    (ahb_htrans),
        .ahb_hwrite    (ahb_hwrite),
        .ahb_hwdata    (ahb_hwdata),
        .ahb_hready    (ahb_hready),
        .ahb_hreadyout (ahb_hreadyout),
        .ahb_hrdata    (ahb_hrdata),
        .ahb_hresp     (ahb_hresp),
        .irq_result    (irq_result),
        .irq_error     (irq_error),
        .irq_merged    (irq_merged)
    );

    // =========================================================================
    // MCU Bus Functional Model (BFM): Single 32-bit AHB-Lite Write (posedge)
    // Mimics CPU store instruction: *(volatile uint32_t *)addr = data;
    // =========================================================================
    task automatic mcu_ahb_write(input [15:0] addr, input [31:0] data);
        begin
            // 1. Address Phase: launch after posedge once bus is ready
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            ahb_hsel    <= 1'b1;
            ahb_htrans  <= HTRANS_NONSEQ;
            ahb_haddr16 <= addr;
            ahb_hwrite  <= 1'b1;

            // 2. Data Phase: slave samples address on this posedge (hready == 1);
            //    master returns bus to IDLE and drives hwdata for the entire data cycle
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            ahb_hsel    <= 1'b0;
            ahb_htrans  <= HTRANS_IDLE;
            ahb_hwrite  <= 1'b0;
            ahb_hwdata  <= data;

            // 3. Transfer Completion: wait for posedge where slave completes data phase
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            if (ahb_hresp !== 1'b0) begin
                $display("[%0t] [ERROR] AHB HRESP error during write to 0x%04h", $time, addr);
                err_count = err_count + 1;
            end
        end
    endtask

    // =========================================================================
    // MCU Bus Functional Model (BFM): Single 32-bit AHB-Lite Read (posedge)
    // Mimics CPU load instruction: val = *(volatile uint32_t *)addr;
    // =========================================================================
    task automatic mcu_ahb_read(input [15:0] addr, output [31:0] rdata);
        begin
            // 1. Address Phase: launch after posedge once bus is ready
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            ahb_hsel    <= 1'b1;
            ahb_htrans  <= HTRANS_NONSEQ;
            ahb_haddr16 <= addr;
            ahb_hwrite  <= 1'b0;

            // 2. Data Phase: slave samples address on this posedge (hready == 1);
            //    master returns bus to IDLE
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            ahb_hsel    <= 1'b0;
            ahb_htrans  <= HTRANS_IDLE;

            // 3. Transfer Completion: sample hrdata and hresp on posedge when hready == 1
            @(posedge ahb_hclk);
            while (!ahb_hready) @(posedge ahb_hclk);
            rdata = ahb_hrdata;
            if (ahb_hresp !== 1'b0) begin
                $display("[%0t] [ERROR] AHB HRESP error during read from 0x%04h", $time, addr);
                err_count = err_count + 1;
            end
        end
    endtask

    // =========================================================================
    // TASK: Preload Hex/Binary Stimulus & Label Files into TB Memory
    // =========================================================================
    task automatic task_read_files();
        begin
            $display("[%0t] Preloading stimulus and label files...", $time);
            $readmemh("clauses.hex", clause_mem);
            $readmemh("weights.hex", weight_mem);
            $readmemh("images.hex",  image_mem_r);
            $readmemh("labels.hex",  label_mem);

            if ($isunknown(clause_mem[0])) begin
                $display("[FATAL] clauses.hex failed to load!");
                $finish;
            end
            if ($isunknown(weight_mem[0])) begin
                $display("[FATAL] weights.hex failed to load!");
                $finish;
            end
            if ($isunknown(image_mem_r[0])) begin
                $display("[FATAL] images.hex failed to load!");
                $finish;
            end
            if ($isunknown(label_mem[0])) begin
                $display("[FATAL] labels.hex failed to load!");
                $finish;
            end

            // {height[5:0]=28, width[5:0]=28, classes[3:0]=10, clauses[9:0]=140, stride[2:0]=1, patch[2:0]=5}
            param_word_mem = 32'b011100_011100_1010_0010001100_001_101;
        end
    endtask

    // =========================================================================
    // TASK: System Reset & MCU Peripheral Initialization
    // =========================================================================
    task automatic task_mcu_boot_and_init();
        reg [31:0] id_val;
        begin
            $display("[%0t] === MCU Boot & Peripheral Initialization ===", $time);
            ahb_hresetn = 1'b0;
            ahb_hsel    = 1'b0;
            ahb_htrans  = HTRANS_IDLE;
            ahb_haddr16 = 16'd0;
            ahb_hwrite  = 1'b0;
            ahb_hwdata  = 32'd0;

            repeat (5) @(posedge ahb_hclk);
            ahb_hresetn <= 1'b1;
            repeat (2) @(posedge ahb_hclk);

            // 1. Probe Peripheral ID Register (0x88)
            mcu_ahb_read(ADDR_ID, id_val);
            if (id_val !== 32'h52436F6E) begin
                $display("  [ERROR] Unexpected Peripheral ID: 0x%08h (expected 0x52436F6E)", id_val);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Peripheral ID verified: 0x%08h (\"RCon\")", id_val);
            end

            // 2. Software reset pulse via CONTROL[0], then enable result & error IRQs (CONTROL[3:2])
            mcu_ahb_write(ADDR_CONTROL, 32'h0000_000D); // sw_rst=1, irq_result_en=1, irq_error_en=1
            repeat (2) @(posedge ahb_hclk);
            mcu_ahb_write(ADDR_CONTROL, 32'h0000_000C); // sw_rst=0 (releases accelerator from IDLE)
            $display("  [PASS] Accelerator released from reset and interrupts enabled.");
        end
    endtask

    // =========================================================================
    // TASK: MCU Loads Model (Params -> Clauses -> Weights) via DATA (0x00-0x7F)
    // =========================================================================
    task automatic task_mcu_load_model(input integer num_clauses, input integer num_classes);
        integer total_clause_words, total_weight_words, w;
        reg [31:0] status_val;
        begin
            total_clause_words = num_clauses * WORDS_PER_CLAUSE;
            total_weight_words = num_clauses * ((num_classes + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD);

            $display("[%0t] === MCU Writing Model Configuration to AHB DATA ===", $time);

            // 1. Write Parameter Word
            mcu_ahb_write(ADDR_DATA, param_word_mem);

            // 2. Write Clause Words (incrementing address inside 0x00-0x7F like memcpy/DMA)
            $display("[%0t] Writing %0d clause words...", $time, total_clause_words);
            for (w = 0; w < total_clause_words; w = w + 1) begin
                mcu_ahb_write(ADDR_DATA + ((w[4:0]) << 2), clause_mem[w]);
            end

            // 3. Write Packed Weight Words
            $display("[%0t] Writing %0d weight words...", $time, total_weight_words);
            for (w = 0; w < total_weight_words; w = w + 1) begin
                mcu_ahb_write(ADDR_DATA + ((w[4:0]) << 2), weight_mem[w]);
            end

            repeat (3) @(posedge ahb_hclk);

            // 4. Poll STATUS (0x80) to confirm params_done[2], clause_done[3], weight_done[4]
            mcu_ahb_read(ADDR_STATUS, status_val);
            if (status_val[4:1] !== 4'b1110) begin
                $display("  [ERROR] Model load status check failed! STATUS = 0x%08h", status_val);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Model loaded (STATUS = 0x%08h: params/clauses/weights ready).", status_val);
            end
        end
    endtask

    // =========================================================================
    // TASK: MCU Streams One Image, Waits for IRQ, and Verifies Prediction
    // =========================================================================
    task automatic task_mcu_infer_image(input integer img_num, input [3:0] expected_label);
        integer r, start_cycle, compute_cycles, wait_cyc;
        reg [31:0] status_val, result_val;
        begin
            $display("\n[%0t] === MCU Sending Image %0d (%0d rows) ===", $time, img_num, IMG_HEIGHT);

            for (r = 0; r < IMG_HEIGHT; r = r + 1) begin
                mcu_ahb_write(ADDR_DATA + ((r[4:0]) << 2), image_mem[r]);
            end

            // Wrapper auto-triggers start_compute when final row completes img_cfg_done
            start_cycle = cycle_counter;
            $display("[%0t] Image written. MCU waiting for irq_result interrupt...", $time);

            // Wait for hardware interrupt line (mimics CPU WFI / ISR entry)
            wait_cyc = 0;
            while (!irq_result && wait_cyc < WATCHDOG_CYCLES) begin
                @(posedge ahb_hclk);
                wait_cyc = wait_cyc + 1;
            end

            if (!irq_result) begin
                $display("  [FATAL] Watchdog timeout waiting for irq_result on Image %0d!", img_num);
                err_count = err_count + 1;
                $finish;
            end

            compute_cycles = cycle_counter - start_cycle;

            // --- Simulated MCU Interrupt Service Routine (ISR) ---
            mcu_ahb_read(ADDR_STATUS, status_val);
            if (!status_val[0] || status_val[1]) begin
                $display("  [ERROR] ISR read unexpected STATUS = 0x%08h", status_val);
                err_count = err_count + 1;
            end

            // Reading RESULT (0x84) fetches class ID, clears irq_result, and resets image memory
            mcu_ahb_read(ADDR_RESULT, result_val);

            @(posedge ahb_hclk);
            if (irq_result !== 1'b0) begin
                $display("  [ERROR] irq_result failed to clear after ISR read of RESULT!");
                err_count = err_count + 1;
            end

            $display("========================================================");
            $display("  [ISR] IMAGE %0d CLASSIFICATION COMPLETE", img_num);
            $display("  Predicted Class ID : %0d", result_val[3:0]);
            $display("  Expected Class ID  : %0d", expected_label);
            if (result_val[3:0] === expected_label) begin
                $display("  Verification       : [MATCH]");
                correct_count = correct_count + 1;
            end else begin
                $display("  Verification       : [MISMATCH]");
                err_count = err_count + 1;
            end
            $display("  Inference Latency  : %0d cycles (%0.2f us @ 100MHz)",
                     compute_cycles, compute_cycles * 0.010);
            $display("========================================================\n");
        end
    endtask

    // =========================================================================
    // Main MCU Execution Flow
    // =========================================================================
    initial begin
        $dumpfile("tb_ahb_rconvcotm_loader.vcd");
        $dumpvars(0, tb_ahb_rconvcotm_loader);

        // 1. Load hex/binary vectors and ground-truth labels
        task_read_files();

        // 2. Boot & initialize AHB peripheral
        task_mcu_boot_and_init();

        // 3. Write model weights, clauses, and params once
        task_mcu_load_model(MAX_CLAUSEN, MAX_CLASSN);

        // 4. Stream images sequentially and verify predictions against labels.hex
        for (integer img = 0; img < NUM_TEST_IMGS; img = img + 1) begin
            for (integer r = 0; r < IMG_HEIGHT; r = r + 1) begin
                image_mem[r] = image_mem_r[img * IMG_FILE_ROWS + r];
            end
            task_mcu_infer_image(img + 1, label_mem[img]);
        end

        // 5. Final Summary
        $display("========================================================");
        $display("  Classification Accuracy : %0d / %0d (%0.1f%%)",
                 correct_count, NUM_TEST_IMGS, (correct_count * 100.0) / NUM_TEST_IMGS);
        if (err_count == 0)
            $display("  SIMULATION RESULT       : PASSED (0 protocol/label errors)");
        else
            $display("  SIMULATION RESULT       : FAILED (%0d total errors)", err_count);
        $display("========================================================\n");

        $finish;
    end

endmodule
