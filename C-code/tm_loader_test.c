/* ===========================================================================
 * Bare-metal C replica of tb_ahb_rconvcotm_loader.v
 * Same register accesses, same order, same checks, same messages.
 * ======================================================================== */
#include "tm_hal.h"
#include "tm_model_data.h"   /* PARAM_WORD, clause_mem[], weight_mem[] */
#include "tm_test_data.h"    /* image_mem_r[], label_mem[]             */

/* ---- Accelerator & dataset parameters ----------------------------------- */
#define CONFIG_DATA_WIDTH  32
#define IMG_HEIGHT         28
#define MAX_CLASSN         10
#define MAX_CLAUSEN        140
#define CLAUSE_WIDTH       256
#define CLASSES_PER_WORD   3
#define WORDS_PER_CLAUSE   (CLAUSE_WIDTH / CONFIG_DATA_WIDTH)
#define WATCHDOG_CYCLES    200000UL   /* here: poll iterations */

/* ---- AHB-Lite memory map ------------------------------------------------ */
#define ADDR_DATA     0x00UL   /* 0x00-0x7F (W) */
#define ADDR_CONTROL  0x80UL   /* (W) */
#define ADDR_STATUS   0x80UL   /* (R) */
#define ADDR_RESULT   0x84UL   /* (R) */
#define ADDR_ID       0x88UL   /* (R) */

/* DATA address wraps every 32 words: ADDR_DATA + (w[4:0] << 2) */
#define DATA_ADDR(w)  (ADDR_DATA + (((uint32_t)(w) & 0x1FUL) << 2))

static unsigned int err_count     = 0;
static unsigned int correct_count = 0;
static uint32_t     image_mem[IMG_HEIGHT];

#if USE_IRQ
static volatile uint32_t irq_flag = 0;

/* irq_result is level-held until RESULT is read, so mask it here and
 * let the main flow service the peripheral. */
void TM_IRQ_HANDLER(void)
{
    NVIC_DisableIRQ(TM_IRQn);
    irq_flag = 1;
}
#endif

/* Equivalent of the irq_result wire */
static int result_ready(void)
{
#if USE_IRQ
    return irq_flag != 0;
#else
    return (mcu_ahb_read(ADDR_STATUS) & 0x1UL) != 0;
#endif
}

/* ===========================================================================
 * System reset & peripheral initialization
 * ======================================================================== */
static void task_mcu_boot_and_init(void)
{
    uint32_t id_val;

    printf("=== MCU Boot & Peripheral Initialization ===\n");

    /* ahb_hresetn is driven by the SoC reset, nothing to do here */

    /* 1. Probe Peripheral ID register (0x88) */
    id_val = mcu_ahb_read(ADDR_ID);
    if (id_val != 0x52436F6EUL) {
        printf("  [ERROR] Unexpected Peripheral ID: 0x%08X (expected 0x52436F6E)\n",
               (unsigned int)id_val);
        err_count++;
    } else {
        printf("  [PASS] Peripheral ID verified: 0x%08X (\"RCon\")\n", (unsigned int)id_val);
    }

    /* 2. Software reset pulse via CONTROL[0], IRQ enables on CONTROL[3:2] */
    mcu_ahb_write(ADDR_CONTROL, 0x0000000DUL);   /* sw_rst=1 */
    bus_sync();
    mcu_ahb_write(ADDR_CONTROL, 0x0000000CUL);   /* sw_rst=0 */
    bus_sync();

#if USE_IRQ
    NVIC_ClearPendingIRQ(TM_IRQn);
    NVIC_EnableIRQ(TM_IRQn);
    __enable_irq();
#endif
    printf("  [PASS] Accelerator released from reset and interrupts enabled.\n");
}

/* ===========================================================================
 * Load model (Params -> Clauses -> Weights) via DATA (0x00-0x7F)
 * ======================================================================== */
static void task_mcu_load_model(uint32_t num_clauses, uint32_t num_classes)
{
    uint32_t total_clause_words, total_weight_words, w, status_val;

    total_clause_words = num_clauses * WORDS_PER_CLAUSE;
    total_weight_words = num_clauses *
                         ((num_classes + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD);

    printf("=== MCU Writing Model Configuration to AHB DATA ===\n");

    /* 1. Parameter word */
    mcu_ahb_write(ADDR_DATA, PARAM_WORD);

    /* 2. Clause words */
    printf("Writing %u clause words...\n", (unsigned int)total_clause_words);
    for (w = 0; w < total_clause_words; w++) {
        mcu_ahb_write(DATA_ADDR(w), clause_mem[w]);
    }

    /* 3. Packed weight words */
    printf("Writing %u weight words...\n", (unsigned int)total_weight_words);
    for (w = 0; w < total_weight_words; w++) {
        mcu_ahb_write(DATA_ADDR(w), weight_mem[w]);
    }
    bus_sync();

    /* 4. STATUS: params_done[2], clause_done[3], weight_done[4], error[1]=0 */
    status_val = mcu_ahb_read(ADDR_STATUS);
    if (((status_val >> 1) & 0xFUL) != 0xEUL) {
        printf("  [ERROR] Model load status check failed! STATUS = 0x%08X\n",
               (unsigned int)status_val);
        err_count++;
    } else {
        printf("  [PASS] Model loaded (STATUS = 0x%08X: params/clauses/weights ready).\n",
               (unsigned int)status_val);
    }
}

/* ===========================================================================
 * Stream one image, wait for the result, verify the prediction
 * ======================================================================== */
static void task_mcu_infer_image(uint32_t img_num, uint8_t expected_label)
{
    uint32_t r, start_cycle, compute_cycles, wait_cyc;
    uint32_t status_val, result_val;

    printf("\n=== MCU Sending Image %u (%u rows) ===\n",
           (unsigned int)img_num, (unsigned int)IMG_HEIGHT);

#if USE_IRQ
    irq_flag = 0;
#endif

    for (r = 0; r < IMG_HEIGHT; r++) {
        mcu_ahb_write(DATA_ADDR(r), image_mem[r]);
    }
    bus_sync();

    /* Wrapper auto-triggers start_compute on the final row.
     * No printf until the result arrives, so latency is not inflated. */
    start_cycle = cycle_now();

    wait_cyc = 0;
    while (!result_ready() && wait_cyc < WATCHDOG_CYCLES) {
        wait_cyc++;
    }
    compute_cycles = cycles_since(start_cycle);

    if (!result_ready()) {
        printf("  [FATAL] Watchdog timeout waiting for result on Image %u! STATUS = 0x%08X\n",
               (unsigned int)img_num, (unsigned int)mcu_ahb_read(ADDR_STATUS));
        err_count++;
        platform_exit();
        while (1) { }
    }

    /* ---- Interrupt service sequence ---- */
    status_val = mcu_ahb_read(ADDR_STATUS);
    if (!(status_val & 0x1UL) || (status_val & 0x2UL)) {   /* also covers irq_error */
        printf("  [ERROR] ISR read unexpected STATUS = 0x%08X\n", (unsigned int)status_val);
        err_count++;
    }

    /* Reading RESULT returns class ID, clears irq_result, resets image memory */
    result_val = mcu_ahb_read(ADDR_RESULT);
    bus_sync();

    /* Check the result flag has cleared */
#if USE_IRQ
    NVIC_ClearPendingIRQ(TM_IRQn);   /* re-pends at once if the line is still high */
    if (NVIC_GetPendingIRQ(TM_IRQn)) {
#else
    if (mcu_ahb_read(ADDR_STATUS) & 0x1UL) {
#endif
        printf("  [ERROR] irq_result failed to clear after ISR read of RESULT!\n");
        err_count++;
    }
#if USE_IRQ
    NVIC_EnableIRQ(TM_IRQn);
#endif

    printf("========================================================\n");
    printf("  [ISR] IMAGE %u CLASSIFICATION COMPLETE\n", (unsigned int)img_num);
    printf("  Predicted Class ID : %u\n", (unsigned int)(result_val & 0xFUL));
    printf("  Expected Class ID  : %u\n", (unsigned int)expected_label);
    if ((result_val & 0xFUL) == expected_label) {
        printf("  Verification       : [MATCH]\n");
        correct_count++;
    } else {
        printf("  Verification       : [MISMATCH]\n");
        err_count++;
    }
    /* us @ 100 MHz, integer maths so float printf is not needed */
    printf("  Inference Latency  : %u cycles (%u.%02u us @ 100MHz)\n",
           (unsigned int)compute_cycles,
           (unsigned int)(compute_cycles / 100), (unsigned int)(compute_cycles % 100));
    printf("========================================================\n\n");
}

/* ===========================================================================
 * Main flow
 * ======================================================================== */
int main(void)
{
    uint32_t img, r, acc_x10;

    platform_init();
    cycle_counter_init();

    /* 1. Stimulus files are compiled in from the headers */

    /* 2. Boot & initialize the peripheral */
    task_mcu_boot_and_init();

    /* 3. Write params, clauses and weights once */
    task_mcu_load_model(MAX_CLAUSEN, MAX_CLASSN);

    /* 4. Stream images and verify predictions */
    for (img = 0; img < NUM_TEST_IMGS; img++) {
        for (r = 0; r < IMG_HEIGHT; r++) {
            image_mem[r] = image_mem_r[img * IMG_FILE_ROWS + r];
        }
        task_mcu_infer_image(img + 1, label_mem[img]);
    }

    /* 5. Final summary */
    acc_x10 = (correct_count * 1000U) / NUM_TEST_IMGS;
    printf("========================================================\n");
    printf("  Classification Accuracy : %u / %u (%u.%u%%)\n",
           correct_count, (unsigned int)NUM_TEST_IMGS,
           (unsigned int)(acc_x10 / 10), (unsigned int)(acc_x10 % 10));
    if (err_count == 0)
        printf("  SIMULATION RESULT       : PASSED (0 protocol/label errors)\n");
    else
        printf("  SIMULATION RESULT       : FAILED (%u total errors)\n", err_count);
    printf("========================================================\n\n");

    platform_exit();
    return (int)err_count;
}
