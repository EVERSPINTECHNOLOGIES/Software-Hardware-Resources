#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "mpfs_hal/mss_hal.h"
#include "drivers/mss/mss_spi/mss_spi.h"
#include "drivers/mss/mss_mmuart/mss_uart.h"

// Standard EMxxLX Opcodes and Addresses
#define CMD_WREN            0x06
#define CMD_WR_VCR          0x81
#define CMD_WR_SR           0x01
#define CMD_WR_NCR          0xB1
#define CMD_BULK_ERASE      0xC7
#define VCR_ADDR_DFIM       0x1E
#define VCR_ADDR_ERASE_CFG  0x08
#define DFIM_UNLOCK_KEY     0x6B
#define CMD_RD_SR           0x05
#define CMD_WRITE           0x02
#define CMD_READ            0x03
#define MRAM_SIZE_BYTES     8388608
#define CPU_FREQ            600000000

/* Global Working Buffers */
static uint8_t spi_unified_tx[4096 + 4];
static uint8_t spi_unified_rx[4096 + 4];
static uint8_t chunk_buffer[4096];
static uint8_t verify_buffer[4096];

/* Prototypes */
void run_id_read_test(void);
void mram_init_sequence(void);
void mram_burst_write(uint32_t addr, uint8_t *data, uint32_t len);
void mram_burst_read(uint32_t addr, uint8_t *dest, uint32_t len);
void run_sequential_test(void);
void run_1kb_burst_test(void);
void run_custom_burst_test(uint32_t selected_len);
void run_read_status_test(void);
void mram_jedec_reset(void);
void mram_wren(void);
void secure_wren(void);
void mram_wait_for_wip(void);
void mram_software_reset(void);
void delay_us(uint32_t us);
uint32_t prompt_user_chunk_size(void);
void print_phase_metrics(const char* test_name, uint64_t w_start, uint64_t w_end, uint64_t r_start, uint64_t r_end, uint64_t v_start, uint64_t v_end, uint32_t errors);

void u54_1(void) {
    char rx_buf[1];

#if (IMAGE_LOADED_BY_BOOTLOADER == 0)
    clear_soft_interrupt();
    set_csr(mie, MIP_MSIP);
    do { __asm("wfi"); } while(0 == (read_csr(mip) & MIP_MSIP));
    clear_soft_interrupt();
#endif

    (void)mss_config_clk_rst(MSS_PERIPH_SPI0, (uint8_t) MPFS_HAL_FIRST_HART, PERIPHERAL_ON);
    (void)mss_config_clk_rst(MSS_PERIPH_MMUART1, (uint8_t) MPFS_HAL_FIRST_HART, PERIPHERAL_ON);
    MSS_UART_init(&g_mss_uart1_lo, MSS_UART_115200_BAUD, MSS_UART_DATA_8_BITS | MSS_UART_NO_PARITY | MSS_UART_ONE_STOP_BIT);

    MSS_SPI_init(&g_mss_spi0_lo);
    MSS_SPI_configure_master_mode(&g_mss_spi0_lo, MSS_SPI_SLAVE_0, MSS_SPI_MODE0, 16u, 8u, 0u);
    // Using 16u for the divider as 8u seems to run into performance issues due to overhead on Microchip driver. Min allowed is 4u
    // Can use higher divider like 32, 64, 128 or 256u to slow down the clock if board SI issues observed

    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\r\n==================================================================\r\n", 68);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\r\n    Everspin EM64LX MRAM Benchmark - Microchip Discovery Kit\r\n", 63);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"==================================================================\r\n", 68);

    run_id_read_test();

    while(1) {
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\r\nSELECT TEST:\r\n", 16);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"1: 8MB Full Burst (4KB Chunks)\r\n", 32);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"2: 8MB Mid-Burst (1KB Chunks)\r\n", 31);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"3: 8MB Dynamic Chunk Burst (Custom Overhead size)\r\n", 52);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"4: Read Device Status Register\r\n", 32);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"5: Force Initialize Device\r\n", 28);
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"6: Force Request for Device ID\r\n", 32);

        while (MSS_UART_get_rx(&g_mss_uart1_lo, (uint8_t*)rx_buf, 1) == 0);

        if (rx_buf[0] == '1') {
            run_sequential_test();
        } else if (rx_buf[0] == '2') {
            run_1kb_burst_test();
        } else if (rx_buf[0] == '3') {
            uint32_t chosen_chunk = prompt_user_chunk_size();
            run_custom_burst_test(chosen_chunk);
        } else if (rx_buf[0] == '4') {
            run_read_status_test();
        } else if (rx_buf[0] == '5') {
            mram_init_sequence();
        } else if (rx_buf[0] == '6') {
            run_id_read_test();
        } else {
            MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"Invalid Selection\r\n", 19);
        }
    }
}

/* --- TELEMETRY UTILITIES --- */

uint32_t prompt_user_chunk_size(void) {
    char input_str[16] = {0};
    char rx_char;
    uint32_t idx = 0;

    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\r\nEnter chunk size in bytes (1 - 1024) [Default=32]: ", 53);

    while(1) {
        while (MSS_UART_get_rx(&g_mss_uart1_lo, (uint8_t*)&rx_char, 1) == 0);
        if (rx_char == '\r' || rx_char == '\n') {
            MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\r\n", 2);
            break;
        }
        if (rx_char == '\b' && idx > 0) {
            idx--;
            MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"\b \b", 3);
            continue;
        }
        if (rx_char >= '0' && rx_char <= '9' && idx < 15) {
            input_str[idx++] = rx_char;
            MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)&rx_char, 1);
        }
    }
    if (idx == 0) return 32;

    uint32_t parsed_val = (uint32_t)atoi(input_str);
    if (parsed_val < 1 || parsed_val > 1024) {
        MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"Out of bounds! Reverting to 32 bytes.\r\n", 39);
        return 32;
    }
    return parsed_val;
}

void print_phase_metrics(const char* test_name, uint64_t w_start, uint64_t w_end, uint64_t r_start, uint64_t r_end, uint64_t v_start, uint64_t v_end, uint32_t errors) {
    char msg[160];
    uint32_t w_us = (uint32_t)((w_end - w_start) / 600);
    uint32_t r_us = (uint32_t)((r_end - r_start) / 600);
    uint32_t v_us = (uint32_t)((v_end - v_start) / 600);
    uint32_t total_us = w_us + r_us + v_us;

    sprintf(msg, "\r\n------------------------------------------------------\r\n PERFORMANCE LOG: %s\r\n------------------------------------------------------\r\n", test_name);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));

    sprintf(msg, "  -> MRAM WRITE TIME   : %u.%03u sec\r\n", w_us / 1000000, (w_us % 1000000) / 1000);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));

    sprintf(msg, "  -> MRAM READ TIME    : %u.%03u sec\r\n", r_us / 1000000, (r_us % 1000000) / 1000);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));

    sprintf(msg, "  -> CPU VERIFY TIME   : %u.%03u sec\r\n", v_us / 1000000, (v_us % 1000000) / 1000);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));

    sprintf(msg, "  -> TOTAL ACCUMULATED : %u.%03u sec\r\n", total_us / 1000000, (total_us % 1000000) / 1000);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));

    sprintf(msg, "  -> DATA ERROR COUNT  : %u\r\n------------------------------------------------------\r\n", errors);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));
}

/* --- DRIVER HARDWARE TRANSFERS --- */

void delay_us(uint32_t us) {
    volatile uint32_t count = us * 150;
    while(count--) { __asm("nop"); }
}

void mram_burst_write(uint32_t addr, uint8_t *data, uint32_t len) {
    mram_wren();
    spi_unified_tx[0] = CMD_WRITE;
    spi_unified_tx[1] = (uint8_t)(addr >> 16);
    spi_unified_tx[2] = (uint8_t)(addr >> 8);
    spi_unified_tx[3] = (uint8_t)addr;
    memcpy(&spi_unified_tx[4], data, len);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, spi_unified_tx, len + 4, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(1);
}

void mram_burst_read(uint32_t addr, uint8_t *dest, uint32_t len) {
    spi_unified_tx[0] = CMD_READ;
    spi_unified_tx[1] = (uint8_t)(addr >> 16);
    spi_unified_tx[2] = (uint8_t)(addr >> 8);
    spi_unified_tx[3] = (uint8_t)addr;
    memset(&spi_unified_tx[4], 0x00, len);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, spi_unified_tx, len + 4, spi_unified_rx, len + 4);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    memcpy(dest, &spi_unified_rx[4], len);
    delay_us(1);
}

/* --- BENCHMARK ROUTINES --- */

void run_sequential_test(void) {
    uint32_t errors = 0;
    memset(chunk_buffer, 0xA5, 4096);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"Starting 8MB Full Burst (4KB Chunks)...", 39);

    uint64_t w_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=4096) {
        mram_burst_write(i, chunk_buffer, 4096);
    }
    uint64_t w_end = read_csr(mcycle);

    uint64_t r_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=4096) {
        mram_burst_read(i, verify_buffer, 4096);
    }
    uint64_t r_end = read_csr(mcycle);

    uint64_t v_start = read_csr(mcycle);
    uint32_t *v_ptr = (uint32_t*)verify_buffer;
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=4096) {
        for(int j=0; j<1024; j++) {
            if(v_ptr[j] != 0xA5A5A5A5) {
                uint8_t *b_ptr = (uint8_t*)&v_ptr[j];
                for(int b=0; b<4; b++) { if(b_ptr[b] != 0xA5) errors++; }
            }
        }
    }
    uint64_t v_end = read_csr(mcycle);

    print_phase_metrics("4KB Burst Mode", w_start, w_end, r_start, r_end, v_start, v_end, errors);
}

void run_1kb_burst_test(void) {
    uint32_t errors = 0;
    memset(chunk_buffer, 0x55, 1024);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)"Starting 8MB Mid-Burst (1KB Chunks)...", 38);

    uint64_t w_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=1024) {
        mram_burst_write(i, chunk_buffer, 1024);
    }
    uint64_t w_end = read_csr(mcycle);

    uint64_t r_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=1024) {
        mram_burst_read(i, verify_buffer, 1024);
    }
    uint64_t r_end = read_csr(mcycle);

    uint64_t v_start = read_csr(mcycle);
    uint32_t *v_ptr = (uint32_t*)verify_buffer;
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=1024) {
        for(int j=0; j<256; j++) {
            if(v_ptr[j] != 0x55555555) {
                uint8_t *b_ptr = (uint8_t*)&v_ptr[j];
                for(int b=0; b<4; b++) { if(b_ptr[b] != 0x55) errors++; }
            }
        }
    }
    uint64_t v_end = read_csr(mcycle);

    print_phase_metrics("1KB Burst Mode", w_start, w_end, r_start, r_end, v_start, v_end, errors);
}

void run_custom_burst_test(uint32_t selected_len) {
    uint32_t errors = 0;
    char log[64];
    memset(chunk_buffer, 0xEE, selected_len);
    sprintf(log, "Starting 8MB Array Sweep using %u-Byte Chunks...", selected_len);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)log, strlen(log));

    uint64_t w_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=selected_len) {
        mram_burst_write(i, chunk_buffer, selected_len);
    }
    uint64_t w_end = read_csr(mcycle);

    uint64_t r_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=selected_len) {
        mram_burst_read(i, verify_buffer, selected_len);
    }
    uint64_t r_end = read_csr(mcycle);

    uint64_t v_start = read_csr(mcycle);
    for(uint32_t i=0; i<MRAM_SIZE_BYTES; i+=selected_len) {
        for(uint32_t j=0; j<selected_len; j++) {
            if(verify_buffer[j] != 0xEE) errors++;
        }
    }
    uint64_t v_end = read_csr(mcycle);

    sprintf(log, "Dynamic (%u-Byte Chunks)", selected_len);
    print_phase_metrics(log, w_start, w_end, r_start, r_end, v_start, v_end, errors);
}

/* --- HARDWARE UTILITIES --- */

void run_id_read_test(void) {
    uint8_t tx_id_9f[4] = {0x9F, 0x00, 0x00, 0x00};
    uint8_t rx_id_9f[4] = {0};
    uint8_t tx_id_9e[4] = {0x9E, 0x00, 0x00, 0x00};
    uint8_t rx_id_9e[4] = {0};
    uint8_t tx_status[2] = {CMD_RD_SR, 0x00};
    uint8_t status_rx_pre[2] = {0};
    uint8_t status_rx_post[2] = {0};
    char msg[140];

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_id_9f, 4, rx_id_9f, 4);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(10);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_id_9e, 4, rx_id_9e, 4);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(10);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_status, 2, status_rx_pre, 2);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(10);

    secure_wren();
    delay_us(5);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_status, 2, status_rx_post, 2);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);

    sprintf(msg, "\r\nID (0x9F): %02X %02X %02X | ID (0x9E): %02X %02X %02X\r\nSR Before: 0x%02X | SR After WREN: 0x%02X\r\n",
            rx_id_9f[1], rx_id_9f[2], rx_id_9f[3], rx_id_9e[1], rx_id_9e[2], rx_id_9e[3], status_rx_pre[1], status_rx_post[1]);
    MSS_UART_polled_tx(&g_mss_uart1_lo, (uint8_t*)msg, strlen(msg));
}

void mram_init_sequence(void) {
    uint8_t cmd;
    uint8_t tx_status[2] = {CMD_RD_SR, 0x00};
    uint8_t rx_status[2] = {0};
    uint8_t payload[17];

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_status, 2, rx_status, 2);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    mram_jedec_reset();
    secure_wren();

    payload[0] = CMD_WR_VCR;
    payload[1] = 0x00; payload[2] = 0x00; payload[3] = 0x00;
    payload[4] = 0xFF; payload[5] = 0x04; payload[6] = 0xFF;
    payload[7] = 0xFF; payload[8] = 0xFF; payload[9] = 0xFF;
    payload[10] = 0xFF; payload[11] = 0xFF; payload[12] = 0xFF;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 13, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    payload[0] = CMD_WR_VCR;
    payload[1] = 0x00; payload[2] = 0x00; payload[3] = 0x0F; payload[4] = 0x00;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 5, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    payload[0] = CMD_WR_VCR;
    payload[1] = 0x00; payload[2] = 0x00; payload[3] = 0x10; payload[4] = 0x07;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 5, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    payload[0] = CMD_WR_VCR;
    payload[1] = 0x00; payload[2] = 0x00; payload[3] = 0x1E; payload[4] = DFIM_UNLOCK_KEY;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 5, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    uint8_t sr_vals[2] = {0xFF, 0x00};
    for (int i = 0; i < 2; i++) {
        for (int p = 0; p < 2; p++) {
            payload[0] = CMD_WR_SR; payload[1] = sr_vals[p];
            MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
            MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 2, NULL, 0);
            MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
            delay_us(2);
        }
    }

    for (int z = 0; z < 2; z++) {
        payload[0] = CMD_WR_NCR; memset(&payload[1], 0x00, 16);
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 17, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(2);

        payload[0] = CMD_WR_NCR; memset(&payload[1], 0x00, 3); memset(&payload[4], 0xFF, 13);
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 17, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(2);
    }

    uint8_t cmd_vcr[5] = {CMD_WR_VCR, 0x00, 0x00, VCR_ADDR_ERASE_CFG, 0xF9};
    uint8_t otp_payload[261];

    for (int x = 0; x < 2; x++) {
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, cmd_vcr, 5, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(1);

        otp_payload[0] = 0x42; memset(&otp_payload[1], 0x00, 3); memset(&otp_payload[4], 0xFF, 257);
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, otp_payload, 261, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(2);

        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, cmd_vcr, 5, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(1);

        otp_payload[0] = 0x42; memset(&otp_payload[1], 0x00, 3); memset(&otp_payload[4], 0x00, 257);
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, otp_payload, 261, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(2);
    }

    uint8_t config_val;
    for (int i = 0; i < 4; i++) {
        config_val = ((i % 2) == 0) ? 0x7F : 0xFF;
        payload[0] = CMD_WR_VCR; payload[1] = 0x00; payload[2] = 0x00; payload[3] = VCR_ADDR_ERASE_CFG; payload[4] = config_val;
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, payload, 5, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(10);

        cmd = CMD_BULK_ERASE;
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, &cmd, 1, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        mram_wait_for_wip();
    }

    secure_wren();
    delay_us(5);

    uint8_t exit_cmd[5] = {0x81, 0x00, 0x00, 0x1E, 0x00};
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, exit_cmd, 5, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5000);

    mram_software_reset(); delay_us(5000);
    mram_jedec_reset(); delay_us(5000);
}

void run_read_status_test(void) {
    uint8_t tx_buf[2] = {0x70, 0x00};
    uint8_t rx_buf[2] = {0};
    uint8_t cmd_clr_fsr = 0x50;

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_buf, 2, rx_buf, 2);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, &cmd_clr_fsr, 1, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);
}

void mram_jedec_reset(void) {
    uint8_t high_byte = 0xFF; uint8_t low_byte  = 0x00;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, &low_byte, 1, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(1);

    for(int i=0; i<3; i++) {
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0); delay_us(1);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0); delay_us(1);
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        uint8_t b = (i % 2 == 0) ? high_byte : low_byte;
        MSS_SPI_transfer_block(&g_mss_spi0_lo, &b, 1, NULL, 0);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        delay_us(1);
    }
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0); delay_us(1);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(10);
}

void mram_wren(void) {
    uint8_t cmd = CMD_WREN;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, &cmd, 1, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(1);
}

void mram_wait_for_wip(void) {
    uint8_t tx_status[2] = {CMD_RD_SR, 0x00};
    uint8_t rx_status[2] = {0};
    uint32_t timeout = 0;

    do {
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_status, 2, rx_status, 2);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        if ((rx_status[1] & 0x01) == 0) break;
        delay_us(1000); timeout++;
        if (timeout > 500) break;
    } while (rx_status[1] & 0x01);
}

void secure_wren(void) {
    uint8_t tx_status[2] = {0x05, 0x00};
    uint8_t rx_status[2] = {0};

    for(int i=0; i<10; i++) {
        mram_wren();
        MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        MSS_SPI_transfer_block(&g_mss_spi0_lo, tx_status, 2, rx_status, 2);
        MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
        if(rx_status[1] & 0x02) return;
        delay_us(5);
    }
}

void mram_software_reset(void) {
    uint8_t cmd_reset_enable = 0x66; uint8_t cmd_reset = 0x99;
    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, &cmd_reset_enable, 1, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(5);

    MSS_SPI_set_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    MSS_SPI_transfer_block(&g_mss_spi0_lo, &cmd_reset, 1, NULL, 0);
    MSS_SPI_clear_slave_select(&g_mss_spi0_lo, MSS_SPI_SLAVE_0);
    delay_us(1000);
}
