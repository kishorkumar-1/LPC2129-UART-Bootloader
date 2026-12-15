#include <LPC21xx.h>
#include <stdint.h>

/* Protocol constants */
#define START_BYTE      0xAA
#define RESP_ACK        0x79
#define RESP_NACK       0x1F

/* Command IDs */
#define CMD_GET_VERSION 0x01
#define CMD_GET_CHIP_ID 0x02
#define CMD_FLASH_ERASE 0x03
#define CMD_MEM_WRITE   0x04
#define CMD_JUMP_APP    0x05

/* Bootloader version: v1.0 */
#define BL_VER_MAJOR    0x01
#define BL_VER_MINOR    0x00

/* CPU clock in kHz (Keil default Startup.s: 12 MHz x 5 PLL = 60 MHz) */
#define CCLK_KHZ        60000UL

/* Memory map & Boot Button (P0.14 active-low) */
#define APP_START_ADDR  0x00002000UL
#define SRAM_VEC_ADDR   0x40000000UL
#define BOOT_BTN_PIN    (1UL << 14)

/* LPC2129 ROM IAP entry point (Thumb mode) */
#define IAP_LOCATION    0x7FFFFFF1
typedef void (*IAP_Fn)(unsigned int[], unsigned int[]);
typedef void (*AppEntry_Fn)(void);

static uint8_t rx_buf[256];

/* Word-aligned 256-byte RAM buffer required by IAP Command 51 */
__align(4) static uint8_t flash_page_buf[256];
static uint32_t page_base_addr = 0;
static uint8_t  first_half_ready = 0;

/* ---------- UART0 Polling Driver ---------- */

void uart0_init(void) {
    /* Select TXD0 (P0.0) and RXD0 (P0.1) */
    PINSEL0 = (PINSEL0 & ~0x0000000F) | 0x00000005;

    U0LCR = 0x83;  /* 8-bit, 1 stop, no parity, DLAB = 1 */
    U0DLL = 97;    /* 9600 baud @ 15 MHz PCLK */
    U0DLM = 0;
    U0LCR = 0x03;  /* DLAB = 0 */
    U0FCR = 0x07;  /* Enable and reset TX/RX FIFOs */
}

void uart0_tx(uint8_t byte) {
    while (!(U0LSR & (1 << 5)));  /* Wait until THR is empty */
    U0THR = byte;
}

uint8_t uart0_rx(void) {
    while (!(U0LSR & (1 << 0)));  /* Wait until RDR is ready */
    return (uint8_t)U0RBR;
}

/* ---------- IAP Flash & Chip ID Routines ---------- */

uint32_t iap_read_chip_id(void) {
    IAP_Fn iap_entry = (IAP_Fn)IAP_LOCATION;
    unsigned int command[5] = {0};
    unsigned int result[4]  = {0};

    command[0] = 54;  /* IAP Read Part ID */
    iap_entry(command, result);

    if (result[0] == 0) {
        return (uint32_t)result[1];
    }
    return 0xFFFFFFFF;
}

static int get_sector_from_addr(uint32_t addr) {
    if (addr < 0x00010000UL) {
        return (int)(addr / 0x2000UL);
    } else if (addr < 0x00020000UL) {
        return 8;
    } else if (addr < 0x00030000UL) {
        return 9;
    } else if (addr < 0x0003E000UL) {
        return 10 + (int)((addr - 0x00030000UL) / 0x2000UL);
    }
    return -1;
}

static uint32_t iap_prepare_sector(uint32_t start_sec, uint32_t end_sec) {
    IAP_Fn iap_entry = (IAP_Fn)IAP_LOCATION;
    unsigned int command[5] = {0};
    unsigned int result[4]  = {0};

    command[0] = 50;
    command[1] = start_sec;
    command[2] = end_sec;

    __disable_irq();
    iap_entry(command, result);
    __enable_irq();

    return (uint32_t)result[0];
}

static uint32_t iap_erase_sectors(uint32_t start_sec, uint32_t end_sec) {
    IAP_Fn iap_entry = (IAP_Fn)IAP_LOCATION;
    unsigned int command[5] = {0};
    unsigned int result[4]  = {0};

    /* Safety lock: NEVER erase Sector 0 (Bootloader) */
    if (start_sec < 1 || end_sec > 16 || start_sec > end_sec) {
        return 1;
    }

    if (iap_prepare_sector(start_sec, end_sec) != 0) {
        return 1;
    }

    command[0] = 52;
    command[1] = start_sec;
    command[2] = end_sec;
    command[3] = CCLK_KHZ;

    __disable_irq();
    iap_entry(command, result);
    __enable_irq();

    return (uint32_t)result[0];
}

static uint32_t iap_write_256(uint32_t flash_addr, uint8_t *ram_buf) {
    IAP_Fn iap_entry = (IAP_Fn)IAP_LOCATION;
    unsigned int command[5] = {0};
    unsigned int result[4]  = {0};
    int sector = get_sector_from_addr(flash_addr);

    /* Safety lock: block Sector 0, out-of-range, or unaligned writes */
    if (sector < 1 || (flash_addr & 0xFFUL) != 0) {
        return 1;
    }

    if (iap_prepare_sector((uint32_t)sector, (uint32_t)sector) != 0) {
        return 1;
    }

    command[0] = 51;
    command[1] = flash_addr;
    command[2] = (unsigned int)ram_buf;
    command[3] = 256;
    command[4] = CCLK_KHZ;

    __disable_irq();
    iap_entry(command, result);
    __enable_irq();

    return (uint32_t)result[0];
}

/* ---------- Vector Table Remap & Application Jump ---------- */

static uint8_t is_valid_app_present(void) {
    uint32_t first_word = *(volatile uint32_t *)APP_START_ADDR;
    return (first_word != 0xFFFFFFFFUL) ? 1 : 0;
}

static void jump_to_application(void) {
    volatile uint32_t *src = (volatile uint32_t *)APP_START_ADDR;
    volatile uint32_t *dst = (volatile uint32_t *)SRAM_VEC_ADDR;
    AppEntry_Fn app_start  = (AppEntry_Fn)APP_START_ADDR;
    uint32_t i;

    while (!(U0LSR & (1 << 6)));  /* Wait for last UART byte */

    __disable_irq();
    VICIntEnClr = 0xFFFFFFFFUL;
    U0IER = 0;

    PINSEL0 &= ~0x0000000FUL;     /* Reset UART0 pins to GPIO */

    for (i = 0; i < 16; i++) {    /* Copy 64-byte Vector Table to SRAM */
        dst[i] = src[i];
    }

    MEMMAP = 0x02;                /* User RAM Mode */
    app_start();                  /* Jump to 0x00002000 */

    while (1);
}

/* ---------- Command Dispatcher ---------- */

void handle_command(uint8_t cmd, uint8_t len) {
    uint32_t chip_id;

    switch (cmd) {
        case CMD_GET_VERSION:
            uart0_tx(RESP_ACK);
            uart0_tx(BL_VER_MAJOR);
            uart0_tx(BL_VER_MINOR);
            break;

        case CMD_GET_CHIP_ID:
            chip_id = iap_read_chip_id();
            uart0_tx(RESP_ACK);
            uart0_tx((uint8_t)((chip_id >> 24) & 0xFF));
            uart0_tx((uint8_t)((chip_id >> 16) & 0xFF));
            uart0_tx((uint8_t)((chip_id >> 8)  & 0xFF));
            uart0_tx((uint8_t)(chip_id & 0xFF));
            break;

        case CMD_FLASH_ERASE:
            if (len != 2) {
                uart0_tx(RESP_NACK);
                break;
            }
            if (iap_erase_sectors(rx_buf[0], rx_buf[1]) == 0) {
                uart0_tx(RESP_ACK);
            } else {
                uart0_tx(RESP_NACK);
            }
            break;

        case CMD_MEM_WRITE: {
            uint32_t addr;
            uint16_t i;

            if (len != 132) {
                uart0_tx(RESP_NACK);
                break;
            }

            addr = ((uint32_t)rx_buf[0] << 24) |
                   ((uint32_t)rx_buf[1] << 16) |
                   ((uint32_t)rx_buf[2] << 8)  |
                   ((uint32_t)rx_buf[3]);

            if (addr < APP_START_ADDR || addr >= 0x0003E000UL) {
                uart0_tx(RESP_NACK);
                break;
            }

            if ((addr & 0xFFUL) == 0x00UL) {
                for (i = 0; i < 128; i++) {
                    flash_page_buf[i] = rx_buf[4 + i];
                }
                page_base_addr = addr;
                first_half_ready = 1;
                uart0_tx(RESP_ACK);
            } else if ((addr & 0xFFUL) == 0x80UL && first_half_ready &&
                       addr == (page_base_addr + 128UL)) {
                for (i = 0; i < 128; i++) {
                    flash_page_buf[128 + i] = rx_buf[4 + i];
                }
                first_half_ready = 0;

                if (iap_write_256(page_base_addr, flash_page_buf) == 0) {
                    uart0_tx(RESP_ACK);
                } else {
                    uart0_tx(RESP_NACK);
                }
            } else {
                first_half_ready = 0;
                uart0_tx(RESP_NACK);
            }
            break;
        }

        case CMD_JUMP_APP:
            if (!is_valid_app_present()) {
                uart0_tx(RESP_NACK);
                break;
            }
            uart0_tx(RESP_ACK);
            jump_to_application();
            break;

        default:
            uart0_tx(RESP_NACK);
            break;
    }
}

/* ---------- Main Bootloader Loop ---------- */

int main(void) {
    uint8_t cmd, len, rx_csum, calc_csum;
    uint16_t i;

    IODIR0 &= ~BOOT_BTN_PIN;

    if ((IOPIN0 & BOOT_BTN_PIN) && is_valid_app_present()) {
        jump_to_application();
    }

    uart0_init();

    while (1) {
        if (uart0_rx() != START_BYTE) {
            continue;
        }

        cmd = uart0_rx();
        len = uart0_rx();
        calc_csum = cmd ^ len;

        for (i = 0; i < len; i++) {
            rx_buf[i] = uart0_rx();
            calc_csum ^= rx_buf[i];
        }

        rx_csum = uart0_rx();
        if (rx_csum != calc_csum) {
            uart0_tx(RESP_NACK);
            continue;
        }

        handle_command(cmd, len);
    }
}

