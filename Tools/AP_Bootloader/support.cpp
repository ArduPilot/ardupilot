/*
  bootloader support functions
 */

#include <AP_HAL/AP_HAL.h>
#include "ch.h"
#include "hal.h"
#include "hwdef.h"
#include <AP_HAL_ChibiOS/hwdef/common/usbcfg.h>
#include <AP_HAL_ChibiOS/hwdef/common/flash.h>
#include <AP_HAL_ChibiOS/hwdef/common/stm32_util.h>
#include <AP_Math/AP_Math.h>
#include "support.h"
#include "mcu_f1.h"
#include "mcu_f3.h"
#include "mcu_f4.h"
#include "mcu_f7.h"
#include "mcu_h7.h"
#include "mcu_g4.h"
#include "mcu_l4.h"

// optional uprintf() code for debug
// #define BOOTLOADER_DEBUG SD1

#ifndef AP_BOOTLOADER_ALWAYS_ERASE
#define AP_BOOTLOADER_ALWAYS_ERASE 0
#endif

#if defined(BOOTLOADER_DEV_LIST)
static BaseChannel *uarts[] = { BOOTLOADER_DEV_LIST };
#if HAL_USE_SERIAL == TRUE
static SerialConfig sercfg;
#endif
#if defined(BOOTLOADER_SIO_LIST)
// the UARTs in uarts[] that the SIO driver runs, and their pins
static const struct {
    SIODriver *sio;
    ioline_t tx_line;
    ioline_t rx_line;
    uint8_t tx_funcsel;
    uint8_t rx_funcsel;
} sio_uarts[] = { BOOTLOADER_SIO_LIST };
// the driver keeps a pointer to this
static SIOConfig siocfg;
#endif
static int8_t locked_uart = -1;
static uint8_t last_uart;

#ifndef BOOTLOADER_BAUDRATE
#define BOOTLOADER_BAUDRATE 115200
#endif

static bool cin_data(uint8_t *data, uint8_t len, unsigned timeout_ms)
{
    for (uint8_t i=0; i<ARRAY_SIZE(uarts); i++) {
        if (locked_uart == -1 || locked_uart == i) {
            if (chnReadTimeout(uarts[i], data, len, chTimeMS2I(timeout_ms)) == len) {
                last_uart = i;
                return true;
            }
        }
    }
    chThdSleepMicroseconds(500);
    return false;
}

int16_t cin(unsigned timeout_ms)
{
    uint8_t b = 0;
    if (cin_data(&b, 1, timeout_ms)) {
        return b;
    }
    return -1;
}

int cin_word(uint32_t *wp, unsigned timeout_ms)
{
    if (cin_data((uint8_t *)wp, 4, timeout_ms)) {
        return 0;
    }
    return -1;
}


#if defined(RP2350) && HAL_USE_SERIAL_USB == TRUE
/*
 * Polling TX drain for USB CDC in the RP2350 bootloader.
 * After chnWriteTimeout fills the obqueue, the data still needs a USB TX to be started.
 */
static void bl_usb_tx_poll_drain(void)
{
    SerialUSBDriver *sdu = &SDU1;
    for (uint8_t i = 0; i < 80; i++) {
        osalSysLock();
        if ((usbGetDriverStateI(sdu->config->usbp) != USB_ACTIVE) ||
            (sdu->state != SDU_READY)) {
            osalSysUnlock();
            return;
        }
        if (!usbGetTransmitStatusI(sdu->config->usbp, sdu->config->bulk_in)) {
            size_t n;
            uint8_t *buf = obqGetFullBufferI(&sdu->obqueue, &n);
            if (buf == nullptr) {
                if (obqTryFlushI(&sdu->obqueue)) {
                    buf = obqGetFullBufferI(&sdu->obqueue, &n);
                }
            }
            if (buf != nullptr) {
                usbStartTransmitI(sdu->config->usbp, sdu->config->bulk_in, buf, n);
                osalSysUnlock();
                chThdSleepMicroseconds(125);
                continue;
            }
            osalSysUnlock();
            return;
        }
        osalSysUnlock();
        chThdSleepMicroseconds(125);
    }
}
#endif // HAL_USE_SERIAL_USB

void cout(const uint8_t *data, uint32_t len)
{
    chnWriteTimeout(uarts[last_uart], data, len, chTimeMS2I(100));
#if defined(RP2350) && HAL_USE_SERIAL_USB == TRUE
    /* Poll-drain after every write so partial buffers don't wait for SOF */
    if (uarts[last_uart] == (BaseChannel *)&SDU1) {
        bl_usb_tx_poll_drain();
    }
#endif  // defined(RP2350) && HAL_USE_SERIAL_USB == TRUE
}
#endif // BOOTLOADER_DEV_LIST

// page at which the main firmware starts
static uint32_t flash_base_page;
// number of pages for the main firmware
static uint16_t num_pages;
// flash address of the main firmware
// RP2350 XIP flash is mapped at 0x10000000; STM32/others use 0x08000000
#if defined(RP2350)
static const uint8_t *flash_base = (const uint8_t *)(0x10000000 + (FLASH_BOOTLOADER_LOAD_KB + APP_START_OFFSET_KB)*1024U);
#else
static const uint8_t *flash_base = (const uint8_t *)(0x08000000 + (FLASH_BOOTLOADER_LOAD_KB + APP_START_OFFSET_KB)*1024U);
#endif  // defined(RP2350)

/*
  initialise flash_base_page and num_pages
 */
void flash_init(void)
{
    uint32_t reserved = 0;
    num_pages = stm32_flash_getnumpages();
    /*
      advance flash_base_page to account for (FLASH_BOOTLOADER_LOAD_KB + APP_START_OFFSET_KB)
     */
    while (reserved < (FLASH_BOOTLOADER_LOAD_KB + APP_START_OFFSET_KB) * 1024U &&
           flash_base_page < num_pages) {
        reserved += stm32_flash_getpagesize(flash_base_page);
        flash_base_page++;
    }
    /*
      reduce num_pages to account for FLASH_RESERVE_END_KB
     */
    reserved = 0;
    while (reserved < FLASH_RESERVE_END_KB * 1024U) {
        reserved += stm32_flash_getpagesize(num_pages-1);
        num_pages--;
    }

    // subtract pages before the firmware to obtain its page count
    num_pages -= flash_base_page;
}

void flash_set_keep_unlocked(bool set)
{
    stm32_flash_keep_unlocked(set);
}

/*
  read a word at offset relative to flash base
 */

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"

uint32_t flash_func_read_word(uint32_t offset)
{
    return *(const uint32_t *)(flash_base + offset);
}
#pragma GCC diagnostic pop

bool flash_func_write_word(uint32_t offset, uint32_t v)
{
    return stm32_flash_write(uint32_t(flash_base+offset), &v, sizeof(v));
}

bool flash_func_write_words(uint32_t offset, uint32_t *v, uint8_t n)
{
    return stm32_flash_write(uint32_t(flash_base+offset), v, n*sizeof(*v));
}

uint32_t flash_func_sector_size(uint32_t sector)
{
    if (sector >= num_pages) {
        return 0;
    }
    return stm32_flash_getpagesize(flash_base_page+sector);
}

bool flash_func_is_erased(uint32_t sector)
{
    return stm32_flash_ispageerased(flash_base_page+sector);
}

bool flash_func_erase_sector(uint32_t sector, bool force_erase)
{
#if AP_BOOTLOADER_ALWAYS_ERASE
    return stm32_flash_erasepage(flash_base_page+sector);
#else
    if (force_erase || !stm32_flash_ispageerased(flash_base_page+sector)) {
        return stm32_flash_erasepage(flash_base_page+sector);
    }
    return true;
#endif
}

#if defined(RP2350)
/*
 * Erase the app area using 64KB block erases.
 * FLASH_RESERVE_START_KB is always a 64KB multiple on RP2350 boards, so
 * flash_base_page is always 64KB-aligned -- no partial sector erases needed.
 *
 * Limitation: a block is skipped when its first and last 4KB pages read
 * erased, as checking every page is the long XIP scan that stalls USB.
 * The last page catches the RP2350-E10 UF2 workaround page, which lands at
 * the top of flash. Other stale data in the middle of such a block survives
 * where the new image does not write it, and GET_CRC, which covers the
 * received bytes after an upload, will not show it. With force set, as for
 * uploader.py --force-erase, every block is erased.
 */
bool flash_func_erase_apparea_fast(bool force)
{
    const uint32_t PAGE_SIZE = stm32_flash_getpagesize(flash_base_page);
    const uint32_t BLOCK_SIZE = 64U * 1024U;
    const uint32_t PAGES_PER_BLOCK = BLOCK_SIZE / PAGE_SIZE;
    // num_pages counts from flash_base_page
    const uint32_t end_page = flash_base_page + num_pages;

    for (uint32_t i = flash_base_page; i + PAGES_PER_BLOCK <= end_page; i += PAGES_PER_BLOCK) {
        if (!force && stm32_flash_ispageerased(i) && stm32_flash_ispageerased(i + PAGES_PER_BLOCK - 1)) {
            continue;
        }
        flash_offset_t offset = (flash_offset_t)i * PAGE_SIZE;
        flash_error_t err = efl_lld_start_erase_block(&EFLD1,
                                                      RP_FLASH_CMD_BLOCK_ERASE_64K,
                                                      BLOCK_SIZE,
                                                      offset / BLOCK_SIZE);
        if (err != FLASH_NO_ERROR) {
            return false;
        }
    }

    return true;
}
#endif // defined(RP2350)

// read one-time programmable memory
uint32_t flash_func_read_otp(uint32_t idx)
{
#ifndef OTP_SIZE
    return 0;
#else
    if (idx & 3) {
        return 0;
    }

    if (idx > OTP_SIZE) {
        return 0;
    }

    return *(uint32_t *)(idx + OTP_BASE);
#endif
}

// read chip serial number
uint32_t flash_func_read_sn(uint32_t idx)
{
#if defined(RP2350)
    // RP2350 has no UDID at a simple fixed address; return 0 to avoid
    // reading from invalid XIP space which would stall the XIP controller.
    (void)idx;
    return 0;
#else
    return *(uint32_t *)(UDID_START + idx);
#endif  // defined(RP2350)
}

/*
  we use a write buffer for flashing, both for efficiency and to
  ensure that we only ever do 32 byte aligned writes on STM32H7. If
  you attempt to do writes on a H7 of less than 32 bytes or not
  aligned then the flash can end up in a CRC error state, which can
  generate a hardware fault (a double ECC error) on flash read, even
  after a power cycle
 */
static struct {
    uint32_t buffer[8];
    uint32_t address;
    uint8_t n;
} fbuf;

/*
  flush the write buffer
 */
bool flash_write_flush(void)
{
    if (fbuf.n == 0) {
        return true;
    }
    fbuf.n = 0;
    return flash_func_write_words(fbuf.address, fbuf.buffer, ARRAY_SIZE(fbuf.buffer));
}

/*
  write to flash with buffering to 32 bytes alignment
 */
bool flash_write_buffer(uint32_t address, const uint32_t *v, uint8_t nwords)
{
    if (fbuf.n > 0 && address != fbuf.address + fbuf.n*4) {
        if (!flash_write_flush()) {
            return false;
        }
    }
    while (nwords > 0) {
        if (fbuf.n == 0) {
            fbuf.address = address;
            memset(fbuf.buffer, 0xff, sizeof(fbuf.buffer));
        }
        uint8_t n = MIN(ARRAY_SIZE(fbuf.buffer)-fbuf.n, nwords);
        memcpy(&fbuf.buffer[fbuf.n], v, n*4);
        address += n*4;
        v += n;
        nwords -= n;
        fbuf.n += n;
        if (fbuf.n == ARRAY_SIZE(fbuf.buffer)) {
            if (!flash_write_flush()) {
                return false;
            }
        }
    }
    return true;
}

uint32_t get_mcu_id(void)
{
#if defined(RP2350)
    return 0;
#else
    return *(uint32_t *)DBGMCU_BASE;
#endif  // defined(RP2350)
}

#define REVID_MASK	0xFFFF0000
#define DEVID_MASK	0xFFF

uint32_t get_mcu_desc(uint32_t max, uint8_t *revstr)
{
#if defined(RP2350)
    // uploader.py expects "family,revision", and an empty reply stalls pyserial's read(0)
    static const char desc[] = "RP2350,B0";
    uint32_t len = sizeof(desc) - 1;  /* exclude NUL */
    if (len > max) {
        len = max;
    }
    memcpy(revstr, desc, len);
    return len;
#else
    uint32_t idcode = (*(uint32_t *)DBGMCU_BASE);
    int32_t mcuid = idcode & DEVID_MASK;
    uint16_t revid = ((idcode & REVID_MASK) >> 16);

    uint8_t *endp = &revstr[max - 1];
    uint8_t *strp = revstr;

    for (const auto &desc : mcu_descriptions) {
        if (mcuid == desc.mcuid) {
            // copy the string in:
            const char *tmp = desc.desc;
            while (strp < endp && *tmp) {
                *strp++ = *tmp++;
            }
            break;
        }
    }

    // comma-separated:
    if (strp < endp) {
        *strp++ = ',';
    }

    for (const auto &rev : silicon_revs) {
        if (rev.revid == revid) {
            if (strp < endp) {
                *strp++ = rev.rev;
            }
        }
    }

    return  strp - revstr;
#endif  // defined(RP2350)
}

void led_on(unsigned led)
{
#ifdef HAL_GPIO_PIN_LED_BOOTLOADER
    if (led == LED_BOOTLOADER) {
        palWriteLine(HAL_GPIO_PIN_LED_BOOTLOADER, HAL_LED_ON);
    }
#endif
#ifdef HAL_GPIO_PIN_LED_ACTIVITY
    if (led == LED_ACTIVITY) {
        palWriteLine(HAL_GPIO_PIN_LED_ACTIVITY, HAL_LED_ON);
    }
#endif
}

void led_off(unsigned led)
{
#ifdef HAL_GPIO_PIN_LED_BOOTLOADER
    if (led == LED_BOOTLOADER) {
        palWriteLine(HAL_GPIO_PIN_LED_BOOTLOADER, !HAL_LED_ON);
    }
#endif
#ifdef HAL_GPIO_PIN_LED_ACTIVITY
    if (led == LED_ACTIVITY) {
        palWriteLine(HAL_GPIO_PIN_LED_ACTIVITY, !HAL_LED_ON);
    }
#endif
}

void led_toggle(unsigned led)
{
#ifdef HAL_GPIO_PIN_LED_BOOTLOADER
    if (led == LED_BOOTLOADER) {
        palToggleLine(HAL_GPIO_PIN_LED_BOOTLOADER);
    }
#endif
#ifdef HAL_GPIO_PIN_LED_ACTIVITY
    if (led == LED_ACTIVITY) {
        palToggleLine(HAL_GPIO_PIN_LED_ACTIVITY);
    }
#endif
}

extern "C" {
    int vsnprintf(char *str, size_t size, const char *fmt, va_list ap);
}

// printf to USB for debugging
void uprintf(const char *fmt, ...)
{
#ifdef BOOTLOADER_DEBUG
    va_list ap;
    static bool initialised;
    static SerialConfig debug_sercfg;
    char umsg[200];
    if (!initialised) {
        initialised = true;
        debug_sercfg.speed = 57600;
        sdStart(&BOOTLOADER_DEBUG, &debug_sercfg);
    }
    va_start(ap, fmt);
    uint32_t n = vsnprintf(umsg, sizeof(umsg), fmt, ap);
    va_end(ap);
    if (n > sizeof(umsg)) {
        n = sizeof(umsg);
    }
    chnWriteTimeout(&BOOTLOADER_DEBUG, (const uint8_t *)umsg, n, chTimeMS2I(100));
#endif
}

void thread_sleep_ms(uint32_t ms)
{
    while (ms > 0) {
        // don't sleep more than 65 at a time, to cope with 16 bit
        // timer
        const uint32_t dt = ms > 65? 65: ms;
        chThdSleepMilliseconds(dt);
        ms -= dt;
    }
}

void thread_sleep_us(uint32_t us)
{
    while (us > 0) {
        // don't sleep more than 65 at a time, to cope with 16 bit
        // timer
        const uint32_t dt = us > 6500? 6500: us;
        chThdSleepMicroseconds(dt);
        us -= dt;
    }
}

// generate a pulse sequence forever, for debugging
void led_pulses(uint8_t npulses)
{
    led_off(LED_BOOTLOADER);
    while (true) {
        for (uint8_t i=0; i<npulses; i++) {
            led_on(LED_BOOTLOADER);
            thread_sleep_ms(200);
            led_off(LED_BOOTLOADER);
            thread_sleep_ms(200);
        }
        thread_sleep_ms(2000);
    }
}

//simple variant of std c function to reduce used flash space
void *memcpy(void *dest, const void *src, size_t n)
{
    uint8_t *tdest = (uint8_t *)dest;
    uint8_t *tsrc = (uint8_t *)src;
    for (int i=0; i<n; i++) {
        tdest[i] = tsrc[i];
    }
    return dest;
}

//simple variant of std c function to reduce used flash space
int strncmp(const char *s1, const char *s2, size_t n)
{
    while ((*s1 != 0) && (*s1 == *s2) && n--) {
        s1++;
        s2++;
    }
    if (n == 0) {
        return 0;
    }
    return (*s1 - *s2);
}

//simple variant of std c function to reduce used flash space
int strcmp(const char *s1, const char *s2)
{
    while ((*s1 != 0) && (*s1 == *s2)) {
        s1++;
        s2++;
    }
    return (*s1 - *s2);
}

//simple variant of std c function to reduce used flash space
size_t strlen(const char *s1)
{
    size_t ret = 0;
    while (*s1++) ret++;
    return ret;
}

//simple variant of std c function to reduce used flash space
void *memset(void *s, int c, size_t n)
{
    uint8_t *b = (uint8_t *)s;
    while (n--) {
        *b++ = c;
    }
    return s;
}

#if defined(BOOTLOADER_DEV_LIST)
void lock_bl_port(void)
{
    locked_uart = last_uart;
}

#if defined(BOOTLOADER_SIO_LIST)
// start, or restart at a new baud rate, a UART run by the SIO driver
static void start_sio(SIODriver *sio, uint32_t baudrate)
{
    siocfg.baud = baudrate;
    siocfg.UARTLCR_H = UART_UARTLCR_H_WLEN_8BITS | UART_UARTLCR_H_FEN;
    siocfg.UARTIFLS = UART_UARTIFLS_RXIFLSEL_1_2F | UART_UARTIFLS_TXIFLSEL_1_2E;
    sioStart(sio, &siocfg);
}
#endif

/*
  initialise serial ports
 */
void init_uarts(void)
{
#if HAL_USE_SERIAL_USB == TRUE
    sduObjectInit(&SDU1);
    sduStart(&SDU1, &serusbcfg1);
#if HAL_HAVE_DUAL_USB_CDC
    sduObjectInit(&SDU2);
    sduStart(&SDU2, &serusbcfg2);
#endif

    usbDisconnectBus(serusbcfg1.usbp);
    thread_sleep_ms(1000);
    usbStart(serusbcfg1.usbp, &usbcfg);
    usbConnectBus(serusbcfg1.usbp);
#endif

#if HAL_USE_SERIAL == TRUE
    sercfg.speed = BOOTLOADER_BAUDRATE;

    for (const auto &uart : uarts) {
#if HAL_USE_SERIAL_USB == TRUE
        if (uart == (BaseChannel *)&SDU1
#if HAL_HAVE_DUAL_USB_CDC
         || uart == (BaseChannel *)&SDU2
#endif
         ) {
            continue;
        }
#endif
        sdStart((SerialDriver *)uart, &sercfg);
    }
#endif

#if defined(BOOTLOADER_SIO_LIST)
    for (const auto &u : sio_uarts) {
        palSetLineMode(u.tx_line, PAL_MODE_ALTERNATE(u.tx_funcsel));
        palSetLineMode(u.rx_line, PAL_MODE_ALTERNATE(u.rx_funcsel));
        // an unconnected RX must idle high, or it reads as an endless break
        palLineSetPushPull(u.rx_line, PAL_PUSHPULL_PULLUP);
        start_sio(u.sio, BOOTLOADER_BAUDRATE);
    }
#endif
}


#if defined(BOOTLOADER_FORWARD_OTG2_SERIAL)
/* forward serial to OTG2
Used for devices containing multiple devices in one
*/
static SerialConfig forward_sercfg;
static uint32_t otg2_serial_deadline_ms;
bool update_otg2_serial_forward()
{
    // get baudrate set on SDU2 and set it on BOOTLOADER_FORWARD_OTG2_SERIAL if changed
    if (forward_sercfg.speed != BOOTLOADER_FORWARD_OTG2_SERIAL_BAUDRATE) {
        forward_sercfg.speed = BOOTLOADER_FORWARD_OTG2_SERIAL_BAUDRATE;
#if defined(BOOTLOADER_FORWARD_OTG2_SERIAL_SWAP) && BOOTLOADER_FORWARD_OTG2_SERIAL_SWAP
        forward_sercfg.cr2 = USART_CR2_SWAP;
#endif
        sdStart(&BOOTLOADER_FORWARD_OTG2_SERIAL, &forward_sercfg);
    }
    // check how many bytes are available to read from BOOTLOADER_FORWARD_OTG2_SERIAL
    uint8_t data[SERIAL_BUFFERS_SIZE]; // read upto SERIAL_BUFFERS_SIZE at a time
    int n = chnReadTimeout(&SDU2, data, SERIAL_BUFFERS_SIZE, TIME_IMMEDIATE);
    if (n > 0) {
        // do a blocking write to BOOTLOADER_FORWARD_OTG2_SERIAL
        chnWriteTimeout(&BOOTLOADER_FORWARD_OTG2_SERIAL, data, n, TIME_IMMEDIATE);
        otg2_serial_deadline_ms = AP_HAL::millis() + 1000;
    }

    n = chnReadTimeout(&BOOTLOADER_FORWARD_OTG2_SERIAL, data, SERIAL_BUFFERS_SIZE, TIME_IMMEDIATE);
    if (n > 0) {
        // do a blocking write to SDU2
        chnWriteTimeout(&SDU2, data, n, TIME_IMMEDIATE);
    }

    return (AP_HAL::millis() < otg2_serial_deadline_ms);
}
#endif

/*
  set baudrate on the current port
 */
void port_setbaud(uint32_t baudrate)
{
#if HAL_USE_SERIAL_USB == TRUE
    if (uarts[last_uart] == (BaseChannel *)&SDU1
#if HAL_HAVE_DUAL_USB_CDC
     || uarts[last_uart] == (BaseChannel *)&SDU2
#endif
     ) {
        // can't set baudrate on USB
        return;
    }
#endif
#if HAL_USE_SERIAL == TRUE
    memset(&sercfg, 0, sizeof(sercfg));
    sercfg.speed = baudrate;
    sdStart((SerialDriver *)uarts[last_uart], &sercfg);
#endif
#if defined(BOOTLOADER_SIO_LIST)
    for (const auto &u : sio_uarts) {
        if (uarts[last_uart] == (BaseChannel *)u.sio) {
            start_sio(u.sio, baudrate);
        }
    }
#endif
}
#endif // BOOTLOADER_DEV_LIST

#if AP_FLASH_ECC_CHECK_ENABLED
/*
  check if flash has any ECC errors and if it does then erase all of
  flash
 */
#define ECC_CHECK_CHUNK_SIZE (32*sizeof(uint32_t))

#define ECC_CHECK_DEBUG 0

#if ECC_CHECK_DEBUG
static void usb_printf(const char *fmt, ...)
{
    va_list ap;
    char umsg[200];
    va_start(ap, fmt);
    uint32_t n = vsnprintf(umsg, sizeof(umsg), fmt, ap);
    va_end(ap);
    if (n > sizeof(umsg)) {
        n = sizeof(umsg);
    }
    chnWriteTimeout(&SDU1, (const uint8_t *)umsg, n, chTimeMS2I(100));
}
#endif // ECC_CHECK_DEBUG

/*
  check a flash region for ECC errors, starting at start_page and
  checking num_pages_chk pages. If any ECC errors are found then
  the pages are erased.
 */
static void check_ecc_flash_region(uint16_t start_page, uint16_t num_pages_chk)
{
    auto *dma = dmaStreamAlloc(STM32_DMA_STREAM_ID(1, 1), 0, nullptr, nullptr);

    uint32_t *buf = (uint32_t*)malloc_dma(ECC_CHECK_CHUNK_SIZE);

    if (buf == nullptr || dma == nullptr) {
        // DMA'ble memory not available
        return;
    }

    // clear any single or double bit ECC errors that may be already set
    // from bootup
    FLASH->CCR1 |= FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
#if BOARD_FLASH_SIZE > 1024
    FLASH->CCR2 |= FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
#endif
    
    uint32_t page_size = stm32_flash_getpagesize(start_page);
    uint32_t ofs = page_size * start_page;
    uint32_t ofs_hwm = page_size * (start_page + num_pages_chk);
    bool ecc_error = false;
    while (ofs < ofs_hwm && !ecc_error) {
        dmaStartMemCopy(dma,
                        STM32_DMA_CR_PL(0) | STM32_DMA_CR_PSIZE_BYTE |
                        STM32_DMA_CR_MSIZE_BYTE,
                        ofs+(uint8_t*)FLASH_BASE, buf, ECC_CHECK_CHUNK_SIZE);
        dmaWaitCompletion(dma);
        ofs += ECC_CHECK_CHUNK_SIZE;
        // check after each read so an error in the last chunk is caught
        ecc_error = (FLASH->SR1 & FLASH_SR_DBECCERR) != 0;
#if BOARD_FLASH_SIZE > 1024
        ecc_error = ecc_error || (FLASH->SR2 & FLASH_SR_DBECCERR) != 0;
#endif
    }

    if (ecc_error) {
#if ECC_CHECK_DEBUG
        const uint32_t SR1 = FLASH->SR1;
        const uint32_t SR2 = FLASH->SR2;
#endif

        // clear the fault
        SCB->CFSR |= SCB_CFSR_PRECISERR_Msk;
        SCB->CFSR |= SCB_CFSR_BFARVALID_Msk;
        __enable_fault_irq();

#if ECC_CHECK_DEBUG
        // debug code for diagnosing errors
        init_uarts();

        while (true) {
            usb_printf("ECC error! ofs=0x%08x SR1=0x%08x SR2=0x%08x\r\n", unsigned(ofs - ECC_CHECK_CHUNK_SIZE), unsigned(SR1), unsigned(SR2));
            thread_sleep_ms(1000);
        }
#endif

        // we must have ECC errors in flash, erase the pages
        flash_set_keep_unlocked(true);
        for (uint32_t i=0; i<num_pages_chk; i++) {
            stm32_flash_erasepage(start_page+i);
        }
        flash_set_keep_unlocked(false);
    }
    dmaStreamFree(dma);
    free(buf);

    // clear any single or double bit ECC errors
    FLASH->CCR1 |= FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
#if BOARD_FLASH_SIZE > 1024
    FLASH->CCR2 |= FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_SNECCERR;
#endif
}

void check_ecc_errors(void)
{
    __disable_fault_irq();
    // stm32_flash_corrupt(0x08000000 + (128*1024 * 14) + 72, false);

    check_ecc_flash_region(flash_base_page, num_pages);

#ifdef STORAGE_FLASH_START_PAGE
    // now check the parameter storage area if its in flash
    check_ecc_flash_region(STORAGE_FLASH_START_PAGE, 2);
#endif

    __enable_fault_irq();
}
#endif // AP_FLASH_ECC_CHECK_ENABLED
