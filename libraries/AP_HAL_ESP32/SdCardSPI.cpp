/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <AP_HAL/AP_HAL.h>

#include "SdCardSPI.h"

#ifdef HAL_ESP32_SD_SPIDEV

#include <AP_HAL/SPIDevice.h>
#include <AP_HAL/utility/OwnPtr.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>

#include "esp_vfs_fat.h"
#include "diskio_impl.h"
#include "diskio.h"
#include "ff.h"

extern const AP_HAL::HAL &hal;

#define SD_MOUNT_POINT        "/SDCARD"
#define SD_MAX_FILES          8
#define SD_SECTOR_SIZE        512U
#define SD_TRIES              3

// commands, the card is in SPI mode with CRC checking off
#define SD_CMD0_GO_IDLE       0
#define SD_CMD8_SEND_IF_COND  8
#define SD_CMD9_SEND_CSD      9
#define SD_CMD16_SET_BLOCKLEN 16
#define SD_CMD17_READ_SINGLE  17
#define SD_CMD24_WRITE_SINGLE 24
#define SD_CMD55_APP_CMD      55
#define SD_CMD58_READ_OCR     58
#define SD_ACMD41_SEND_OP     41

// the CRC is only checked for these two commands
#define SD_CMD0_CRC           0x95
#define SD_CMD8_CRC           0x87
#define SD_CMD8_ARG           0x1AA

#define SD_R1_IDLE            0x01
#define SD_R1_ILLEGAL_CMD     0x04
#define SD_R1_NO_RESPONSE     0xFF

#define SD_TOKEN_START_BLOCK  0xFE
#define SD_DATA_RESP_MASK     0x1F
#define SD_DATA_RESP_ACCEPTED 0x05

#define SD_OCR_CCS            0x40
#define SD_ACMD41_HCS         0x40000000UL

#define SD_INIT_TIMEOUT_MS    1000
#define SD_READ_TOKEN_TIMEOUT_MS 200
#define SD_BUSY_TIMEOUT_MS    500
// while the card is initialised, a missing card must not occupy the bus for long
#define SD_INIT_BUSY_TIMEOUT_MS 20
#define SD_R1_POLLS           10
// at most 10 bytes (80 clocks) with the chip-select inactive after power-up
#define SD_POWER_UP_BYTES     10

namespace
{

class SDCardSPI
{
public:
    // true once the card is initialised
    bool ready;
    uint32_t sector_count;

    bool init();
    bool read_sector(uint32_t sector, uint8_t *buf);
    bool write_sector(uint32_t sector, const uint8_t *buf);
    void release();

private:
    bool init_card();
    bool read_csd();
    uint8_t xfer_byte();
    bool wait_not_busy(uint32_t timeout_ms);
    bool wait_token(uint8_t token, uint32_t timeout_ms);
    bool read_bytes(uint8_t *buf, uint32_t len);
    uint8_t send_command(uint8_t cmd, uint32_t arg, uint8_t crc = 0xFF);
    uint8_t send_app_command(uint8_t cmd, uint32_t arg);
    void end_transaction();
    uint32_t block_address(uint32_t sector) const;

    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev;
    bool high_capacity;
    uint32_t busy_timeout_ms = SD_BUSY_TIMEOUT_MS;
};

SDCardSPI card;

bool mounted;
BYTE card_drive;
char drive_name[3];

}

// one byte on the bus, MOSI stays high so that the card does not see a command
uint8_t SDCardSPI::xfer_byte()
{
    const uint8_t tx = 0xFF;
    uint8_t rx = 0xFF;
    dev->transfer_fullduplex(&tx, &rx, 1);
    return rx;
}

// read len bytes, MOSI is high
bool SDCardSPI::read_bytes(uint8_t *buf, uint32_t len)
{
    memset(buf, 0xFF, len);
    return dev->transfer_fullduplex(buf, len);
}

// the card holds the data line low while it is busy
bool SDCardSPI::wait_not_busy(uint32_t timeout_ms)
{
    const uint32_t start = AP_HAL::millis();
    do {
        if (xfer_byte() == 0xFF) {
            return true;
        }
    } while (AP_HAL::millis() - start < timeout_ms);
    return false;
}

bool SDCardSPI::wait_token(uint8_t token, uint32_t timeout_ms)
{
    const uint32_t start = AP_HAL::millis();
    do {
        if (xfer_byte() == token) {
            return true;
        }
    } while (AP_HAL::millis() - start < timeout_ms);
    return false;
}

// send a command and return the R1 response. The chip-select is active
uint8_t SDCardSPI::send_command(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    if (!wait_not_busy(busy_timeout_ms)) {
        return SD_R1_NO_RESPONSE;
    }
    const uint8_t frame[6] {
        uint8_t(0x40 | cmd),
        uint8_t(arg >> 24), uint8_t(arg >> 16), uint8_t(arg >> 8), uint8_t(arg),
        crc
    };
    if (!dev->transfer_fullduplex(frame, nullptr, sizeof(frame))) {
        return SD_R1_NO_RESPONSE;
    }
    // the response follows within 8 bytes, its top bit is zero
    for (uint8_t i = 0; i < SD_R1_POLLS; i++) {
        const uint8_t r1 = xfer_byte();
        if ((r1 & 0x80) == 0) {
            return r1;
        }
    }
    return SD_R1_NO_RESPONSE;
}

uint8_t SDCardSPI::send_app_command(uint8_t cmd, uint32_t arg)
{
    const uint8_t r1 = send_command(SD_CMD55_APP_CMD, 0);
    if (r1 > SD_R1_IDLE) {
        return r1;
    }
    return send_command(cmd, arg);
}

// release the chip-select and give the card the clocks it needs to let go of the data line
void SDCardSPI::end_transaction()
{
    dev->set_chip_select(false);
    dev->clock_pulse(1);
}

// the card capacity is in the card specific data
bool SDCardSPI::read_csd()
{
    uint8_t csd[16];
    uint8_t crc[2];
    if (send_command(SD_CMD9_SEND_CSD, 0) != 0 ||
        !wait_token(SD_TOKEN_START_BLOCK, SD_READ_TOKEN_TIMEOUT_MS) ||
        !read_bytes(csd, sizeof(csd)) ||
        !read_bytes(crc, sizeof(crc))) {
        return false;
    }

    if ((csd[0] >> 6) == 1) {
        // version 2: capacity is (C_SIZE + 1) * 512 kbyte
        const uint32_t c_size = (uint32_t(csd[7] & 0x3F) << 16) | (uint32_t(csd[8]) << 8) | csd[9];
        sector_count = (c_size + 1) * 1024;
    } else {
        // version 1: capacity is (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) * 2^READ_BL_LEN
        const uint32_t read_bl_len = csd[5] & 0x0F;
        const uint32_t c_size = (uint32_t(csd[6] & 0x03) << 10) | (uint32_t(csd[7]) << 2) | (csd[8] >> 6);
        const uint32_t c_size_mult = ((csd[9] & 0x03) << 1) | (csd[10] >> 7);
        const uint64_t bytes = uint64_t(c_size + 1) << (c_size_mult + 2 + read_bl_len);
        sector_count = bytes / SD_SECTOR_SIZE;
    }
    return sector_count != 0;
}

// the card is selected
bool SDCardSPI::init_card()
{
    bool idle = false;
    for (uint8_t i = 0; i < 5 && !idle; i++) {
        idle = send_command(SD_CMD0_GO_IDLE, 0, SD_CMD0_CRC) == SD_R1_IDLE;
    }
    if (!idle) {
        return false;
    }

    // version 2 cards answer CMD8 with the echo of the check pattern, version 1 cards reject it
    bool version2 = false;
    const uint8_t r1 = send_command(SD_CMD8_SEND_IF_COND, SD_CMD8_ARG, SD_CMD8_CRC);
    if (r1 == SD_R1_IDLE) {
        uint8_t r7[4];
        if (!read_bytes(r7, sizeof(r7)) || r7[2] != 0x01 || r7[3] != 0xAA) {
            return false;
        }
        version2 = true;
    } else if ((r1 & SD_R1_ILLEGAL_CMD) == 0) {
        return false;
    }

    const uint32_t start = AP_HAL::millis();
    uint8_t r = SD_R1_NO_RESPONSE;
    do {
        r = send_app_command(SD_ACMD41_SEND_OP, version2 ? SD_ACMD41_HCS : 0);
        if (r == 0) {
            break;
        }
        hal.scheduler->delay(2);
    } while (AP_HAL::millis() - start < SD_INIT_TIMEOUT_MS);
    if (r != 0) {
        return false;
    }

    high_capacity = false;
    if (version2) {
        uint8_t ocr[4];
        if (send_command(SD_CMD58_READ_OCR, 0) != 0 || !read_bytes(ocr, sizeof(ocr))) {
            return false;
        }
        high_capacity = (ocr[0] & SD_OCR_CCS) != 0;
    }
    if (!high_capacity && send_command(SD_CMD16_SET_BLOCKLEN, SD_SECTOR_SIZE) != 0) {
        return false;
    }
    return read_csd();
}

bool SDCardSPI::init()
{
    ready = false;
    if (!dev) {
        dev = hal.spi->get_device(HAL_ESP32_SD_SPIDEV);
        if (!dev) {
            printf("SD: no SPI device %s\n", HAL_ESP32_SD_SPIDEV);
            return false;
        }
    }
    WITH_SEMAPHORE(dev->get_semaphore());

    // the card starts with a slow clock and its chip-select inactive
    dev->set_speed(AP_HAL::Device::SPEED_LOW);
    if (!dev->clock_pulse(SD_POWER_UP_BYTES) || !dev->set_chip_select(true)) {
        return false;
    }
    busy_timeout_ms = SD_INIT_BUSY_TIMEOUT_MS;
    const bool ok = init_card();
    busy_timeout_ms = SD_BUSY_TIMEOUT_MS;
    end_transaction();
    if (!ok) {
        return false;
    }
    dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    ready = true;
    printf("SD: card with %u sectors\n", unsigned(sector_count));
    return true;
}

void SDCardSPI::release()
{
    ready = false;
}

// SDHC cards are addressed by block, older cards by byte
uint32_t SDCardSPI::block_address(uint32_t sector) const
{
    return high_capacity ? sector : sector * SD_SECTOR_SIZE;
}

bool SDCardSPI::read_sector(uint32_t sector, uint8_t *buf)
{
    if (!ready || sector >= sector_count) {
        return false;
    }
    WITH_SEMAPHORE(dev->get_semaphore());
    if (!dev->set_chip_select(true)) {
        return false;
    }
    uint8_t crc[2];
    const bool ok = send_command(SD_CMD17_READ_SINGLE, block_address(sector)) == 0 &&
                    wait_token(SD_TOKEN_START_BLOCK, SD_READ_TOKEN_TIMEOUT_MS) &&
                    read_bytes(buf, SD_SECTOR_SIZE) &&
                    read_bytes(crc, sizeof(crc));
    end_transaction();
    return ok;
}

bool SDCardSPI::write_sector(uint32_t sector, const uint8_t *buf)
{
    if (!ready || sector >= sector_count) {
        return false;
    }
    WITH_SEMAPHORE(dev->get_semaphore());
    if (!dev->set_chip_select(true)) {
        return false;
    }
    bool ok = send_command(SD_CMD24_WRITE_SINGLE, block_address(sector)) == 0;
    if (ok) {
        // one byte gap, the start token, the data and a dummy CRC
        const uint8_t head[2] { 0xFF, SD_TOKEN_START_BLOCK };
        const uint8_t crc[2] { 0xFF, 0xFF };
        ok = dev->transfer_fullduplex(head, nullptr, sizeof(head)) &&
             dev->transfer_fullduplex(buf, nullptr, SD_SECTOR_SIZE) &&
             dev->transfer_fullduplex(crc, nullptr, sizeof(crc)) &&
             (xfer_byte() & SD_DATA_RESP_MASK) == SD_DATA_RESP_ACCEPTED &&
             wait_not_busy(SD_BUSY_TIMEOUT_MS);
    }
    end_transaction();
    return ok;
}

static DSTATUS disk_status_cb(BYTE pdrv)
{
    return card.ready ? 0 : STA_NOINIT;
}

static DSTATUS disk_initialize_cb(BYTE pdrv)
{
    return card.ready ? 0 : STA_NOINIT;
}

static DRESULT disk_read_cb(BYTE pdrv, BYTE *buf, uint32_t sector, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        bool ok = false;
        for (uint8_t t = 0; t < SD_TRIES && !ok; t++) {
            ok = card.read_sector(sector + i, buf + i * SD_SECTOR_SIZE);
        }
        if (!ok) {
            return RES_ERROR;
        }
    }
    return RES_OK;
}

static DRESULT disk_write_cb(BYTE pdrv, const BYTE *buf, uint32_t sector, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        bool ok = false;
        for (uint8_t t = 0; t < SD_TRIES && !ok; t++) {
            ok = card.write_sector(sector + i, buf + i * SD_SECTOR_SIZE);
        }
        if (!ok) {
            return RES_ERROR;
        }
    }
    return RES_OK;
}

static DRESULT disk_ioctl_cb(BYTE pdrv, BYTE cmd, void *buf)
{
    switch (cmd) {
    case CTRL_SYNC:
        // every write waits until the card has programmed the block
        return RES_OK;
    case GET_SECTOR_COUNT:
        *static_cast<DWORD *>(buf) = card.sector_count;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *static_cast<WORD *>(buf) = SD_SECTOR_SIZE;
        return RES_OK;
    case GET_BLOCK_SIZE:
        // the erase block size is not read from the card
        *static_cast<DWORD *>(buf) = 1;
        return RES_OK;
    case CTRL_TRIM:
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

bool sdcard_spidev_mount()
{
    if (mounted) {
        return true;
    }
    if (!card.init()) {
        return false;
    }

    static const ff_diskio_impl_t impl = {
        .init = disk_initialize_cb,
        .status = disk_status_cb,
        .read = disk_read_cb,
        .write = disk_write_cb,
        .ioctl = disk_ioctl_cb,
    };
    if (ff_diskio_get_drive(&card_drive) != ESP_OK) {
        card.release();
        return false;
    }
    ff_diskio_register(card_drive, &impl);
    drive_name[0] = '0' + card_drive;
    drive_name[1] = ':';
    drive_name[2] = 0;

    const esp_vfs_fat_conf_t conf = {
        .base_path = SD_MOUNT_POINT,
        .fat_drive = drive_name,
        .max_files = SD_MAX_FILES,
    };
    FATFS *fs = nullptr;
    if (esp_vfs_fat_register_cfg(&conf, &fs) != ESP_OK) {
        ff_diskio_unregister(card_drive);
        card.release();
        return false;
    }
    const FRESULT res = f_mount(fs, drive_name, 1);
    if (res != FR_OK) {
        printf("SD: mount failed (%d)\n", int(res));
        // FatFs keeps a pointer to the volume, which the unregister frees
        f_mount(nullptr, drive_name, 0);
        esp_vfs_fat_unregister_path(SD_MOUNT_POINT);
        ff_diskio_unregister(card_drive);
        card.release();
        return false;
    }

    mounted = true;
    mkdir(SD_MOUNT_POINT "/APM", 0777);
    mkdir(SD_MOUNT_POINT "/APM/LOGS", 0777);
    return true;
}

void sdcard_spidev_unmount()
{
    if (mounted) {
        f_mount(nullptr, drive_name, 0);
        esp_vfs_fat_unregister_path(SD_MOUNT_POINT);
        ff_diskio_unregister(card_drive);
        mounted = false;
    }
    card.release();
}

#endif  // HAL_ESP32_SD_SPIDEV
