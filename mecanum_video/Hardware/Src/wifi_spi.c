#include "wifi_spi.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "semphr.h"
#include "spi.h"

enum {
    HEADER_BYTES = 4,
    RX_WINDOW_BYTES = 32,
    MAX_DATA_BYTES = 4088,
    DMA_CACHE_LINE_BYTES = 32,
    DMA_TX_BUFFER_BYTES = (MAX_DATA_BYTES - RX_WINDOW_BYTES + DMA_CACHE_LINE_BYTES - 1) &
                          ~(DMA_CACHE_LINE_BYTES - 1),
    SPI_TIMEOUT_MS = 50,
    READY_TIMEOUT_MS = 1000,
    WIFI_TIMEOUT_MS = 10000,
    SOCKET_TIMEOUT_MS = 50000
};

enum {
    CMD_DATA = 0x02,
    CMD_CLOSE_SOCKET = 0x04,
    CMD_SET_WIFI = 0x10,
    CMD_SET_SOCKET = 0x11,
    CMD_GET_VERSION = 0x20,
    REPLY_IDLE_LOW = 0x00,
    REPLY_OK = 0x80,
    REPLY_ERROR = 0x81,
    REPLY_DATA_START = 0x90,
    REPLY_DATA_END = 0x91,
    REPLY_VERSION = 0xA0,
    REPLY_IDLE_HIGH = 0xFF
};

typedef struct {
    uint8_t header[HEADER_BYTES];
    uint8_t payload[RX_WINDOW_BYTES];
    bool header_received;
} SpiReply;

static atomic_flag module_lock = ATOMIC_FLAG_INIT;
/* DMA1 cannot read the application's DTCM frame buffers. */
static _Alignas(DMA_CACHE_LINE_BYTES) uint8_t dma_tx_buffer[DMA_TX_BUFFER_BYTES]
    __attribute__((section(".spi_dma_tx")));
static StaticSemaphore_t dma_done_storage;
static SemaphoreHandle_t dma_done;
static atomic_bool dma_pending;
static _Atomic HAL_StatusTypeDef dma_status;

static WifiSpiStatus lock_module(void)
{
    if (__get_IPSR() != 0U) {
        return WIFI_SPI_INVALID_CONTEXT;
    }
    if (hspi4.Instance != SPI4 || HAL_SPI_GetState(&hspi4) == HAL_SPI_STATE_RESET) {
        return WIFI_SPI_NOT_INITIALIZED;
    }
    if (atomic_flag_test_and_set_explicit(&module_lock, memory_order_acquire)) {
        return WIFI_SPI_BUSY;
    }
    return WIFI_SPI_OK;
}

static void unlock_module(void)
{
    atomic_flag_clear_explicit(&module_lock, memory_order_release);
}

static WifiSpiStatus wait_ready(uint32_t started, uint32_t timeout_ms)
{
    if (HAL_GPIO_ReadPin(VIT_INT_GPIO_Port, VIT_INT_Pin) == GPIO_PIN_SET) {
        return WIFI_SPI_OK;
    }

    const bool scheduler_running = osKernelGetState() == osKernelRunning;
    do {
        if (HAL_GetTick() - started >= timeout_ms) {
            return WIFI_SPI_TIMEOUT;
        }
        if (scheduler_running) {
            osDelay(1U);
        }
    } while (HAL_GPIO_ReadPin(VIT_INT_GPIO_Port, VIT_INT_Pin) != GPIO_PIN_SET);
    return WIFI_SPI_OK;
}

static WifiSpiStatus spi_status(HAL_StatusTypeDef status)
{
    if (status == HAL_OK) {
        return WIFI_SPI_OK;
    }
    return status == HAL_TIMEOUT ? WIFI_SPI_TIMEOUT : WIFI_SPI_HAL_ERROR;
}

static uint16_t reply_length(const SpiReply *reply)
{
    return (uint16_t)(reply->header[2] | ((uint16_t)reply->header[3] << 8));
}

static HAL_StatusTypeDef prepare_dma_tail(const uint8_t *data, uint16_t length)
{
    if (hspi4.hdmatx == NULL || HAL_DMA_GetState(hspi4.hdmatx) != HAL_DMA_STATE_READY) {
        return HAL_ERROR;
    }
    if (dma_done == NULL) {
        dma_done = xSemaphoreCreateBinaryStatic(&dma_done_storage);
        if (dma_done == NULL) {
            return HAL_ERROR;
        }
    }
    /* Clear a completion that may have arrived as the previous wait timed out. */
    (void)xSemaphoreTake(dma_done, 0);
    memcpy(dma_tx_buffer, data, length);
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        const int32_t clean_bytes = (length + DMA_CACHE_LINE_BYTES - 1) & ~(DMA_CACHE_LINE_BYTES - 1);
        SCB_CleanDCache_by_Addr((uint32_t *)dma_tx_buffer, clean_bytes);
    }
    __DSB();
    return HAL_OK;
}

static HAL_StatusTypeDef transmit_dma_tail(uint16_t length)
{
    atomic_store_explicit(&dma_pending, true, memory_order_release);
    HAL_StatusTypeDef result = HAL_SPI_Transmit_DMA(&hspi4, dma_tx_buffer, length);
    if (result == HAL_OK) {
        if (xSemaphoreTake(dma_done, pdMS_TO_TICKS(SPI_TIMEOUT_MS)) == pdTRUE) {
            result = atomic_load_explicit(&dma_status, memory_order_relaxed);
        } else {
            result = HAL_TIMEOUT;
        }
    }
    atomic_store_explicit(&dma_pending, false, memory_order_release);

    if (result != HAL_OK && HAL_SPI_Abort(&hspi4) != HAL_OK) {
        return HAL_ERROR;
    }
    return result;
}

static void signal_dma_tail(SPI_HandleTypeDef *spi, HAL_StatusTypeDef status)
{
    if (spi != &hspi4 || !atomic_exchange_explicit(&dma_pending, false, memory_order_acq_rel)) {
        return;
    }

    atomic_store_explicit(&dma_status, status, memory_order_relaxed);
    BaseType_t wake_task = pdFALSE;
    (void)xSemaphoreGiveFromISR(dma_done, &wake_task);
    portYIELD_FROM_ISR(wake_task);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *spi)
{
    signal_dma_tail(spi, HAL_OK);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    signal_dma_tail(spi, HAL_ERROR);
}

/* A DATA exchange always advertises the unpadded length. Keep CS asserted
 * across the header, full receive window and any write-only tail. */
static WifiSpiStatus exchange_data(const uint8_t *data, uint16_t length,
                                   bool read_window, SpiReply *reply)
{
    const uint8_t header[HEADER_BYTES] = {CMD_DATA, 0, (uint8_t)length, (uint8_t)(length >> 8)};
    uint8_t padded[RX_WINDOW_BYTES] = {0};
    const uint8_t *window = padded;
    if (length >= RX_WINDOW_BYTES) {
        window = data;
    } else if (length != 0U) {
        memcpy(padded, data, length);
    }

    const uint16_t tail_length = length > RX_WINDOW_BYTES ? (uint16_t)(length - RX_WINDOW_BYTES) : 0U;
    const bool dma_tail = tail_length != 0U && osKernelGetState() == osKernelRunning;
    if (dma_tail) {
        const HAL_StatusTypeDef result = prepare_dma_tail(data + RX_WINDOW_BYTES, tail_length);
        if (result != HAL_OK) {
            return spi_status(result);
        }
    }

    HAL_GPIO_WritePin(VIT_CS_GPIO_Port, VIT_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi4, header, reply->header,
                                                     HEADER_BYTES, SPI_TIMEOUT_MS);
    reply->header_received = result == HAL_OK;
    if (result == HAL_OK && read_window) {
        result = HAL_SPI_TransmitReceive(&hspi4, window, reply->payload,
                                        RX_WINDOW_BYTES, SPI_TIMEOUT_MS);
    }
    if (result == HAL_OK && tail_length != 0U) {
        result = dma_tail ? transmit_dma_tail(tail_length)
                          : HAL_SPI_Transmit(&hspi4, data + RX_WINDOW_BYTES, tail_length, SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(VIT_CS_GPIO_Port, VIT_CS_Pin, GPIO_PIN_SET);
    return spi_status(result);
}

static WifiSpiStatus request_reply(uint8_t command, const uint8_t *payload, uint16_t length,
                                   uint32_t timeout_ms, SpiReply *reply)
{
    WifiSpiStatus status = wait_ready(HAL_GetTick(), timeout_ms);
    if (status != WIFI_SPI_OK) {
        return status;
    }

    /* GET_VERSION and CLOSE_SOCKET clock 32 bytes on write and 4 + 32 on
     * read. A SET sends its payload and reads only the ACK header. */
    const bool read_window = command == CMD_GET_VERSION || command == CMD_CLOSE_SOCKET;
    const uint8_t request[RX_WINDOW_BYTES] = {command, 0, (uint8_t)length, (uint8_t)(length >> 8)};
    HAL_GPIO_WritePin(VIT_CS_GPIO_Port, VIT_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(&hspi4, request,
                                              read_window ? RX_WINDOW_BYTES : HEADER_BYTES, SPI_TIMEOUT_MS);
    if (result == HAL_OK && length != 0U) {
        result = HAL_SPI_Transmit(&hspi4, payload, length, SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(VIT_CS_GPIO_Port, VIT_CS_Pin, GPIO_PIN_SET);
    if (result != HAL_OK) {
        return spi_status(result);
    }

    /* Let the module process the request after CS rises before sampling INT.
     * Otherwise the master may read the high level from the preceding ready state. */
    HAL_Delay(1U);
    status = wait_ready(HAL_GetTick(), timeout_ms);
    if (status == WIFI_SPI_OK) {
        status = exchange_data(NULL, 0, read_window, reply);
    }
    if (status == WIFI_SPI_OK) {
        if (!read_window) {
            /* The original SET sequence allows 20 us after reading the ACK.
             * Use a HAL tick delay because SET is only part of setup. */
            HAL_Delay(1U);
        }
        if (reply->header[0] == REPLY_ERROR) {
            return WIFI_SPI_REJECTED;
        }
        /* The legacy CLOSE_SOCKET sequence has no fixed reply command. */
        if (command != CMD_CLOSE_SOCKET &&
            reply->header[0] != (command == CMD_GET_VERSION ? REPLY_VERSION : REPLY_OK)) {
            return WIFI_SPI_PROTOCOL_ERROR;
        }
    }
    return status;
}

static WifiSpiStatus set_parameter(uint8_t command, const char *text, uint16_t length,
                                   uint32_t timeout_ms)
{
    WifiSpiStatus status = lock_module();
    if (status == WIFI_SPI_OK) {
        SpiReply reply;
        status = request_reply(command, (const uint8_t *)text, length, timeout_ms, &reply);
        unlock_module();
    }
    return status;
}

static void reset_module(void)
{
    HAL_GPIO_WritePin(VIT_CS_GPIO_Port, VIT_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(VIT_RST_GPIO_Port, VIT_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(10U);
    HAL_GPIO_WritePin(VIT_RST_GPIO_Port, VIT_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(100U);
}

WifiSpiStatus wifi_spi_reset(void)
{
    WifiSpiStatus status = lock_module();
    if (status == WIFI_SPI_OK) {
        reset_module();
        unlock_module();
    }
    return status;
}

static WifiSpiStatus read_version(WifiSpiVersion *version)
{
    SpiReply reply = {0};
    version->spi_mode = (hspi4.Init.CLKPolarity == SPI_POLARITY_HIGH ? 2U : 0U) |
                        (hspi4.Init.CLKPhase == SPI_PHASE_2EDGE ? 1U : 0U);
    WifiSpiStatus status = request_reply(CMD_GET_VERSION, NULL, 0, READY_TIMEOUT_MS, &reply);
    version->reply_header_received = reply.header_received;
    memcpy(version->reply_header, reply.header, sizeof(reply.header));
    if (status != WIFI_SPI_OK) {
        return status;
    }

    const uint16_t length = reply_length(&reply);
    if (length == 0U || length > sizeof(reply.payload)) {
        return WIFI_SPI_PROTOCOL_ERROR;
    }
    memcpy(version->text, reply.payload, length);
    version->text[length] = '\0';
    return WIFI_SPI_OK;
}

static bool idle_version_reply(const WifiSpiVersion *version)
{
    const uint8_t *header = version->reply_header;
    return version->reply_header_received &&
           (header[0] == REPLY_IDLE_LOW || header[0] == REPLY_IDLE_HIGH) &&
           header[1] == header[0] && header[2] == header[0] && header[3] == header[0];
}

static WifiSpiStatus configure_mode(uint8_t mode)
{
    hspi4.Init.CLKPolarity = (mode & 2U) != 0U ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
    hspi4.Init.CLKPhase = (mode & 1U) != 0U ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
    return spi_status(HAL_SPI_Init(&hspi4));
}

static WifiSpiStatus retry_version_other_mode(WifiSpiVersion *version)
{
    version->alternate_mode_attempted = true;
    version->first_spi_mode = version->spi_mode;
    version->first_idle_byte = version->reply_header[0];
    version->spi_mode = version->first_spi_mode == 0U ? 3U : 0U;
    version->reply_header_received = false;

    WifiSpiStatus status = configure_mode(version->spi_mode);
    if (status == WIFI_SPI_OK) {
        reset_module();
        status = read_version(version);
    }
    if (status != WIFI_SPI_OK) {
        const WifiSpiStatus restore_status = configure_mode(version->first_spi_mode);
        if (restore_status != WIFI_SPI_OK) {
            return restore_status;
        }
    }
    return status;
}

static WifiSpiStatus query_version(WifiSpiVersion *version, bool probe_other_mode)
{
    WifiSpiVersion unreported_version;
    if (version == NULL) {
        version = &unreported_version;
    }
    *version = (WifiSpiVersion){0};

    WifiSpiStatus status = lock_module();
    if (status == WIFI_SPI_OK) {
        status = read_version(version);
        if (probe_other_mode && status == WIFI_SPI_PROTOCOL_ERROR &&
            (version->spi_mode == 0U || version->spi_mode == 3U) && idle_version_reply(version)) {
            status = retry_version_other_mode(version);
        }
        unlock_module();
    }
    return status;
}

WifiSpiStatus wifi_spi_get_version(WifiSpiVersion *version)
{
    return query_version(version, false);
}

WifiSpiStatus wifi_spi_probe_version(WifiSpiVersion *version)
{
    return query_version(version, true);
}

WifiSpiStatus wifi_spi_join(const char *ssid, const char *password)
{
    if (ssid == NULL) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }

    const size_t ssid_length = strcspn(ssid, "\r\n");
    const size_t password_length = password == NULL ? 0U : strcspn(password, "\r\n");
    if (ssid_length == 0U || ssid_length > 32U || ssid[ssid_length] != '\0' ||
        (password != NULL && (password_length > 64U || password[password_length] != '\0'))) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }

    char payload[32 + 2 + 64 + 2];
    memcpy(payload, ssid, ssid_length);
    size_t length = ssid_length;
    memcpy(payload + length, "\r\n", 2);
    length += 2;
    if (password != NULL) {
        memcpy(payload + length, password, password_length);
        length += password_length;
        memcpy(payload + length, "\r\n", 2);
        length += 2;
    }
    return set_parameter(CMD_SET_WIFI, payload, (uint16_t)length, WIFI_TIMEOUT_MS);
}

static bool valid_ipv4(const char *ip)
{
    if (ip == NULL) {
        return false;
    }
    for (unsigned int octet = 0; octet < 4U; ++octet) {
        unsigned int digits = 0;
        unsigned int value = 0;
        while (*ip >= '0' && *ip <= '9' && digits < 3U) {
            value = value * 10U + (unsigned int)(*ip++ - '0');
            ++digits;
        }
        if (digits == 0U || value > 255U || *ip != (octet == 3U ? '\0' : '.')) {
            return false;
        }
        ++ip;
    }
    return true;
}

static WifiSpiStatus open_socket(const char *protocol, const char *target_ip,
                                 uint16_t target_port, uint16_t local_port)
{
    if (!valid_ipv4(target_ip) || target_port == 0U || (local_port != 0U && local_port < 2048U)) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }

    char payload[41];
    const int length = snprintf(payload, sizeof(payload), "%s\r\n%s\r\n%u\r\n%u\r\n",
                                protocol, target_ip, (unsigned int)target_port, (unsigned int)local_port);
    if (length < 0 || (size_t)length >= sizeof(payload)) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }
    return set_parameter(CMD_SET_SOCKET, payload, (uint16_t)length, SOCKET_TIMEOUT_MS);
}

WifiSpiStatus wifi_spi_open_udp(const char *target_ip, uint16_t target_port, uint16_t local_port)
{
    return open_socket("UDP", target_ip, target_port, local_port);
}

WifiSpiStatus wifi_spi_open_tcp(const char *target_ip, uint16_t target_port, uint16_t local_port)
{
    return open_socket("TCP", target_ip, target_port, local_port);
}

WifiSpiStatus wifi_spi_close_socket(void)
{
    WifiSpiStatus status = lock_module();
    if (status == WIFI_SPI_OK) {
        SpiReply reply;
        status = request_reply(CMD_CLOSE_SOCKET, NULL, 0, READY_TIMEOUT_MS, &reply);
        unlock_module();
    }
    return status;
}

static WifiSpiStatus check_data_reply(const SpiReply *reply)
{
    switch (reply->header[0]) {
        case REPLY_IDLE_LOW:
        case REPLY_IDLE_HIGH:
        case REPLY_OK:
            return WIFI_SPI_OK;
        case REPLY_DATA_START:
        case REPLY_DATA_END:
            return reply_length(reply) <= RX_WINDOW_BYTES ? WIFI_SPI_OK : WIFI_SPI_PROTOCOL_ERROR;
        case REPLY_ERROR:
            return WIFI_SPI_REJECTED;
        default:
            return WIFI_SPI_PROTOCOL_ERROR;
    }
}

static WifiSpiStatus send_data(const uint8_t *data, size_t length)
{
    SpiReply reply = {0};
    while (length != 0U) {
        WifiSpiStatus status = wait_ready(HAL_GetTick(), READY_TIMEOUT_MS);
        if (status != WIFI_SPI_OK) {
            return status;
        }
        const uint16_t chunk = length > MAX_DATA_BYTES ? MAX_DATA_BYTES : (uint16_t)length;
        status = exchange_data(data, chunk, true, &reply);
        if (status != WIFI_SPI_OK) {
            return status;
        }
        status = check_data_reply(&reply);
        if (status != WIFI_SPI_OK) {
            return status;
        }
        data += chunk;
        length -= chunk;
    }

    /* The video path is send-only. Drain any queued inbound continuation
     * using the same window as the old driver, with a deadline for the drain. */
    const uint32_t started = HAL_GetTick();
    while (reply.header[0] == REPLY_DATA_START) {
        if (HAL_GetTick() - started >= READY_TIMEOUT_MS) {
            return WIFI_SPI_TIMEOUT;
        }
        WifiSpiStatus status = wait_ready(started, READY_TIMEOUT_MS);
        if (status != WIFI_SPI_OK) {
            return status;
        }
        status = exchange_data(NULL, 0, true, &reply);
        if (status != WIFI_SPI_OK) {
            return status;
        }
        status = check_data_reply(&reply);
        if (status != WIFI_SPI_OK) {
            return status;
        }
    }
    return WIFI_SPI_OK;
}

WifiSpiStatus wifi_spi_send(const uint8_t *data, size_t length)
{
    if (length != 0U && data == NULL) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }

    WifiSpiStatus status = lock_module();
    if (status == WIFI_SPI_OK) {
        status = send_data(data, length);
        unlock_module();
    }
    return status;
}
