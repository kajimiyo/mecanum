#ifndef WIFI_SPI_H
#define WIFI_SPI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    WIFI_SPI_OK = 0,
    WIFI_SPI_BUSY,
    WIFI_SPI_TIMEOUT,
    WIFI_SPI_HAL_ERROR,
    WIFI_SPI_REJECTED,
    WIFI_SPI_PROTOCOL_ERROR,
    WIFI_SPI_INVALID_ARGUMENT,
    WIFI_SPI_INVALID_CONTEXT,
    WIFI_SPI_NOT_INITIALIZED
} WifiSpiStatus;

typedef struct {
    char text[33];
    uint8_t reply_header[4];
    bool reply_header_received;
    uint8_t spi_mode;
    bool alternate_mode_attempted;
    uint8_t first_spi_mode;
    uint8_t first_idle_byte;
} WifiSpiVersion;

/* Blocking calls for task or main context after MX_GPIO_Init and MX_SPI4_Init.
 * BUSY means an operation already owns the module. A low INT is polled until
 * ready or TIMEOUT. HAL_TIMEOUT also maps to TIMEOUT. */
WifiSpiStatus wifi_spi_reset(void);
/* The version text is populated on success. The raw header is also available
 * when the SPI header transfer succeeded but the reply did not validate. */
WifiSpiStatus wifi_spi_get_version(WifiSpiVersion *version);
/* Use during startup only. On an idle reply in Mode 0 or 3, reset and try the
 * other mode once. Keep it on a valid version, or restore the original mode. */
WifiSpiStatus wifi_spi_probe_version(WifiSpiVersion *version);
WifiSpiStatus wifi_spi_join(const char *ssid, const char *password);
WifiSpiStatus wifi_spi_open_udp(const char *target_ip, uint16_t target_port, uint16_t local_port);
WifiSpiStatus wifi_spi_open_tcp(const char *target_ip, uint16_t target_port, uint16_t local_port);
WifiSpiStatus wifi_spi_close_socket(void);

/* OK means all bytes were transferred to the module. A failure may follow a
 * partial transfer. */
WifiSpiStatus wifi_spi_send(const uint8_t *data, size_t length);

#endif
