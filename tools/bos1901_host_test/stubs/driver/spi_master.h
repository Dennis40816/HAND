#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef int spi_host_device_t;
typedef struct mock_spi_device *spi_device_handle_t;
typedef struct {
  int clock_speed_hz,mode,spics_io_num,queue_size;
} spi_device_interface_config_t;
typedef struct {
  int miso_io_num,mosi_io_num,sclk_io_num,quadwp_io_num,quadhd_io_num,max_transfer_sz;
} spi_bus_config_t;
enum { SPI2_HOST=2, SPI_DMA_CH_AUTO=3 };
esp_err_t spi_bus_initialize(spi_host_device_t, const spi_bus_config_t *, int);
typedef struct {
  size_t length;
  const void *tx_buffer;
  void *rx_buffer;
} spi_transaction_t;
esp_err_t spi_device_transmit(spi_device_handle_t dev, spi_transaction_t *t);
esp_err_t spi_bus_add_device(spi_host_device_t bus,
    const spi_device_interface_config_t *cfg, spi_device_handle_t *handle);
esp_err_t spi_bus_remove_device(spi_device_handle_t dev);
