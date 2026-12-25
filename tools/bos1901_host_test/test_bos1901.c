#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "bos1901.h"

struct mock_spi_device {
  uint16_t status;
  unsigned calls;
  unsigned fail_on_call;
  uint16_t captured[128];
  size_t captured_count;
};
esp_err_t spi_bus_add_device(spi_host_device_t bus,
    const spi_device_interface_config_t *cfg, spi_device_handle_t *handle)
{ (void)bus; (void)cfg; return *handle ? ESP_OK : ESP_ERR_INVALID_ARG; }
esp_err_t spi_bus_remove_device(spi_device_handle_t dev)
{ (void)dev; return ESP_OK; }

esp_err_t spi_device_transmit(spi_device_handle_t dev, spi_transaction_t *t)
{
  if (++dev->calls == dev->fail_on_call) return ESP_ERR_TIMEOUT;
  const uint8_t *bytes = t->tx_buffer;
  uint8_t *rx = t->rx_buffer;
  size_t n = t->length / 16;
  for (size_t i = 0; i < n; ++i)
  {
    uint16_t word = ((uint16_t)bytes[2*i] << 8) | bytes[2*i+1];
    if ((word >> 12) == 0)
    {
      assert(dev->captured_count < sizeof(dev->captured)/sizeof(dev->captured[0]));
      dev->captured[dev->captured_count++] = word;
    }
    if (rx != NULL)
    {
      uint16_t data = word == 0xc000 ? dev->status : 0;
      rx[2*i] = (uint8_t)(data >> 8);
      rx[2*i+1] = (uint8_t)data;
    }
  }
  return ESP_OK;
}

int main(void)
{
  struct mock_spi_device chip[4] = {0};
  spi_device_handle_t handles[4];
  bos1901_dev_t *dev[4];
  for (unsigned i=0; i<4; ++i)
  {
    handles[i] = &chip[i];
    bos1901_spi_dev_config_t cfg = {.handle_ptr = &handles[i]};
    dev[i] = bos1901_device_create("mock");
    assert(dev[i] && !dev[i]->private_status.output_enable);
    bos1901_device_init(dev[i], NULL, &cfg);
    dev[i]->dev_config->play_mode = BOS1901_PLAY_8_KSPS;
  }

  uint16_t samples[40], original[40];
  for (unsigned i=0; i<40; ++i) samples[i] = 0x016e + i;
  memcpy(original, samples, sizeof original);

  // Verify actual ESP-IDF adapter wire bytes across two sends, including failure.
  for (int repeat=0; repeat<2; ++repeat)
  {
    chip[0].captured_count = 0;
    assert(bos1901_device_read_write(dev[0], samples, NULL, 40) == BOS1901_OK);
    assert(memcmp(samples, original, sizeof original) == 0);
    assert(chip[0].captured_count == 40);
    assert(memcmp(chip[0].captured, original, sizeof original) == 0);
  }
  chip[0].fail_on_call = chip[0].calls + 1;
  assert(bos1901_device_read_write(dev[0], samples, NULL, 40) == BOS1901_TIMEOUT);
  assert(memcmp(samples, original, sizeof original) == 0);
  chip[0].fail_on_call = 0;

  // Larger callers retain the existing generic bulk-transfer API.
  uint16_t large[80], large_original[80], rx[80];
  for (unsigned i=0; i<80; ++i) large[i]=(uint16_t)(0x200+i);
  memcpy(large_original,large,sizeof large);
  chip[0].captured_count=0;
  assert(bos1901_device_read_write(dev[0],large,rx,80)==BOS1901_OK);
  assert(memcmp(large,large_original,sizeof large)==0);
  assert(chip[0].captured_count==80 &&
         memcmp(chip[0].captured,large_original,sizeof large)==0);

  // A failed register read must not return success or overwrite the caller.
  uint16_t reg_value=0xface;
  chip[0].fail_on_call=chip[0].calls+2;
  assert(bos1901_device_read_reg(dev[0],BOS1901_REG_IC_STATUS,&reg_value)==BOS1901_TIMEOUT);
  assert(reg_value==0xface);
  chip[0].fail_on_call=0;

  // Exhaust every cursor and every permissible free-slot count for 1..80
  // sample periods, plus the full/empty flags; compare every emitted word.
  uint16_t table[80];
  for (uint32_t i=0; i<80; ++i) table[i] = (uint16_t)(0x100+i);
  unsigned count=0;
  for (uint32_t size=1; size<=80; ++size)
    for (uint32_t start=0; start<size; ++start)
      for (uint32_t free=0; free<=64; ++free)
      {
        chip[0].status = free == 64 ? (1u<<6) : free;
        chip[0].captured_count = 0;
        uint32_t cursor = start;
        assert(bos1901_device_refill_fifo(dev[0], table, size, &cursor) == BOS1901_OK);
        assert(chip[0].captured_count == free);
        assert(cursor == (start+free)%size);
        for (uint32_t j=0; j<free; ++j)
          assert(chip[0].captured[j] == table[(start+j)%size]);
        ++count;
      }
  printf("FIFO wrap: %u cases passed\n", count);

  // Interleave four channels with separate cursors, verify no cross-state.
  uint32_t cursor[4]={0,7,23,39};
  for (unsigned i=0;i<4;++i)
  {
    uint32_t start=cursor[i];
    chip[i].status=(1u<<6);
    chip[i].captured_count=0;
    assert(bos1901_device_refill_fifo(dev[i], samples, 40, &cursor[i]) == BOS1901_OK);
    assert(cursor[i]==(start+64)%40);
    assert(chip[i].captured_count==64);
    for (unsigned j=0;j<64;++j) assert(chip[i].captured[j]==samples[(start+j)%40]);
  }
  // 2 read transactions + 1 write: inject an error in each.
  for (unsigned failure=1; failure<=3; ++failure)
  {
    uint32_t pos=39;
    chip[0].status=63;
    chip[0].captured_count=0;
    chip[0].fail_on_call=chip[0].calls+failure;
    assert(bos1901_device_refill_fifo(dev[0], samples, 40, &pos)==BOS1901_TIMEOUT);
    assert(pos==39 && chip[0].captured_count==0);
  }
  chip[0].fail_on_call=0;
  uint32_t pos=5;
  chip[0].status=1u<<7;
  chip[0].captured_count=0;
  assert(bos1901_device_refill_fifo(dev[0], samples,40,&pos)==BOS1901_OK);
  assert(pos==5 && chip[0].captured_count==0);
  chip[0].status=1u<<9;
  assert(bos1901_device_refill_fifo(dev[0], samples,40,&pos)==BOS1901_ERR_BUS);
  assert(pos==5);
  chip[0].status=(1u<<6);
  uint16_t invalid[]={0x5000};
  assert(bos1901_device_refill_fifo(dev[0], invalid,1,&pos)==BOS1901_INVALID_ARG);
  pos=0;
  assert(bos1901_device_refill_fifo(dev[0], invalid,1,&pos)==BOS1901_INVALID_ARG);
  assert(chip[0].captured_count==0 && pos==0);
  for(unsigned i=0;i<4;++i) bos1901_device_deinit(dev[i]);
  puts("PASS: immutable TX, SPI wire order, four channel cursors, errors and invalid samples");
  return 0;
}
