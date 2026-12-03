#include "I2S_Output.h"
#include "Audio_Config.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/i2s_tdm.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static i2s_chan_handle_t s_txHandle = nullptr;

bool i2sOutputInit() {
  if (s_txHandle != nullptr) {
    return true;
  }

  // Configure I2S0 TX channel with DMA buffering.
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num = AUDIO_DMA_BUF_COUNT;
  chanCfg.dma_frame_num = AUDIO_BLOCK_FRAMES;

  if (i2s_new_channel(&chanCfg, &s_txHandle, nullptr) != ESP_OK) {
    return false;
  }

  // Active slots 0..3 for FL, FR, RL, RR inside the 8-slot (128-BCLK) TDM frame.
  // The DMA buffer holds one sample per active slot (FL, FR, RL, RR); the C6
  // TDM block maps them onto the enabled slots and clocks zeros into 4..7.
  i2s_tdm_slot_mask_t activeSlots =
      static_cast<i2s_tdm_slot_mask_t>(AUDIO_TDM_SLOT_MASK);

  i2s_tdm_config_t tdmCfg = {};
  tdmCfg.clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE);

  // PCM Short Sync outputs a 1-BCLK LRC pulse, which is what makes the
  // MAX98357A switch from I2S mode into TDM mode.
  tdmCfg.slot_cfg = I2S_TDM_PCM_SHORT_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, activeSlots);
  tdmCfg.slot_cfg.ws_width = AUDIO_TDM_WS_WIDTH;
  tdmCfg.slot_cfg.bit_shift = AUDIO_TDM_BIT_SHIFT;
  tdmCfg.slot_cfg.total_slot = AUDIO_TDM_TOTAL_SLOTS;  // 8 slots -> 128 BCLKs/frame
  tdmCfg.slot_cfg.skip_mask = false;  // buffer holds enabled-channel data only

  tdmCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  tdmCfg.gpio_cfg.bclk = static_cast<gpio_num_t>(AUDIO_PIN_BCLK);
  tdmCfg.gpio_cfg.ws   = static_cast<gpio_num_t>(AUDIO_PIN_LRC);
  tdmCfg.gpio_cfg.dout = static_cast<gpio_num_t>(AUDIO_PIN_DOUT);
  tdmCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  tdmCfg.gpio_cfg.invert_flags.mclk_inv = false;
  tdmCfg.gpio_cfg.invert_flags.bclk_inv = false;
  tdmCfg.gpio_cfg.invert_flags.ws_inv   = false;

  if (i2s_channel_init_tdm_mode(s_txHandle, &tdmCfg) != ESP_OK) {
    i2s_del_channel(s_txHandle);
    s_txHandle = nullptr;
    return false;
  }

  if (i2s_channel_enable(s_txHandle) != ESP_OK) {
    i2s_del_channel(s_txHandle);
    s_txHandle = nullptr;
    return false;
  }

  return true;
}

bool i2sOutputWrite(const int16_t* samples, size_t numBytes) {
  if (s_txHandle == nullptr) {
    return false;
  }
  size_t bytesWritten = 0;
  const esp_err_t err = i2s_channel_write(s_txHandle,
                                          samples,
                                          numBytes,
                                          &bytesWritten,
                                          pdMS_TO_TICKS(AUDIO_I2S_WRITE_TIMEOUT_MS));
  return err == ESP_OK && bytesWritten == numBytes;
}

bool i2sOutputReinit() {
  if (s_txHandle != nullptr) {
    i2s_channel_disable(s_txHandle);
    i2s_del_channel(s_txHandle);
    s_txHandle = nullptr;
  }
  vTaskDelay(pdMS_TO_TICKS(5));
  return i2sOutputInit();
}
