#include "I2S_Output.h"
#include "Audio_Config.h"

#include <Arduino.h>
#include <driver/gpio.h>
#if AUDIO_I2S_USE_TDM
#include <driver/i2s_tdm.h>
#else
#include <driver/i2s_std.h>
#endif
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

#if AUDIO_I2S_USE_TDM
  // All 8 slots of the TDM frame are enabled. The MAX98357A always works with
  // an 8-slot frame (128 BCLK in 16-bit mode) and selects its slot with the
  // SD_MODE/GAIN straps, so the frame must contain 8 slots. Stereo channels
  // Left/Right occupy slots 0..1; slots 2..7 carry zeros.
  //
  // Enabling every slot also keeps the DMA buffer size (samples per frame) in
  // sync with the frame the hardware clocks out. With fewer samples in the
  // buffer than the frame has slots, the samples are consumed at the wrong
  // rate and each slot ends up carrying a rotating mix of all channels.
  i2s_tdm_slot_mask_t activeSlots = static_cast<i2s_tdm_slot_mask_t>(
      I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 | I2S_TDM_SLOT3 |
      I2S_TDM_SLOT4 | I2S_TDM_SLOT5 | I2S_TDM_SLOT6 | I2S_TDM_SLOT7);

  i2s_tdm_config_t tdmCfg = {};
  tdmCfg.clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE);

  // PCM Short Sync outputs a 1-BCLK LRC pulse, which is what makes the
  // MAX98357A switch from I2S mode into TDM mode.
  tdmCfg.slot_cfg = I2S_TDM_PCM_SHORT_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, activeSlots);
  tdmCfg.slot_cfg.ws_width = AUDIO_TDM_WS_WIDTH;
  tdmCfg.slot_cfg.bit_shift = AUDIO_TDM_BIT_SHIFT;
  tdmCfg.slot_cfg.total_slot = AUDIO_TDM_TOTAL_SLOTS;  // 8 slots -> 128 BCLKs/frame
  tdmCfg.slot_cfg.skip_mask = false;  // buffer holds one sample per slot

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
#else
  i2s_std_config_t stdCfg = {};
  stdCfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = static_cast<gpio_num_t>(AUDIO_PIN_BCLK);
  stdCfg.gpio_cfg.ws   = static_cast<gpio_num_t>(AUDIO_PIN_LRC);
  stdCfg.gpio_cfg.dout = static_cast<gpio_num_t>(AUDIO_PIN_DOUT);
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.invert_flags.mclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.bclk_inv = false;
  stdCfg.gpio_cfg.invert_flags.ws_inv   = false;

  if (i2s_channel_init_std_mode(s_txHandle, &stdCfg) != ESP_OK) {
    i2s_del_channel(s_txHandle);
    s_txHandle = nullptr;
    return false;
  }
#endif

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
