#include "Audio_Task.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Audio_Config.h"
#include "Audio_Engine.h"
#include "I2S_Output.h"

static TaskHandle_t s_audioTaskHandle = nullptr;
static int16_t s_outBuf[AUDIO_BLOCK_FRAMES * AUDIO_NUM_CHANNELS];

static void audioTaskLoop(void* /*param*/) {
  const uint32_t blockPeriodUs =
      (static_cast<uint32_t>(AUDIO_BLOCK_FRAMES) * 1000000UL) / AUDIO_SAMPLE_RATE;

  uint32_t sumRenderUs = 0;
  uint32_t peakRenderUs = 0;
  uint32_t blockCount = 0;
  int64_t lastReportUs = esp_timer_get_time();
  uint32_t consecutiveWriteErrors = 0;

  while (true) {
    const int64_t tStart = esp_timer_get_time();

    audioRenderBlock(s_outBuf, AUDIO_BLOCK_FRAMES);

    const uint32_t elapsedUs = static_cast<uint32_t>(esp_timer_get_time() - tStart);
    sumRenderUs += elapsedUs;
    if (elapsedUs > peakRenderUs) peakRenderUs = elapsedUs;
    ++blockCount;

    const int64_t nowUs = esp_timer_get_time();
    if ((nowUs - lastReportUs) >= 1000000LL && blockCount > 0) {
      const uint32_t avgPermille = (sumRenderUs / blockCount) * 1000UL / blockPeriodUs;
      const uint32_t peakPermille = peakRenderUs * 1000UL / blockPeriodUs;
      audioMetricsSetLoad(avgPermille, peakPermille);
      sumRenderUs = 0;
      peakRenderUs = 0;
      blockCount = 0;
      lastReportUs = nowUs;
    }

    // Blocks until a DMA buffer is free, yielding the CPU to lower-priority
    // tasks in between. A bounded timeout keeps a stuck bus from spinning.
    if (!i2sOutputWrite(s_outBuf, sizeof(s_outBuf))) {
      audioMetricsNoteI2sError();
      ++consecutiveWriteErrors;
      if (consecutiveWriteErrors >= 8) {
        consecutiveWriteErrors = 0;
        i2sOutputReinit();
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    } else {
      consecutiveWriteErrors = 0;
    }
  }
}

bool startAudioTask() {
  if (s_audioTaskHandle != nullptr) {
    return true;
  }
  BaseType_t ok = xTaskCreate(audioTaskLoop,
                              "AudioTask",
                              AUDIO_TASK_STACK_BYTES,
                              nullptr,
                              AUDIO_TASK_PRIORITY,
                              &s_audioTaskHandle);
  return ok == pdPASS;
}
