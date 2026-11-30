#include "Audio_Task.h"
#include "Audio_Config.h"
#include "Audio_Engine.h"
#include "I2S_Output.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t s_audioTaskHandle = nullptr;
static int16_t s_outBuf[AUDIO_BLOCK_FRAMES * AUDIO_NUM_CHANNELS];

static void audioTaskLoop(void* /*param*/) {
#if AUDIO_DEBUG_CPU_LOAD
  const float blockPeriodUs = (static_cast<float>(AUDIO_BLOCK_FRAMES) * 1000000.0f) / AUDIO_SAMPLE_RATE;
  int64_t sumRenderUs = 0;
  int64_t peakRenderUs = 0;
  uint32_t blockCount = 0;
  int64_t lastReportUs = esp_timer_get_time();
#endif

  while (true) {
#if AUDIO_DEBUG_CPU_LOAD
    int64_t tStart = esp_timer_get_time();
#endif

    audioRenderBlock(s_outBuf, AUDIO_BLOCK_FRAMES);

#if AUDIO_DEBUG_CPU_LOAD
    int64_t elapsedUs = esp_timer_get_time() - tStart;
    sumRenderUs += elapsedUs;
    if (elapsedUs > peakRenderUs) peakRenderUs = elapsedUs;
    ++blockCount;

    if ((tStart - lastReportUs) >= 2000000LL && blockCount > 0) {
      float avgPct  = (static_cast<float>(sumRenderUs) / blockCount) * 100.0f / blockPeriodUs;
      float peakPct = static_cast<float>(peakRenderUs) * 100.0f / blockPeriodUs;
      Serial.printf("[Audio] CPU load: avg %.1f%% (peak %.1f%%)\n", avgPct, peakPct);
      sumRenderUs = 0;
      peakRenderUs = 0;
      blockCount = 0;
      lastReportUs = tStart;
    }
#endif

    // Blocks until a DMA buffer is free, yielding the CPU to loop() in between.
    i2sOutputWrite(s_outBuf, sizeof(s_outBuf));
  }
}

bool startAudioTask() {
  if (s_audioTaskHandle != nullptr) {
    return true;
  }
  BaseType_t ok = xTaskCreate(
      audioTaskLoop,
      "AudioTask",
      AUDIO_TASK_STACK_BYTES,
      nullptr,
      AUDIO_TASK_PRIORITY,
      &s_audioTaskHandle);
  return ok == pdPASS;
}
