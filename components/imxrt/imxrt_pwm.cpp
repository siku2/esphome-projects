#include "imxrt_pwm.h"
#if defined(USE_IMXRT) && defined(USE_OUTPUT)
#include "esphome/core/log.h"

namespace esphome::imxrt {

static const char *const TAG = "imxrt.pwm";

void ImxrtPwmOutput::setup() {
  if (!pwm_is_ready_dt(&this->spec_)) {
    ESP_LOGE(TAG, "PWM device is not ready");
    this->mark_failed();
    return;
  }
  this->write_state(0.0f);
}

void ImxrtPwmOutput::dump_config() {
  ESP_LOGCONFIG(TAG,
                "PWM output:\n"
                "  Channel: %u\n"
                "  Period: %u ns\n"
                "  Inverted polarity: %s",
                (unsigned) this->spec_.channel, (unsigned) this->spec_.period,
                YESNO(this->spec_.flags & PWM_POLARITY_INVERTED));
  LOG_FLOAT_OUTPUT(this);
}

void ImxrtPwmOutput::write_state(float state) {
  const uint32_t pulse = static_cast<uint32_t>(state * static_cast<float>(this->spec_.period) + 0.5f);
  int err = pwm_set_pulse_dt(&this->spec_, pulse);
  if (err != 0) {
    ESP_LOGW(TAG, "Setting the PWM pulse failed (%d)", err);
  }
}

}  // namespace esphome::imxrt
#endif
