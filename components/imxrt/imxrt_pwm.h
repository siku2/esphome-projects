#pragma once
#include "esphome/core/defines.h"
#if defined(USE_IMXRT) && defined(USE_OUTPUT)
#include "esphome/components/output/float_output.h"
#include "esphome/core/component.h"

#include <zephyr/drivers/pwm.h>

namespace esphome::imxrt {

/// A float output on a Zephyr PWM channel. The devicetree sets period and polarity.
class ImxrtPwmOutput final : public output::FloatOutput, public Component {
 public:
  void set_spec(const pwm_dt_spec &spec) { this->spec_ = spec; }

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

 protected:
  void write_state(float state) override;

  pwm_dt_spec spec_{};
};

}  // namespace esphome::imxrt
#endif
