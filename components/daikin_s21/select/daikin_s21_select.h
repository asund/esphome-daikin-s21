#pragma once

#include "esphome/components/select/select.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "../s21.h"

namespace esphome::daikin_s21 {

class DaikinS21SelectLEDBrightness final : public select::Select,
                                           public Parented<DaikinS21> {
 protected:
  void control(size_t index);
};

class DaikinS21SelectHumidity final : public select::Select,
                                      public Parented<DaikinS21> {
 protected:
  void control(size_t index);
};

class DaikinS21SelectVerticalSwing final : public select::Select,
                                           public Parented<DaikinS21> {
 protected:
  void control(size_t index);
};

class DaikinS21Select final : public Component,
                              public Parented<DaikinS21> {
 public:
  void setup();
  void loop();
  void dump_config();

  void set_brightness_select(DaikinS21SelectLEDBrightness * const brightness_select) {
    this->brightness_select_ = brightness_select;
    this->get_parent()->request_readout(ReadoutSpecialModes);
  }

  void set_humidity_select(DaikinS21SelectHumidity * const humidity_select) {
    this->humidity_select_ = humidity_select;
    this->get_parent()->request_readout(ReadoutSwingHumidty);
  }

  void set_vertical_swing_select(DaikinS21SelectVerticalSwing * const vertical_swing_select) {
    this->vertical_swing_select_ = vertical_swing_select;
    this->get_parent()->request_readout(ReadoutVerticalSwingMode);
    this->get_parent()->request_readout(ReadoutSwingAngle);
    this->get_parent()->request_readout(ReadoutSwingHumidty);
  }

 protected:
  DaikinS21SelectLEDBrightness *brightness_select_{};
  DaikinS21SelectHumidity *humidity_select_{};
  DaikinS21SelectVerticalSwing *vertical_swing_select_{};
};

} // namespace esphome::daikin_s21
