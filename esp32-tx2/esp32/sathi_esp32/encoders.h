// The two wheel encoders. The ESP32's own counters do the work, so no turn is missed.
#pragma once
#include <Arduino.h>
#include <driver/pulse_cnt.h>
#include "config.h"

inline pcnt_unit_handle_t counters[2];

inline void startEncoder(int which, int pinA, int pinB) {
  pcnt_unit_config_t unit = {};
  unit.low_limit = -30000;
  unit.high_limit = 30000;
  unit.flags.accum_count = 1;           // go on counting behind the limits
  pcnt_new_unit(&unit, &counters[which]);
  pcnt_glitch_filter_config_t filter = {};
  filter.max_glitch_ns = 1000;          // pins 36 and 39 can have very short false pulses
  pcnt_unit_set_glitch_filter(counters[which], &filter);

  for (int side = 0; side < 2; side++) {        // both edges of both wires: 4 counts for each pulse
    pcnt_chan_config_t wires = {};
    wires.edge_gpio_num = side ? pinB : pinA;
    wires.level_gpio_num = side ? pinA : pinB;
    pcnt_channel_handle_t channel;
    pcnt_new_channel(counters[which], &wires, &channel);
    pcnt_channel_set_edge_action(channel,
        side ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE,
        side ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  }
  pcnt_unit_add_watch_point(counters[which], -30000);
  pcnt_unit_add_watch_point(counters[which], 30000);
  pcnt_unit_enable(counters[which]);
  pcnt_unit_clear_count(counters[which]);
  pcnt_unit_start(counters[which]);
}

inline void startEncoders() {
  startEncoder(0, LEFT_ENCODER_A, LEFT_ENCODER_B);
  startEncoder(1, RIGHT_ENCODER_A, RIGHT_ENCODER_B);
}

// Metres that a wheel has rolled since the start. 0 is the left one, 1 the right one
inline float wheelMetres(int which) {
  int count = 0;
  pcnt_unit_get_count(counters[which], &count);
  if (which ? RIGHT_ENCODER_BACKWARDS : LEFT_ENCODER_BACKWARDS) count = -count;
  return (float)(count * (PI * WHEEL_DIAMETER / COUNTS_PER_TURN));
}
