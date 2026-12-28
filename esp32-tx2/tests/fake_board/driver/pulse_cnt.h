// Pretend pulse counters. "enc 4000 3990" on the standard input sets what they have counted.
#pragma once
#include <stdint.h>

typedef int* pcnt_unit_handle_t;
typedef int pcnt_channel_handle_t;
struct pcnt_unit_config_t { int low_limit, high_limit; struct { int accum_count; } flags; };
struct pcnt_glitch_filter_config_t { uint32_t max_glitch_ns; };
struct pcnt_chan_config_t { int edge_gpio_num, level_gpio_num; };
enum { PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
       PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE };

inline int counted[2], unitsMade = 0;           // left, right
inline int pcnt_new_unit(const pcnt_unit_config_t*, pcnt_unit_handle_t* unit) {
  *unit = &counted[unitsMade++];
  return 0;
}
inline int pcnt_unit_get_count(pcnt_unit_handle_t unit, int* count) { *count = *unit; return 0; }
inline int pcnt_unit_set_glitch_filter(pcnt_unit_handle_t, const pcnt_glitch_filter_config_t*) { return 0; }
inline int pcnt_new_channel(pcnt_unit_handle_t, const pcnt_chan_config_t*, pcnt_channel_handle_t*) { return 0; }
inline int pcnt_channel_set_edge_action(pcnt_channel_handle_t, int, int) { return 0; }
inline int pcnt_channel_set_level_action(pcnt_channel_handle_t, int, int) { return 0; }
inline int pcnt_unit_add_watch_point(pcnt_unit_handle_t, int) { return 0; }
inline int pcnt_unit_enable(pcnt_unit_handle_t) { return 0; }
inline int pcnt_unit_clear_count(pcnt_unit_handle_t) { return 0; }
inline int pcnt_unit_start(pcnt_unit_handle_t) { return 0; }
