#pragma once

// Telemetry push subscriptions for companion builds (opt-in: -D SENSOR_SUBSCRIPTIONS=1).
// Same on-air protocol as simple_sensor's REQ_TYPE_SUBSCRIBE / _UNSUBSCRIBE, so the same
// client tools work against either firmware. Subscriptions are persisted to flash, so they
// survive a reboot.

#if SENSOR_SUBSCRIPTIONS

#include <Arduino.h>
#include <Mesh.h>
#include <helpers/IdentityStore.h>

#ifndef REQ_TYPE_SUBSCRIBE
  #define REQ_TYPE_SUBSCRIBE      0x08
  #define REQ_TYPE_UNSUBSCRIBE    0x09
#endif

#ifndef MAX_SENSOR_SUBSCRIBERS
  #define MAX_SENSOR_SUBSCRIBERS  8
#endif

#ifndef SUBS_MAX_DELTAS
  #define SUBS_MAX_DELTAS 32   // simple_sensor only takes 14 (ClientInfo::extra.sensor.min_deltas)
#endif

#define SUBS_TIMEOUT_NEVER   0xFFFF       // requested timeout meaning "until unsubscribed"
#define SUBS_EXPIRY_NEVER    0xFFFFFFFF

struct SensorSubscription {
  uint8_t  pub_key[PUB_KEY_SIZE];   // all zeroes = unused slot
  uint32_t push_tag;
  uint32_t expiry_timestamp;        // epoch secs (our RTC)
  uint8_t  min_deltas_len;
  uint8_t  min_deltas[SUBS_MAX_DELTAS];   // LPP encoded: ch, type, min delta
  uint8_t  prev_telem[SUBS_MAX_DELTAS];   // snapshot of watched values at last push (RAM only)

  // where we were when the direct path to this subscriber was last known to work (RAM only)
  float    path_lat, path_lon;
  bool     path_has_pos;
  uint32_t probe_tag;      // tag of our last path-discovery request to this subscriber
  uint32_t probe_at;       // when it was sent (epoch secs), 0 = never

  // GPS watch: position in the last push (min_deltas entry [ch][LPP_GPS][distance:4, mm][unused:5]) (RAM only)
  float    gps_ref_lat, gps_ref_lon;
  bool     gps_ref_valid;

  bool     primed;          // false until the first push after (re)subscribing or boot (RAM only)

  bool isUsed() const;
};

class SensorSubscriptions {
  SensorSubscription _table[MAX_SENSOR_SUBSCRIBERS];

public:
  SensorSubscriptions();

  void load(FILESYSTEM* fs);
  bool save(FILESYSTEM* fs) const;

  SensorSubscription* find(const uint8_t* pub_key);
  // Add or replace the subscription for pub_key. Returns NULL if the table is full.
  SensorSubscription* put(const uint8_t* pub_key, uint32_t push_tag, uint32_t expiry,
                          const uint8_t* min_deltas, uint8_t min_deltas_len);
  bool remove(const uint8_t* pub_key);

  int capacity() const { return MAX_SENSOR_SUBSCRIBERS; }
  SensorSubscription* get(int idx) { return &_table[idx]; }
  int countActive(uint32_t now) const;

  // True if any watched value moved by more than its min delta since the last push (or
  // force). When true, snapshots the watched values for the next comparison.
  // why (optional) gets a short description of what triggered it, eg. "hum2 +2.5,gps1 612m",
  // "button" or "first"; trig_mask gets one bit per watch entry that triggered.
  static bool checkChanged(SensorSubscription& s, const uint8_t* telem, uint8_t telem_len, bool force,
                           char* why = NULL, int why_size = 0, uint16_t* trig_mask = NULL);

  // short name for an LPP type, as used in 'why' (eg. "temp", "hum", "gps")
  static const char* typeName(uint8_t lpp_type);
  // the (channel, type) of watch entry 'idx' in s.min_deltas; false if there's no such entry
  static bool watchEntry(const SensorSubscription& s, int idx, uint8_t& channel, uint8_t& type);
};

#endif
