#pragma once

// Receiver side of telemetry push subscriptions (opt-in: -D TELEMETRY_PUSH_RECEIVER=1).
//
// When the app sends a SUBSCRIBE binary request through this companion, the push tag is
// recorded (and persisted, since subscriptions can last until unsubscribed). Pushes that
// later arrive with that tag are also delivered to the app as a regular telemetry response
// (PUSH_CODE_TELEMETRY_RESPONSE), so apps that already handle telemetry from monitored
// nodes (e.g. Home Assistant) pick them up with no changes.

#if TELEMETRY_PUSH_RECEIVER

#include <Arduino.h>
#include <Mesh.h>
#include <helpers/IdentityStore.h>

#ifndef MAX_PUSH_RECEIVER_TAGS
  #define MAX_PUSH_RECEIVER_TAGS  8
#endif

class PushReceiverTags {
  struct Entry {
    uint8_t  pub_key[PUB_KEY_SIZE];   // all zeroes = unused
    uint32_t push_tag;
  };
  Entry _table[MAX_PUSH_RECEIVER_TAGS];

  Entry* find(const uint8_t* pub_key);

public:
  PushReceiverTags();

  void load(FILESYSTEM* fs);
  bool save(FILESYSTEM* fs) const;

  // record/forget the tag for a subscription to pub_key; return true if the table changed
  bool put(const uint8_t* pub_key, uint32_t push_tag);
  bool remove(const uint8_t* pub_key);

  bool matches(const uint8_t* pub_key, uint32_t tag);
};

#endif
