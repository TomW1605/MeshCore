#include "PushReceiverTags.h"

#if TELEMETRY_PUSH_RECEIVER

#define TAGS_FILENAME      "/push_tags"
#define TAGS_FILE_VERSION  1
#define TAGS_RECORD_SIZE   (PUB_KEY_SIZE + 4)

static File openTagsWrite(FILESYSTEM* fs) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  fs->remove(TAGS_FILENAME);
  return fs->open(TAGS_FILENAME, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  return fs->open(TAGS_FILENAME, "w");
#else
  return fs->open(TAGS_FILENAME, "w", true);
#endif
}

static File openTagsRead(FILESYSTEM* fs) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  return fs->open(TAGS_FILENAME, FILE_O_READ);
#elif defined(RP2040_PLATFORM)
  return fs->open(TAGS_FILENAME, "r");
#else
  return fs->open(TAGS_FILENAME, "r", false);
#endif
}

static bool isUnused(const uint8_t* pub_key) {
  for (int i = 0; i < PUB_KEY_SIZE; i++) {
    if (pub_key[i]) return false;
  }
  return true;
}

PushReceiverTags::PushReceiverTags() {
  memset(_table, 0, sizeof(_table));
}

PushReceiverTags::Entry* PushReceiverTags::find(const uint8_t* pub_key) {
  for (int i = 0; i < MAX_PUSH_RECEIVER_TAGS; i++) {
    if (!isUnused(_table[i].pub_key) && memcmp(_table[i].pub_key, pub_key, PUB_KEY_SIZE) == 0) return &_table[i];
  }
  return NULL;
}

void PushReceiverTags::load(FILESYSTEM* fs) {
  memset(_table, 0, sizeof(_table));
  if (!fs->exists(TAGS_FILENAME)) return;

  File f = openTagsRead(fs);
  if (!f) return;

  uint8_t hdr[2];
  if (f.read(hdr, 2) == 2 && hdr[0] == TAGS_FILE_VERSION) {
    int n = hdr[1] < MAX_PUSH_RECEIVER_TAGS ? hdr[1] : MAX_PUSH_RECEIVER_TAGS;
    uint8_t rec[TAGS_RECORD_SIZE];
    for (int i = 0; i < n; i++) {
      if (f.read(rec, TAGS_RECORD_SIZE) != TAGS_RECORD_SIZE) break;
      memcpy(_table[i].pub_key, rec, PUB_KEY_SIZE);
      memcpy(&_table[i].push_tag, &rec[PUB_KEY_SIZE], 4);
    }
  }
  f.close();
}

bool PushReceiverTags::save(FILESYSTEM* fs) const {
  File f = openTagsWrite(fs);
  if (!f) return false;

  uint8_t n = 0;
  for (int i = 0; i < MAX_PUSH_RECEIVER_TAGS; i++) {
    if (!isUnused(_table[i].pub_key)) n++;
  }
  uint8_t hdr[2] = { TAGS_FILE_VERSION, n };
  bool ok = f.write(hdr, 2) == 2;

  uint8_t rec[TAGS_RECORD_SIZE];
  for (int i = 0; ok && i < MAX_PUSH_RECEIVER_TAGS; i++) {
    if (isUnused(_table[i].pub_key)) continue;
    memcpy(rec, _table[i].pub_key, PUB_KEY_SIZE);
    memcpy(&rec[PUB_KEY_SIZE], &_table[i].push_tag, 4);
    ok = f.write(rec, TAGS_RECORD_SIZE) == TAGS_RECORD_SIZE;
  }
  f.close();
  return ok;
}

bool PushReceiverTags::put(const uint8_t* pub_key, uint32_t push_tag) {
  Entry* e = find(pub_key);
  if (e) {   // re-subscribe to same node
    if (e->push_tag == push_tag) return false;
    e->push_tag = push_tag;
    return true;
  }
  for (int i = 0; i < MAX_PUSH_RECEIVER_TAGS; i++) {
    if (isUnused(_table[i].pub_key)) { e = &_table[i]; break; }
  }
  if (e == NULL) {   // full: drop the oldest entry
    memmove(&_table[0], &_table[1], sizeof(Entry) * (MAX_PUSH_RECEIVER_TAGS - 1));
    e = &_table[MAX_PUSH_RECEIVER_TAGS - 1];
  }
  memcpy(e->pub_key, pub_key, PUB_KEY_SIZE);
  e->push_tag = push_tag;
  return true;
}

bool PushReceiverTags::remove(const uint8_t* pub_key) {
  Entry* e = find(pub_key);
  if (e == NULL) return false;
  memset(e, 0, sizeof(*e));
  return true;
}

bool PushReceiverTags::matches(const uint8_t* pub_key, uint32_t tag) {
  Entry* e = find(pub_key);
  return e != NULL && e->push_tag == tag;
}

#endif
