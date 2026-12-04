#include "SensorSubscriptions.h"

#if SENSOR_SUBSCRIPTIONS

#include <helpers/sensors/LPPDataHelpers.h>

#define SUBS_FILENAME     "/sensor_subs"
#define SUBS_FILE_VERSION 2   // v1 stored 14 delta bytes per record; v2 stores SUBS_MAX_DELTAS

// persisted part of each record (prev_telem is RAM only, so we don't write flash on every push)
#define SUBS_RECORD_HDR   (PUB_KEY_SIZE + 4 + 4 + 1)
#define SUBS_RECORD_SIZE  (SUBS_RECORD_HDR + SUBS_MAX_DELTAS)
#define SUBS_V1_DELTAS    14

static File openSubsWrite(FILESYSTEM* fs) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  fs->remove(SUBS_FILENAME);
  return fs->open(SUBS_FILENAME, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  return fs->open(SUBS_FILENAME, "w");
#else
  return fs->open(SUBS_FILENAME, "w", true);
#endif
}

static File openSubsRead(FILESYSTEM* fs) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  return fs->open(SUBS_FILENAME, FILE_O_READ);
#elif defined(RP2040_PLATFORM)
  return fs->open(SUBS_FILENAME, "r");
#else
  return fs->open(SUBS_FILENAME, "r", false);
#endif
}

bool SensorSubscription::isUsed() const {
  for (int i = 0; i < PUB_KEY_SIZE; i++) {
    if (pub_key[i]) return true;
  }
  return false;
}

SensorSubscriptions::SensorSubscriptions() {
  memset(_table, 0, sizeof(_table));
}

void SensorSubscriptions::load(FILESYSTEM* fs) {
  memset(_table, 0, sizeof(_table));
  if (!fs->exists(SUBS_FILENAME)) return;

  File f = openSubsRead(fs);
  if (!f) return;

  uint8_t hdr[2];
  if (f.read(hdr, 2) != 2 || (hdr[0] != 1 && hdr[0] != SUBS_FILE_VERSION)) {   // unknown format: start fresh
    f.close();
    return;
  }
  // older files are read with their own record size; the next save() rewrites them as v2
  int deltas_size = hdr[0] == 1 ? SUBS_V1_DELTAS : SUBS_MAX_DELTAS;
  int rec_size = SUBS_RECORD_HDR + deltas_size;
  int n = hdr[1] < MAX_SENSOR_SUBSCRIBERS ? hdr[1] : MAX_SENSOR_SUBSCRIBERS;
  uint8_t rec[SUBS_RECORD_SIZE];
  memset(rec, 0, sizeof(rec));
  for (int i = 0; i < n; i++) {
    if (f.read(rec, rec_size) != rec_size) break;
    auto s = &_table[i];
    int ofs = 0;
    memcpy(s->pub_key, &rec[ofs], PUB_KEY_SIZE); ofs += PUB_KEY_SIZE;
    memcpy(&s->push_tag, &rec[ofs], 4); ofs += 4;
    memcpy(&s->expiry_timestamp, &rec[ofs], 4); ofs += 4;
    s->min_deltas_len = rec[ofs++];
    memcpy(s->min_deltas, &rec[ofs], SUBS_MAX_DELTAS);
    if (s->min_deltas_len > SUBS_MAX_DELTAS) memset(s, 0, sizeof(*s));   // corrupt record
    // prev_telem stays zeroed, so the first check after boot pushes current values
  }
  f.close();
}

bool SensorSubscriptions::save(FILESYSTEM* fs) const {
  File f = openSubsWrite(fs);
  if (!f) return false;

  uint8_t n = 0;
  for (int i = 0; i < MAX_SENSOR_SUBSCRIBERS; i++) {
    if (_table[i].isUsed()) n++;
  }
  uint8_t hdr[2] = { SUBS_FILE_VERSION, n };
  bool ok = f.write(hdr, 2) == 2;

  uint8_t rec[SUBS_RECORD_SIZE];
  for (int i = 0; ok && i < MAX_SENSOR_SUBSCRIBERS; i++) {
    auto s = &_table[i];
    if (!s->isUsed()) continue;
    int ofs = 0;
    memcpy(&rec[ofs], s->pub_key, PUB_KEY_SIZE); ofs += PUB_KEY_SIZE;
    memcpy(&rec[ofs], &s->push_tag, 4); ofs += 4;
    memcpy(&rec[ofs], &s->expiry_timestamp, 4); ofs += 4;
    rec[ofs++] = s->min_deltas_len;
    memcpy(&rec[ofs], s->min_deltas, SUBS_MAX_DELTAS);
    ok = f.write(rec, SUBS_RECORD_SIZE) == SUBS_RECORD_SIZE;
  }
  f.close();
  return ok;
}

SensorSubscription* SensorSubscriptions::find(const uint8_t* pub_key) {
  for (int i = 0; i < MAX_SENSOR_SUBSCRIBERS; i++) {
    if (_table[i].isUsed() && memcmp(_table[i].pub_key, pub_key, PUB_KEY_SIZE) == 0) return &_table[i];
  }
  return NULL;
}

SensorSubscription* SensorSubscriptions::put(const uint8_t* pub_key, uint32_t push_tag, uint32_t expiry,
                                             const uint8_t* min_deltas, uint8_t min_deltas_len) {
  if (min_deltas_len > SUBS_MAX_DELTAS) return NULL;

  auto s = find(pub_key);
  if (s == NULL) {   // new subscriber: use a free slot, else the one closest to expiry
    for (int i = 0; i < MAX_SENSOR_SUBSCRIBERS && s == NULL; i++) {
      if (!_table[i].isUsed()) s = &_table[i];
    }
    if (s == NULL) {
      s = &_table[0];
      for (int i = 1; i < MAX_SENSOR_SUBSCRIBERS; i++) {
        if (_table[i].expiry_timestamp < s->expiry_timestamp) s = &_table[i];
      }
    }
    memset(s, 0, sizeof(*s));   // drop any state left by a previous occupant
  }
  bool same_deltas = s->min_deltas_len == min_deltas_len && memcmp(s->min_deltas, min_deltas, min_deltas_len) == 0
                       && memcmp(s->pub_key, pub_key, PUB_KEY_SIZE) == 0;
  memcpy(s->pub_key, pub_key, PUB_KEY_SIZE);
  s->push_tag = push_tag;
  s->expiry_timestamp = expiry;
  if (!same_deltas) {   // keep snapshot on a plain renewal, so it doesn't trigger an extra push
    s->min_deltas_len = min_deltas_len;
    memset(s->min_deltas, 0, SUBS_MAX_DELTAS);
    memcpy(s->min_deltas, min_deltas, min_deltas_len);
    memset(s->prev_telem, 0, SUBS_MAX_DELTAS);
    s->gps_ref_valid = false;
    s->primed = false;
  }
  return s;
}

bool SensorSubscriptions::remove(const uint8_t* pub_key) {
  auto s = find(pub_key);
  if (s == NULL) return false;
  memset(s, 0, sizeof(*s));
  return true;
}

int SensorSubscriptions::countActive(uint32_t now) const {
  int n = 0;
  for (int i = 0; i < MAX_SENSOR_SUBSCRIBERS; i++) {
    if (_table[i].isUsed() && now <= _table[i].expiry_timestamp) n++;
  }
  return n;
}

static float findValue(const uint8_t* buf, uint8_t len, uint8_t channel, uint8_t type) {
  uint8_t i = 0;
  while (i + 2 < len) {
    uint8_t ch = buf[i++];
    uint8_t t = buf[i++];
    uint8_t sz = LPPData::getDataSize(t);
    if (i + sz > len) break;
    if (ch == channel && t == type) {
      return LPPData::getFloat(&buf[i], sz, LPPData::getMultiplier(t), LPPData::isSigned(t));
    }
    i += sz;
  }
  return 0.0f;   // not found
}

// A GPS min_deltas entry is the same size as an LPP GPS value (9 bytes), as in simple_sensor,
// but holds a distance: an LPP_DISTANCE value (4 bytes, mm, unsigned) and 5 unused bytes.
static uint8_t watchSize(uint8_t type) {
  return LPPData::getDataSize(type);
}

static bool findGPS(const uint8_t* buf, uint8_t len, uint8_t channel, float& lat, float& lon) {
  uint8_t i = 0;
  while (i + 2 < len) {
    uint8_t ch = buf[i++];
    uint8_t t = buf[i++];
    uint8_t sz = LPPData::getDataSize(t);
    if (i + sz > len) break;
    if (ch == channel && t == LPP_GPS) {
      lat = LPPData::getFloat(&buf[i], 3, 10000, true);
      lon = LPPData::getFloat(&buf[i + 3], 3, 10000, true);
      return true;
    }
    i += sz;
  }
  return false;   // no position (eg. no fix)
}

static float distanceMeters(float lat1, float lon1, float lat2, float lon2) {
  const float deg = 0.01745329f;   // equirectangular approximation, fine for a few km
  float x = (lon2 - lon1) * deg * cosf((lat1 + lat2) * 0.5f * deg);
  float y = (lat2 - lat1) * deg;
  return sqrtf(x*x + y*y) * 6371000.0f;
}

const char* SensorSubscriptions::typeName(uint8_t t) {
  switch (t) {
    case LPP_TEMPERATURE:        return "temp";
    case LPP_RELATIVE_HUMIDITY:  return "hum";
    case LPP_VOLTAGE:            return "volt";
    case LPP_CURRENT:            return "curr";
    case LPP_BAROMETRIC_PRESSURE: return "pres";
    case LPP_LUMINOSITY:         return "lux";
    case LPP_ALTITUDE:           return "alt";
    case LPP_POWER:              return "pwr";
    case LPP_CONCENTRATION:      return "ppm";
    case LPP_PERCENTAGE:         return "pct";
    case LPP_DISTANCE:           return "dist";
    case LPP_GPS:                return "gps";
    default:                     return "lpp";
  }
}

bool SensorSubscriptions::watchEntry(const SensorSubscription& s, int idx, uint8_t& channel, uint8_t& type) {
  uint8_t i = 0;
  for (int n = 0; i + 2 < s.min_deltas_len; n++) {
    uint8_t sz = watchSize(s.min_deltas[i + 1]);
    if (i + 2 + sz > s.min_deltas_len) break;
    if (n == idx) {
      channel = s.min_deltas[i];
      type = s.min_deltas[i + 1];
      return true;
    }
    i += 2 + sz;
  }
  return false;
}

static void appendWhy(char* why, int why_size, const char* text) {
  if (why == NULL || why_size <= 0) return;
  int len = strlen(why);
  if (len > 0 && len + 2 < why_size) { why[len++] = ','; why[len++] = ' '; why[len] = 0; }   // ", " between items
  strncpy(&why[len], text, why_size - len - 1);
  why[why_size - 1] = 0;
}

bool SensorSubscriptions::checkChanged(SensorSubscription& s, const uint8_t* telem, uint8_t telem_len, bool force,
                                       char* why, int why_size, uint16_t* trig_mask) {
  if (why && why_size > 0) why[0] = 0;
  if (trig_mask) *trig_mask = 0;
  bool changed = force || !s.primed;
  if (force) appendWhy(why, why_size, "button");
  else if (!s.primed) appendWhy(why, why_size, "first");

  char item[24];
  uint8_t i = 0;
  for (int n = 0; i + 2 < s.min_deltas_len; n++) {
    uint8_t ch = s.min_deltas[i];
    uint8_t t = s.min_deltas[i + 1];
    uint8_t sz = watchSize(t);
    if (i + 2 + sz > s.min_deltas_len) break;

    bool hit = false;
    if (t == LPP_GPS) {   // moved more than N meters since the last pushed position?
      float meters = LPPData::getFloat(&s.min_deltas[i + 2], LPPData::getDataSize(LPP_DISTANCE),
                                       LPPData::getMultiplier(LPP_DISTANCE), false);
      float lat, lon;
      if (findGPS(telem, telem_len, ch, lat, lon)) {   // no position (no fix): can't tell, so no trigger
        if (!s.gps_ref_valid) {
          hit = s.primed;   // no reference yet (eg. first fix since boot)
          snprintf(item, sizeof(item), "gps%d fix", ch);
        } else {
          float d = distanceMeters(s.gps_ref_lat, s.gps_ref_lon, lat, lon);
          hit = d > meters;
          snprintf(item, sizeof(item), "gps%d %dm", ch, (int)(d + 0.5f));
        }
      }
    } else {
      float min_delta = LPPData::getFloat(&s.min_deltas[i + 2], sz, LPPData::getMultiplier(t), LPPData::isSigned(t));
      float pv = LPPData::getFloat(&s.prev_telem[i + 2], sz, LPPData::getMultiplier(t), LPPData::isSigned(t));
      float v = findValue(telem, telem_len, ch, t);
      hit = fabsf(v - pv) > min_delta;
      snprintf(item, sizeof(item), "%s%d %+.2f", typeName(t), ch, v - pv);
    }
    if (hit && s.primed && !force) {   // after 'first'/'button' the values aren't the reason, so don't list them
      appendWhy(why, why_size, item);
      if (trig_mask && n < 16) *trig_mask |= (1 << n);
    }
    if (hit) changed = true;
    i += 2 + sz;
  }
  if (changed) {   // snapshot watched values for the next cycle
    i = 0;
    while (i + 2 < s.min_deltas_len) {
      uint8_t ch = s.min_deltas[i];
      uint8_t t = s.min_deltas[i + 1];
      uint8_t sz = watchSize(t);
      if (i + 2 + sz > s.min_deltas_len) break;

      if (t == LPP_GPS) {
        float lat, lon;
        if (findGPS(telem, telem_len, ch, lat, lon)) {   // keep the old reference if this push has no position
          s.gps_ref_lat = lat; s.gps_ref_lon = lon; s.gps_ref_valid = true;
        }
      } else {
        s.prev_telem[i] = ch;
        s.prev_telem[i + 1] = t;
        LPPData::putFloat(&s.prev_telem[i + 2], findValue(telem, telem_len, ch, t), sz, LPPData::getMultiplier(t), LPPData::isSigned(t));
      }
      i += 2 + sz;
    }
    s.primed = true;
  }
  return changed;
}

#endif
