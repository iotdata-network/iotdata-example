
// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#include <cjson/cJSON.h>

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#ifndef STAT_STATIONS_MAX
#define STAT_STATIONS_MAX 128
#endif
#ifndef STAT_RING_SIZE
#define STAT_RING_SIZE 256
#endif
#ifndef STAT_MESH_PEERS_MAX
#define STAT_MESH_PEERS_MAX 16
#endif
#ifndef STAT_TOPIC_STR_MAX
#define STAT_TOPIC_STR_MAX 256
#endif
#ifndef STAT_STRING_MAX
#define STAT_STRING_MAX 2048 /* the assembled one-line stat summary */
#endif
#ifndef STAT_EMA_TIMED_TAU_SECS_DEFAULT
#define STAT_EMA_TIMED_TAU_SECS_DEFAULT 300.0f
#endif
#define STAT_WINDOW_COUNT 8
static const time_t stat_windows_secs[STAT_WINDOW_COUNT] = { 5 * 60, 15 * 60, 60 * 60, 3 * 3600, 12 * 3600, 24 * 3600, 3 * 86400, 7 * 86400 };
static const char *const stat_windows_names[STAT_WINDOW_COUNT] = { "5m", "15m", "1h", "3h", "12h", "24h", "3d", "7d" };

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

typedef struct {
    time_t time[STAT_RING_SIZE];
    uint16_t head, fill;
    uint32_t total;
} stat_ring_t;

typedef struct {
    uint16_t station;
    time_t first_seen;
    time_t last_seen;
    int8_t last_link_rssi;
    bool last_link_valid;
    int32_t link_rssi_sum;
    uint32_t link_rssi_cnt;
    uint8_t last_battery_level;
    bool last_battery_charging;
    bool last_battery_valid;
    uint32_t packet_count;
    uint64_t bytes_rx;
    uint32_t decode_errors;
    uint32_t process_errors;
    uint16_t last_sequence;
    bool last_sequence_valid;
    uint32_t stat_missed;
    uint32_t stat_mesh_unexpected;
    uint32_t variant_count[IOTDATA_VARIANT_MAPS_COUNT];
    time_t variant_last[IOTDATA_VARIANT_MAPS_COUNT];
    stat_ring_t ring;
} stat_station_t;

typedef struct {
    uint32_t packet_count;
    uint64_t bytes_rx;
    uint32_t decode_errors;
    uint32_t process_errors;
    time_t last_seen;
    stat_ring_t ring;
} stat_variant_t;

typedef struct {
    const char *name;
    const char *type;
    /* config snapshot */
    uint16_t address;
    uint8_t network;
    uint8_t channel;
    uint32_t frequency_khz;
    /* real units now, not register indices: the common driver's config speaks bytes/bps/dBm */
    uint8_t packet_size_bytes;
    uint16_t packet_rate_bps;
    uint8_t transmit_power_dbm;
    /* runtime counters */
    uint32_t rx_packets;
    uint64_t rx_bytes;
    uint32_t rx_errors;
    uint32_t rx_drops;           /* drops that cannot be attributed to a station/variant */
    uint32_t rx_mesh_unexpected; /* mesh-variant packets received while mesh is disabled */
    uint16_t rx_size_min;
    uint16_t rx_size_max;
    int16_t rssi_packet_ema;
    uint32_t rssi_packet_cnt;
    uint32_t rssi_packet_err;
    time_t rssi_packet_last_time;
    /* ring for window rates */
    stat_ring_t rx_ring;
} stat_link_t;

typedef struct {
    uint32_t rx_ok;   /* decoded and published successfully */
    uint32_t rx_drop; /* decode errors + process errors + link drops */
} stat_totals_t;

typedef struct {
    uint16_t station;
    uint16_t generation;
    uint8_t cost;
    uint8_t flags;
    time_t last_seen;
} stat_peer_t;

/* The counters the summary line reports as deltas. It prints "since the last line", so it has to
   remember what it last saw; that snapshot is state and lives with the rest of it. */
typedef struct {
    time_t when;          /* when the last line was emitted, for the per-second rates */
    stat_totals_t totals; /* rx_ok / rx_drop at that moment */
    uint32_t forwards_rx, forwards_unwrapped, duplicates, beacons_tx, acks_tx, ctrl_rx, ctrl_err;
    uint32_t send_cycles, send_entries, recv_cycles, recv_entries, injected;
    uint32_t held, released, dropped_peer; /* the election, reported as deltas like the rest */
    uint32_t req_rx, req_bad;              /* operator requests off MQTT, see stat_on_ctrl_request */
} stat_delta_t;

typedef struct {
    const char *version;
    iotdata_node_t *inode;
    time_t start_time;
    stat_link_t link;
    stat_station_t stations[STAT_STATIONS_MAX];
    int stations_count;
    stat_variant_t variants[IOTDATA_VARIANT_MAPS_COUNT];
    stat_peer_t peers[STAT_MESH_PEERS_MAX];
    int peers_count;
    char _buffer_topic[STAT_TOPIC_STR_MAX + 8];
    char _buffer_stat[STAT_STRING_MAX];
    /* OPERATOR REQUESTS ARRIVING OFF MQTT (I.32, 2026-12-08), PUSHED IN FROM ctrl RATHER THAN READ
       OUT OF IT. Every other group on the summary line is READ from a module below this one --
       stat reads mesh->stat_*, ddup->stat_*, the pool -- but ctrl is included ABOVE stat, which is
       the gateway's include order being its dependency DAG, so there is no downward edge to read
       along. ctrl calls in instead.
     *
     * WHY IT IS WORTH A FIELD. `ctrl_state_t` has counted `stat_req_rx` and `stat_req_bad` since it
     * was written, incremented on the FIRST line of the MQTT callback before any parsing -- and
     * nothing could read either but a unit test. That made one question unanswerable from outside:
     * **did the operator's request arrive at all?** During a diagnostics dump the gateway stages
     * nothing and airs nothing, and with no counter for arrivals there is no way to tell a request
     * that never reached the process from one that reached it and was starved. `mesh{ctrl=N}` does
     * NOT answer it -- that is mesh_stat_total(), control frames on the AIR, and reading it as an
     * MQTT arrival count is a mistake this entry was briefly built on. */
    uint32_t stat_req_rx, stat_req_bad;
    stat_delta_t _delta_last;  /* previous counter values, for the "since last line" deltas */
    const buffer_pool_t *pool; /* frame memory, reported so the ceiling is measured and not assumed */
} stat_state_t;

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static inline void stat_ring_add(stat_ring_t *r, time_t now) {
    r->time[r->head] = now;
    r->head = (uint16_t)((r->head + 1U) % (sizeof(r->time) / sizeof(r->time[0])));
    if (r->fill < (sizeof(r->time) / sizeof(r->time[0])))
        r->fill++;
    r->total++;
}

static inline void stat_ring_count(const stat_ring_t *r, time_t now, uint32_t counts[]) {
    for (int i = 0; i < (int)(sizeof(stat_windows_secs) / sizeof(stat_windows_secs[0])); i++)
        counts[i] = 0;
    for (uint16_t i = 0; i < r->fill; i++) {
        const time_t age = now - r->time[((unsigned)r->head + (unsigned)(sizeof(r->time) / sizeof(r->time[0])) - 1U - (unsigned)i) % (unsigned)(sizeof(r->time) / sizeof(r->time[0]))];
        for (int w = 0; w < (int)(sizeof(stat_windows_secs) / sizeof(stat_windows_secs[0])); w++)
            if (age <= stat_windows_secs[w])
                counts[w]++;
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static inline stat_station_t *stat_station_find_or_create(stat_state_t *s, uint16_t station, const time_t now) {
    int slot_oldest = 0;
    for (int i = 0; i < s->stations_count; i++) { /* the match, and the entry to recycle if there is none */
        if (s->stations[i].station == station) {
            s->stations[i].last_seen = now;
            return &s->stations[i];
        }
        if (s->stations[i].last_seen < s->stations[slot_oldest].last_seen)
            slot_oldest = i;
    }
    const int slot = (s->stations_count < (int)(sizeof(s->stations) / sizeof(s->stations[0]))) ? s->stations_count++ : slot_oldest;
    stat_station_t *e = &s->stations[slot];
    *e = (stat_station_t){ .station = station, .first_seen = now };
    return e;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* WHAT ctrl HAS SEEN ON THE REQUEST TOPIC, pushed as TOTALS rather than as increments, which is
   what every other group on this line already consumes -- stat subtracts `last` to print a delta,
   so totals are the shape it wants. It also means ONE call site instead of seventeen: `req` is
   bumped on the first line of the MQTT callback before any parsing, and `bad` in sixteen separate
   rejection arms, and pushing increments would have meant touching all of them and getting one
   wrong eventually.

   ARRIVALS ARE THE POINT. Counting only what was understood cannot distinguish "the operator's
   request never reached this process" from "it reached it and nothing came of it" -- and during a
   diagnostics dump that is the entire question (I.32). */
void stat_set_ctrl_counts(stat_state_t *s, const uint32_t req_rx, const uint32_t req_bad) {
    if (!s)
        return;
    s->stat_req_rx = req_rx;
    s->stat_req_bad = req_bad;
}

void stat_on_link_rx_packet(stat_state_t *s, uint16_t length) {
    s->link.rx_packets++;
    s->link.rx_bytes += (uint64_t)length;
    if (s->link.rx_size_min == 0 || length < s->link.rx_size_min)
        s->link.rx_size_min = length;
    if (length > s->link.rx_size_max)
        s->link.rx_size_max = length;
    stat_ring_add(&s->link.rx_ring, hw_clock());
}
void stat_on_link_rx_error(stat_state_t *s) {
    s->link.rx_errors++;
}
void stat_on_link_rx_drop(stat_state_t *s) {
    s->link.rx_drops++;
}
void stat_on_link_rx_mesh_unexpected(stat_state_t *s, uint16_t station) {
    s->link.rx_mesh_unexpected++;
    stat_station_find_or_create(s, station, hw_clock())->stat_mesh_unexpected++;
}
void stat_on_link_rssi_packet(stat_state_t *s, int dbm) {
    ema_update_timed((int16_t)dbm, &s->link.rssi_packet_ema, &s->link.rssi_packet_cnt, &s->link.rssi_packet_last_time, hw_clock(), STAT_EMA_TIMED_TAU_SECS_DEFAULT);
}
void stat_on_link_rssi_packet_error(stat_state_t *s) {
    s->link.rssi_packet_err++;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_get_totals(const stat_state_t *s, stat_totals_t *out) {
    out->rx_ok = 0;
    out->rx_drop = s->link.rx_drops;
    for (int v = 0; v < (int)(sizeof(s->variants) / sizeof(s->variants[0])); v++) {
        const stat_variant_t *const e = &s->variants[v];
        out->rx_ok += (e->packet_count >= e->process_errors) ? (e->packet_count - e->process_errors) : 0;
        out->rx_drop += e->decode_errors + e->process_errors;
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_on_packet_decoded(stat_state_t *s, uint16_t station, uint16_t sequence, uint8_t variant_id, uint16_t length, iotdata_decoder_t *dec) {
    const time_t now = hw_clock();
    stat_station_t *st = stat_station_find_or_create(s, station, now);
    st->packet_count++;
    st->bytes_rx += (uint64_t)length;
    if (st->last_sequence_valid) {
        const unsigned int diff = ((unsigned int)sequence - (unsigned int)st->last_sequence) & 0xFFFFU;
        if (diff > 1U && diff < 1024U) /* cap absurd gaps (restart/wrap noise) */
            st->stat_missed += (diff - 1U);
    }
    st->last_sequence = sequence;
    st->last_sequence_valid = true;
    if (variant_id < (int)(sizeof(s->variants) / sizeof(s->variants[0]))) {
        st->variant_count[variant_id]++;
        st->variant_last[variant_id] = now;
        stat_variant_t *const e = &s->variants[variant_id];
        e->packet_count++;
        e->bytes_rx += (uint64_t)length;
        e->last_seen = now;
        stat_ring_add(&e->ring, now);
    }
    stat_ring_add(&st->ring, now);
#if defined(IOTDATA_ENABLE_BATTERY)
    if (dec) {
        uint8_t level_percent;
        bool charging;
        if (iotdata_decode_battery(dec, &level_percent, &charging) == IOTDATA_OK) {
            st->last_battery_level = level_percent;
            st->last_battery_charging = charging;
            st->last_battery_valid = true;
        }
    }
#endif
#if defined(IOTDATA_ENABLE_LINK)
    if (dec) {
        int8_t rssi_dbm;
        if (iotdata_decode_link(dec, &rssi_dbm, NULL) == IOTDATA_OK) {
            st->last_link_rssi = rssi_dbm;
            st->last_link_valid = true;
            st->link_rssi_sum += (int32_t)rssi_dbm;
            st->link_rssi_cnt++;
        }
    }
#endif
    (void)dec;
}

void stat_on_packet_decode_error(stat_state_t *s, uint16_t station, uint8_t variant_id) {
    stat_station_find_or_create(s, station, hw_clock())->decode_errors++;
    if (variant_id < (int)(sizeof(s->variants) / sizeof(s->variants[0])))
        (&s->variants[variant_id])->decode_errors++;
}

void stat_on_packet_process_error(stat_state_t *s, uint16_t station, uint8_t variant_id) {
    stat_station_find_or_create(s, station, hw_clock())->process_errors++;
    if (variant_id < (int)(sizeof(s->variants) / sizeof(s->variants[0])))
        (&s->variants[variant_id])->process_errors++;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_on_peer(stat_state_t *s, uint16_t station, uint16_t generation, uint8_t cost, uint8_t flags) {
    int slot = -1, slot_oldest = 0;
    for (int i = 0; i < s->peers_count; i++) { /* the match, and the entry to recycle if there is none */
        if (s->peers[i].station == station) {
            slot = i;
            break;
        }
        if (s->peers[i].last_seen < s->peers[slot_oldest].last_seen)
            slot_oldest = i;
    }
    if (slot < 0)
        slot = (s->peers_count < (int)(sizeof(s->peers) / sizeof(s->peers[0]))) ? s->peers_count++ : slot_oldest;
    stat_peer_t *const e = &s->peers[slot];
    *e = (stat_peer_t){ .station = station, .generation = generation, .cost = cost, .flags = flags, .last_seen = hw_clock() };
}

bool stat_mesh_peer_remove(stat_state_t *const s, const uint16_t station) {
    for (int i = 0; i < s->peers_count; i++)
        if (s->peers[i].station == station) {
            s->peers[i] = s->peers[s->peers_count - 1];
            s->peers_count--;
            return true;
        }
    return false;
}

void stat_mesh_peers_clear(stat_state_t *const s) {
    s->peers_count = 0;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static cJSON *stat_json_windows(const stat_ring_t *const r, const time_t now) {
    uint32_t counts[STAT_WINDOW_COUNT];
    stat_ring_count(r, now, counts);
    cJSON *o = cJSON_CreateObject();
    for (int i = 0; i < (int)(sizeof(counts) / sizeof(counts[0])); i++)
        cJSON_AddNumberToObject(o, stat_windows_names[i], (double)counts[i]);
    return o;
}

cJSON *stat_build_links_json(const stat_state_t *const s, const time_t now, const mesh_state_t *const mesh) {
    cJSON *root = cJSON_CreateArray();
    cJSON *links = root;
    {
        cJSON *link = cJSON_CreateObject();
        cJSON_AddStringToObject(link, "name", s->link.name ? s->link.name : "");
        cJSON_AddStringToObject(link, "type", s->link.type ? s->link.type : "");
        cJSON *config = cJSON_AddObjectToObject(link, "config");
        cJSON_AddNumberToObject(config, "e22_address", (double)s->link.address);
        cJSON_AddNumberToObject(config, "e22_network", (double)s->link.network);
        cJSON_AddNumberToObject(config, "channel", (double)s->link.channel);
        cJSON_AddNumberToObject(config, "frequency_khz", (double)s->link.frequency_khz);
        cJSON_AddNumberToObject(config, "packet_size_bytes", (double)s->link.packet_size_bytes);
        cJSON_AddNumberToObject(config, "packet_rate_bps", (double)s->link.packet_rate_bps);
        cJSON_AddNumberToObject(config, "transmit_power_dbm", (double)s->link.transmit_power_dbm);
        cJSON *rssi = cJSON_AddObjectToObject(link, "rssi");
        cJSON_AddNumberToObject(rssi, "packet_dbm", (double)s->link.rssi_packet_ema);
        cJSON_AddNumberToObject(rssi, "packet_samples", (double)s->link.rssi_packet_cnt);
        cJSON_AddNumberToObject(rssi, "packet_errors", (double)s->link.rssi_packet_err);
        cJSON *rx = cJSON_AddObjectToObject(link, "rx");
        cJSON_AddNumberToObject(rx, "packets", (double)s->link.rx_packets);
        cJSON_AddNumberToObject(rx, "bytes", (double)s->link.rx_bytes);
        cJSON_AddNumberToObject(rx, "errors", (double)s->link.rx_errors);
        cJSON_AddNumberToObject(rx, "drops", (double)s->link.rx_drops);
        cJSON_AddNumberToObject(rx, "mesh_unexpected", (double)s->link.rx_mesh_unexpected);
        cJSON_AddNumberToObject(rx, "size_min", (double)s->link.rx_size_min);
        cJSON_AddNumberToObject(rx, "size_max", (double)s->link.rx_size_max);
        cJSON_AddNumberToObject(rx, "size_mean", s->link.rx_packets > 0 ? (double)s->link.rx_bytes / (double)s->link.rx_packets : 0.0);
        cJSON_AddItemToObject(rx, "windows", stat_json_windows(&s->link.rx_ring, now));
        cJSON *tx = cJSON_AddObjectToObject(link, "tx");
        cJSON_AddNumberToObject(tx, "packets", (double)(mesh ? (mesh->stat_beacons_tx + mesh->stat_acks_tx) : 0));
        cJSON_AddNumberToObject(tx, "bytes", (double)(mesh ? mesh->stat_bytes_tx : 0));
        cJSON_AddNumberToObject(tx, "errors", (double)(mesh ? mesh->stat_errors_tx : 0));
        cJSON_AddItemToArray(links, link);
    }
    return root;
}

void stat_build_stations_json(cJSON *const dest, const stat_state_t *const s, const time_t now, const mesh_state_t *const mesh, const ddup_state_t *const ddup) {
    cJSON *const root = dest;
    cJSON *arr = cJSON_AddArrayToObject(root, "stations");
    /* by station id: a station keeps its line between two snapshots (iotdata_node_utils.h) */
    iotdata_node_order_t ord[sizeof(s->stations) / sizeof(s->stations[0])];
    int ordered = 0;
    for (int i = 0; i < s->stations_count; i++)
        ordered = iotdata_node_order_insert(ord, ordered, (int)(sizeof(ord) / sizeof(ord[0])), s->stations[i].station, (uint16_t)i);
    for (int k = 0; k < ordered; k++) {
        const stat_station_t *st = &s->stations[ord[k].slot];
        cJSON *o = cJSON_CreateObject();
        if (o) {
            cJSON_AddNumberToObject(o, "station", (double)st->station);
            cJSON_AddNumberToObject(o, "first_seen", (double)st->first_seen);
            cJSON_AddNumberToObject(o, "last_seen", (double)st->last_seen);
            if (st->last_seen != 0)
                cJSON_AddNumberToObject(o, "age_secs", (double)(now - st->last_seen));
            cJSON_AddNumberToObject(o, "packets", (double)st->packet_count);
            cJSON_AddNumberToObject(o, "bytes", (double)st->bytes_rx);
            cJSON_AddNumberToObject(o, "missed", (double)st->stat_missed);
            cJSON_AddNumberToObject(o, "mesh_unexpected", (double)st->stat_mesh_unexpected);
            cJSON_AddNumberToObject(o, "decode_errors", (double)st->decode_errors);
            cJSON_AddNumberToObject(o, "process_errors", (double)st->process_errors);
            if (st->last_link_valid)
                cJSON_AddNumberToObject(o, "link_rssi", (double)st->last_link_rssi);
            if (st->link_rssi_cnt > 0)
                cJSON_AddNumberToObject(o, "link_rssi_avg", (double)st->link_rssi_sum / (double)st->link_rssi_cnt);
            if (st->last_battery_valid) {
                cJSON *bat = cJSON_AddObjectToObject(o, "battery");
                cJSON_AddNumberToObject(bat, "level", (double)st->last_battery_level);
                cJSON_AddBoolToObject(bat, "charging", st->last_battery_charging);
            }
            cJSON *vs = cJSON_AddObjectToObject(o, "variants");
            for (int v = 0; v < (int)(sizeof(st->variant_count) / sizeof(st->variant_count[0])); v++)
                if (st->variant_count[v] > 0) {
                    const iotdata_variant_def_t *vdef = iotdata_get_variant((uint8_t)v);
                    cJSON *vo = cJSON_AddObjectToObject(vs, vdef ? vdef->name : "?");
                    cJSON_AddNumberToObject(vo, "count", (double)st->variant_count[v]);
                    cJSON_AddNumberToObject(vo, "last_seen", (double)st->variant_last[v]);
                }
            cJSON_AddItemToObject(o, "windows", stat_json_windows(&st->ring, now));
            cJSON_AddItemToArray(arr, o);
        }
    }
    if (mesh) {
        cJSON *m = cJSON_AddObjectToObject(root, "mesh");
        cJSON_AddBoolToObject(m, "enabled", mesh->enabled);
        cJSON_AddNumberToObject(m, "station", (double)iotdata_node_station(mesh->inode));
        /* per frame type: only types actually seen are emitted, so the object stays small on a
           quiet link but gains a key the first time a new type appears */
        cJSON *const frames = cJSON_AddObjectToObject(m, "frames");
        if (frames)
            for (unsigned t = 0; t < (int)(sizeof(mesh->ctrl) / sizeof(mesh->ctrl[0])); t++) {
                const mesh_ctrl_stat_t *const c = &mesh->ctrl[t];
                if (c->rx > 0 || c->err > 0) {
                    cJSON *const ft = cJSON_AddObjectToObject(frames, iotdata_mesh_ctrl_name((uint8_t)t));
                    if (ft) {
                        cJSON_AddNumberToObject(ft, "packets", (double)c->rx);
                        cJSON_AddNumberToObject(ft, "errors", (double)c->err);
                        cJSON_AddNumberToObject(ft, "bytes", (double)c->bytes);
                    }
                }
            }
        cJSON_AddNumberToObject(m, "rx_packets", (double)mesh_stat_total(mesh, false));
        cJSON_AddNumberToObject(m, "rx_errors", (double)mesh_stat_total(mesh, true));
        cJSON_AddNumberToObject(m, "rx_runts", (double)mesh->stat_ctrl_runt);
        cJSON_AddNumberToObject(m, "forwards_unwrapped", (double)mesh->stat_forwards_unwrapped);
        cJSON_AddNumberToObject(m, "duplicates", (double)mesh->stat_duplicates);
        cJSON_AddNumberToObject(m, "beacons_tx", (double)mesh->stat_beacons_tx);
        cJSON_AddNumberToObject(m, "acks_tx", (double)mesh->stat_acks_tx);
        cJSON_AddNumberToObject(m, "acks_direct", (double)mesh->stat_acks_direct);
        cJSON_AddNumberToObject(m, "acks_direct_yielded", (double)mesh->stat_acks_direct_yielded);
        cJSON_AddNumberToObject(m, "acks_direct_dropped", (double)mesh->stat_acks_direct_dropped);
        cJSON_AddNumberToObject(m, "tx_errors", (double)mesh->stat_errors_tx);
        cJSON_AddNumberToObject(m, "tx_bytes", (double)mesh->stat_bytes_tx);
        cJSON *peers = cJSON_AddArrayToObject(m, "peers");
        /* by station id, as everywhere else (iotdata_node_utils.h) */
        iotdata_node_order_t ord_peer[sizeof(s->peers) / sizeof(s->peers[0])];
        int ordered_peer = 0;
        for (int i = 0; i < s->peers_count; i++)
            ordered_peer = iotdata_node_order_insert(ord_peer, ordered_peer, (int)(sizeof(ord_peer) / sizeof(ord_peer[0])), s->peers[i].station, (uint16_t)i);
        for (int k = 0; k < ordered_peer; k++) {
            const stat_peer_t *const e = &s->peers[ord_peer[k].slot];
            cJSON *p = cJSON_CreateObject();
            cJSON_AddNumberToObject(p, "station", (double)e->station);
            cJSON_AddNumberToObject(p, "generation", (double)e->generation);
            cJSON_AddNumberToObject(p, "cost", (double)e->cost);
            cJSON_AddNumberToObject(p, "flags", (double)e->flags);
            cJSON_AddNumberToObject(p, "last_seen", (double)e->last_seen);
            cJSON_AddNumberToObject(p, "age_secs", (double)(now - e->last_seen));
            cJSON_AddItemToArray(peers, p);
        }
    }
    if (ddup) {
        cJSON *d = cJSON_AddObjectToObject(root, "ddup");
        cJSON_AddBoolToObject(d, "enabled", ddup->enabled);
        cJSON_AddNumberToObject(d, "peers", (double)ddup->peers_count);
        cJSON_AddNumberToObject(d, "peers_resolved", (double)ddup->stat_peers_resolved);
        cJSON_AddNumberToObject(d, "peers_unresolved", (double)ddup->stat_peers_unresolved);
        cJSON_AddNumberToObject(d, "send_cycles", (double)ddup->stat_send_cycles);
        cJSON_AddNumberToObject(d, "send_entries", (double)ddup->stat_send_entries);
        cJSON_AddNumberToObject(d, "send_errors", (double)ddup->stat_send_errors);
        cJSON_AddNumberToObject(d, "recv_cycles", (double)ddup->stat_recv_cycles);
        cJSON_AddNumberToObject(d, "recv_entries", (double)ddup->stat_recv_entries);
        cJSON_AddNumberToObject(d, "recv_errors", (double)ddup->stat_recv_errors);
        cJSON_AddNumberToObject(d, "injected", (double)ddup->stat_injected);
        cJSON_AddNumberToObject(d, "pending_overflow", (double)ddup->stat_pending_overflow);
        /*
         * THE ELECTION, which the counters above say nothing about. `duplicates` is what the ring
         * killed -- copies that arrived LATER. Everything below is the other kind: copies that
         * arrived at the SAME INSTANT on two gateways, which only the hold-and-elect can separate.
         *
         * held/released/dropped_peer is the whole story of it. A site where dropped_peer stays zero
         * while held climbs is a site whose peers are not answering; hold_overflow is the queue
         * giving up and publishing un-held, which is a degrade rather than a loss but wants seeing.
         *
         * The hold is TUNED, so the three rails are reported together: the dynamic value sits
         * between the floor and the configured ceiling, and claim_latency is the measurement that
         * moves it. A dynamic hold pinned at the ceiling with few samples means it has not learned
         * yet; pinned at the ceiling with many means the peers really are that slow.
         */
        cJSON_AddNumberToObject(d, "duplicates", (double)ddup->stat_duplicates);
        cJSON_AddNumberToObject(d, "held", (double)ddup->stat_held);
        cJSON_AddNumberToObject(d, "released", (double)ddup->stat_released);
        cJSON_AddNumberToObject(d, "dropped_peer", (double)ddup->stat_dropped_peer);
        cJSON_AddNumberToObject(d, "hold_overflow", (double)ddup->stat_hold_overflow);
        cJSON_AddNumberToObject(d, "hold_ms", (double)ddup->hold_ms);                 /* the configured ceiling */
        cJSON_AddNumberToObject(d, "hold_ms_floor", (double)DDUP_HOLD_FLOOR_MS);      /* the floor it never goes under */
        cJSON_AddNumberToObject(d, "hold_ms_dynamic", (double)ddup->hold_ms_dynamic); /* what it is actually using */
        cJSON *cl = cJSON_AddObjectToObject(d, "claim_latency_ms");
        cJSON_AddNumberToObject(cl, "avg", ddup->claim_latency_count ? (double)ddup->claim_latency_sum_ms / (double)ddup->claim_latency_count : 0.0);
        cJSON_AddNumberToObject(cl, "max", (double)ddup->claim_latency_max_ms);
        cJSON_AddNumberToObject(cl, "samples", (double)ddup->claim_latency_count);
        /* the auto-peer channel: expired is a peer whose presence stopped advancing (its box or its
           bridge died where the last will could not reach us), id_clash is two gateways sharing an
           id -- which breaks the election outright, since neither can be the lower */
        cJSON_AddNumberToObject(d, "peers_expired", (double)ddup->stat_peers_expired);
        cJSON_AddNumberToObject(d, "id_clash", (double)ddup->stat_id_clash);
        cJSON_AddNumberToObject(d, "recv_unknown", (double)ddup->stat_recv_unknown);
    }
}

cJSON *stat_build_variants_json(const stat_state_t *const s, const time_t now) {
    cJSON *root = cJSON_CreateArray(), *arr = root;
    for (int v = 0; v < (int)(sizeof(s->variants) / sizeof(s->variants[0])); v++) {
        const stat_variant_t *const e = &s->variants[v];
        if (e->packet_count > 0 || e->decode_errors > 0 || e->process_errors > 0) {
            const iotdata_variant_def_t *vdef = iotdata_get_variant((uint8_t)v);
            cJSON *o = cJSON_CreateObject();
            if (o) {
                cJSON_AddNumberToObject(o, "id", (double)v);
                cJSON_AddStringToObject(o, "name", vdef ? vdef->name : "");
                cJSON_AddNumberToObject(o, "packets", (double)e->packet_count);
                cJSON_AddNumberToObject(o, "bytes", (double)e->bytes_rx);
                cJSON_AddNumberToObject(o, "decode_errors", (double)e->decode_errors);
                cJSON_AddNumberToObject(o, "process_errors", (double)e->process_errors);
                cJSON_AddNumberToObject(o, "last_seen", (double)e->last_seen);
                if (e->last_seen != 0)
                    cJSON_AddNumberToObject(o, "age_secs", (double)(now - e->last_seen));
                cJSON_AddItemToObject(o, "windows", stat_json_windows(&e->ring, now));
                cJSON_AddItemToArray(arr, o);
            }
        }
    }
    return root;
}

cJSON *stat_build_mqtt_json(__attribute__((unused)) const stat_state_t *const s, __attribute__((unused)) const time_t now) {
    cJSON *root = cJSON_CreateObject();
    if (root) {
        const mqtt_stats_t *const stats = mqtt_stats();
        cJSON_AddBoolToObject(root, "connected", mqtt_is_connected());
        cJSON_AddNumberToObject(root, "connected_since", (double)stats->last_connect_time);
        cJSON_AddNumberToObject(root, "connects", (double)stats->connects);
        cJSON_AddNumberToObject(root, "disconnects", (double)stats->disconnects);
        cJSON_AddNumberToObject(root, "reconnects", (double)stats->reconnects);
        cJSON_AddNumberToObject(root, "published", (double)stats->publishes);
        cJSON_AddNumberToObject(root, "published_bytes", (double)stats->publish_bytes);
        cJSON_AddNumberToObject(root, "published_errors", (double)stats->publish_errors);
    }
    return root;
}

cJSON *stat_build_stat_json(const stat_state_t *const s, const mesh_state_t *const mesh, const ddup_state_t *const ddup) {
    const time_t now = hw_clock();
    cJSON *root = cJSON_CreateObject();
    if (root) {
        cJSON_AddNumberToObject(root, "station", (double)iotdata_node_station(s->inode));
        cJSON_AddStringToObject(root, "version", s->version ? s->version : "");
        cJSON_AddNumberToObject(root, "time", (double)now);
        cJSON_AddNumberToObject(root, "uptime_secs", (double)(now - s->start_time));
        cJSON_AddItemToObject(root, "links", stat_build_links_json(s, now, mesh));
        stat_build_stations_json(root, s, now, mesh, ddup); /* adds `stations`, `mesh`, `ddup` */
        cJSON_AddItemToObject(root, "variants", stat_build_variants_json(s, now));
        cJSON_AddItemToObject(root, "mqtt", stat_build_mqtt_json(s, now));
        if (s->pool) {
            cJSON *b = cJSON_CreateObject();
            if (b) {
                cJSON_AddNumberToObject(b, "total", (double)buffer_pool_total(s->pool));
                cJSON_AddNumberToObject(b, "used", (double)buffer_pool_used(s->pool));
                cJSON_AddNumberToObject(b, "high_water", (double)buffer_pool_high_water(s->pool));
                cJSON_AddNumberToObject(b, "acquires", (double)buffer_pool_acquires(s->pool));
                cJSON_AddNumberToObject(b, "failures", (double)buffer_pool_fails(s->pool));
                cJSON_AddItemToObject(root, "buffers", b);
            }
        }
    }
    return root;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

const char *stat_build_stat_string(char *const buf, const size_t size, stat_state_t *const s, const mesh_state_t *const mesh, const ddup_state_t *const ddup) {
    size_t off = 0;
    int n;
#define STAT_APPEND(...) \
    do { \
        n = snprintf(buf + off, size - off, __VA_ARGS__); \
        if (n > 0) { \
            off += (size_t)n; \
            if (off >= size) \
                off = size - 1; \
        } \
    } while (0)

    const time_t now = hw_clock();
    stat_delta_t *const last = &s->_delta_last;
    stat_totals_t cur_totals;
    stat_get_totals(s, &cur_totals);
    const uint32_t period_stat = (last->when > 0 && now > last->when) ? (uint32_t)(now - last->when) : 1U;
    const uint32_t delta_okay = (last->when > 0) ? (cur_totals.rx_ok - last->totals.rx_ok) : 0U;
    const uint32_t delta_drop = (last->when > 0) ? (cur_totals.rx_drop - last->totals.rx_drop) : 0U;
    last->totals = cur_totals;
    last->when = now;
    const uint32_t rate_okay = (delta_okay * 6000U) / period_stat, rate_drop = (delta_drop * 6000U) / period_stat;
    STAT_APPEND("packets{okay=%" PRIu32 " (%" PRIu32 ".%02" PRIu32 "/min), drop=%" PRIu32 " (%" PRIu32 ".%02" PRIu32 "/min)}", delta_okay, rate_okay / 100, rate_okay % 100, delta_drop, rate_drop / 100, rate_drop % 100);
    if (s->link.rssi_packet_cnt > 0) {
        STAT_APPEND(", rssi{");
        if (s->link.rssi_packet_cnt > 0)
            STAT_APPEND("packet=%d dBm (%" PRIu32 ")", s->link.rssi_packet_ema, s->link.rssi_packet_cnt);
        STAT_APPEND("}");
    }
    if (mesh && mesh->enabled) {
        const uint32_t ctrl_rx = mesh_stat_total(mesh, false), ctrl_err = mesh_stat_total(mesh, true);
        STAT_APPEND(", mesh{fwd=%" PRIu32 ", unwrap=%" PRIu32 ", ddup=%" PRIu32 ", beacons=%" PRIu32 ", acks=%" PRIu32 ", ctrl=%" PRIu32 ", err=%" PRIu32 "}", mesh->ctrl[IOTDATA_MESH_CTRL_FORWARD].rx - last->forwards_rx,
                    mesh->stat_forwards_unwrapped - last->forwards_unwrapped, mesh->stat_duplicates - last->duplicates, mesh->stat_beacons_tx - last->beacons_tx, mesh->stat_acks_tx - last->acks_tx, ctrl_rx - last->ctrl_rx,
                    ctrl_err - last->ctrl_err);
        last->forwards_rx = mesh->ctrl[IOTDATA_MESH_CTRL_FORWARD].rx;
        last->ctrl_err = ctrl_err;
        last->forwards_unwrapped = mesh->stat_forwards_unwrapped;
        last->duplicates = mesh->stat_duplicates;
        last->beacons_tx = mesh->stat_beacons_tx;
        last->acks_tx = mesh->stat_acks_tx;
        last->ctrl_rx = ctrl_rx;
    }
    if (ddup && ddup->enabled) {
        /* held/won/lost are the election in three numbers, and they are DELTAS like everything else
           on this line. hold is dynamic/ceiling, claim is avg/max over n samples -- the measurement
           that moves the dynamic one, so the two are only readable together. */
        const uint32_t cl_avg = ddup->claim_latency_count ? (uint32_t)(ddup->claim_latency_sum_ms / ddup->claim_latency_count) : 0;
        STAT_APPEND(", ddup{sends=%" PRIu32 "/%" PRIu32 ", recvs=%" PRIu32 "/%" PRIu32 ", injected=%" PRIu32 ", held=%" PRIu32 ", won=%" PRIu32 ", lost=%" PRIu32 ", hold=%" PRIu32 "/%" PRIu32 "ms, claim=%" PRIu32 "/%" PRIu32 "ms(n%" PRIu32
                    ")}",
                    ddup->stat_send_cycles - last->send_cycles, ddup->stat_send_entries - last->send_entries, ddup->stat_recv_cycles - last->recv_cycles, ddup->stat_recv_entries - last->recv_entries, ddup->stat_injected - last->injected,
                    ddup->stat_held - last->held, ddup->stat_released - last->released, ddup->stat_dropped_peer - last->dropped_peer, ddup->hold_ms_dynamic, ddup->hold_ms, cl_avg, ddup->claim_latency_max_ms, ddup->claim_latency_count);
        last->held = ddup->stat_held;
        last->released = ddup->stat_released;
        last->dropped_peer = ddup->stat_dropped_peer;
        last->send_cycles = ddup->stat_send_cycles;
        last->send_entries = ddup->stat_send_entries;
        last->recv_cycles = ddup->stat_recv_cycles;
        last->recv_entries = ddup->stat_recv_entries;
        last->injected = ddup->stat_injected;
    }
    STAT_APPEND(", mqtt{%s, disconnects=%" PRIu32 "}", mqtt_is_connected() ? "up" : "down", mqtt_stats()->disconnects);
    /* BESIDE mqtt{}, BECAUSE THAT IS THE QUESTION IT ANSWERS: the link is up, but is anything
       coming in on it? Deltas like every other group, so a line reads "this minute". */
    STAT_APPEND(", ctrl{req=%" PRIu32 ", bad=%" PRIu32 "}", s->stat_req_rx - last->req_rx, s->stat_req_bad - last->req_bad);
    last->req_rx = s->stat_req_rx;
    last->req_bad = s->stat_req_bad;
    if (s->pool)
        STAT_APPEND(", buffers{%u/%u, hi=%u, fail=%" PRIu32 "}", (unsigned)buffer_pool_used(s->pool), (unsigned)buffer_pool_total(s->pool), (unsigned)buffer_pool_high_water(s->pool), buffer_pool_fails(s->pool));
#undef STAT_APPEND
    return buf;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_publish(stat_state_t *const s, const mesh_state_t *const mesh, const ddup_state_t *const ddup) {
    if (!mqtt_is_connected())
        return;
    cJSON *root = stat_build_stat_json(s, mesh, ddup);
    if (root) {
        char *json = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);
        if (json) {
            const char *const mqtt_topic = iotdata_node_config_string(STAT_PUBLISH_MQTT_TOPIC_PREFIX);
            (void)mqtt_send(snprintf_inline(s->_buffer_topic, sizeof(s->_buffer_topic), "%s%sgateway/%03" PRIX16, mqtt_topic, (mqtt_topic[0] != '\0' && mqtt_topic[strlen(mqtt_topic) - 1] == '/') ? "" : "/", iotdata_node_station(s->inode)),
                            json, (int)strlen(json));
            free(json);
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_display(stat_state_t *const s, const mesh_state_t *const mesh, const ddup_state_t *const ddup) {
    PRINTF_INFO("stat: %s\n", stat_build_stat_string(s->_buffer_stat, sizeof(s->_buffer_stat), s, mesh, ddup));
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

bool stat_begin(stat_state_t *const s, __attribute__((unused)) const char *topic_prefix, iotdata_node_t *const inode, const char *const version, const lora_config_t *const lora_config, const buffer_pool_t *const pool) {
    assert(topic_prefix && version && lora_config);

    s->pool = pool;
    s->version = version;
    s->inode = inode;
    s->start_time = hw_clock();
    s->link.name = "e22-900t22";
    s->link.type = "lora";
    s->link.address = lora_config->e22_address;
    s->link.network = lora_config->e22_network;
    s->link.channel = lora_config->channel;
    s->link.frequency_khz = 850125U + (uint32_t)lora_config->channel * 1000U;
    s->link.packet_size_bytes = lora_config->packet_size;
    s->link.packet_rate_bps = lora_config->air_data_rate;
    s->link.transmit_power_dbm = lora_config->transmit_power;

    PRINTF_INFO("stat: started (gateway=%03" PRIX16 ", link=%s, channel=%" PRIu8 ", freq=%" PRIu32 " kHz)\n", iotdata_node_station(s->inode), s->link.name, s->link.channel, s->link.frequency_khz);

    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void stat_end(__attribute__((unused)) stat_state_t *s) {
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------
