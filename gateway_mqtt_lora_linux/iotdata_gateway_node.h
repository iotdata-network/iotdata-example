
// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

typedef bool (*node_tx_handler_t)(const uint8_t *packet, const int length);
/* HOW MANY BYTES WILL ACTUALLY GO OUT (I.21, 2026-12-07), beside `tx` because it is a property of
   the thing about to send. An ACCESSOR and not a number, for the reason a settings row was rejected:
   a payload may be smaller for dynamic reasons, so a stored copy would be a stale copy of a runtime
   fact. Absent means "the buffer is the only limit", which is what this layer assumed before it
   could ask. See the same typedef in the relay's layer, which carries the full argument. */
typedef size_t (*node_room_handler_t)(void);

/* A CONTROL key this layer does not know, offered to the application. Mesh management (peers,
   filters, the station table) belongs to the app, not the node protocol -- and a gateway takes
   part in the mesh exactly as a relay does, so it answers the same keys the same way. */
/* An app command, already split into its subject and action by the dispatcher. Answers with one of
   the three in iotdata_node_control.h: UNKNOWN counts the key as unknown, REFUSED means it is ours
   and we declined on the condition named in `*reason`. See WHAT HAPPENED TO IT there. */
typedef iotdata_node_control_result_t (*node_control_handler_t)(uint8_t subject, uint8_t action, const uint8_t *args, uint8_t arglen, const char **reason);
/* A CONTENT TLV that arrived for us. A CALLBACK AND NOT A CALL, because the offers table lives one
   tier ABOVE this header -- iotdata_gateway_node_content.h depends on this and not the other way
   round -- and the include order IS the dependency DAG. Members point down; an upward edge is a
   callback. See THE HEADER TIERS in iotdata_gateway.c. */
typedef void (*node_content_handler_t)(const uint8_t *val, uint8_t vlen, uint32_t now_ms);
/* A CONTENT TLV ON AN UPLINK, which is a different question from the one above and needs one more
   thing to answer it: WHO SENT IT. A down frame's station field is the target and carries nobody's
   return address, so the handler above cannot be reused -- a RANGES request is an ordinary uplink
   (NOTES_CONTENT §10) and the answer goes back to the station we overheard asking. Returns true if
   it answered, which is counted rather than acted on. */
typedef bool (*node_content_request_fn)(uint16_t from, const uint8_t *val, uint8_t vlen, uint32_t now_ms);
/* THE CONTENT INVENTORY, which only the content module can answer: it spans the store and the
   offers, and nothing else can see both. Returns the value length, or -1 for a scope it cannot
   serve. It reads its own clock, as the table callbacks do, because the build seam carries none. */
typedef int (*node_inventory_fn)(uint8_t *buf, size_t size, const uint8_t *sel, uint8_t sellen, iotdata_node_partial_t *p);
/* AND THE VOLUME, which is the same module's other answer: STATUS's content group since the
   per-object table went (§15). Same owner, same attach, different question -- how much is here,
   rather than which objects. The type is the platform's, because STATUS owns the struct. */
typedef iotdata_node_status_content_fn node_content_status_fn;

/* Filled on demand: how this station sees the mesh it is part of. */
typedef void (*node_status_mesh_handler_t)(iotdata_node_status_mesh_t *out);

/* The mesh tables the app keeps. Two calls because a report states the whole table's size before
   listing rows, so the count must be known before the first row is written. */
/* A table is named by its STATUS ENTRY key (STATIONS_ENTRY, FILTERS_ENTRY, MESH_PEERS_ENTRY),
   not by a TLV type -- there are no table types any more. */
typedef uint8_t (*node_table_count_handler_t)(uint8_t entry);
typedef bool (*node_table_row_handler_t)(uint8_t entry, uint8_t index, uint8_t *out_row);

typedef struct {
    iotdata_node_t *inode;

    /* WHEN ANYTHING IS REPORTED is not kept here any more: the schedule lives in the settings block
       and is driven by iotdata_node_schedule_* over the inode. This struct held a parallel copy of
       it -- a cadence array, a stamp array, a primed array and a startup bitmap -- which answered
       the same question a second time and could answer it differently. */
    bool schedule_begun;

    /* what we report ON: borrowed, not owned */
    const iotdata_node_version_caps_t *caps;
    bool reboot_requested; /* a REBOOT arrived: the loop stops and the supervisor restarts us */

    /* how we answer */
    node_tx_handler_t tx; /* radio */
    /* Optional: what that radio will take, see node_room_handler_t. The comment is ABOVE the line
       rather than trailing it because clang-format aligns trailing comments across a run of
       declarations: a trailing one here is long enough to move that column and so to reformat the
       neighbours, which puts unrelated lines in the diff. Measured, not assumed -- trailing cost
       three reformatted lines in this block. */
    node_room_handler_t room;
    node_control_handler_t control;
    node_content_handler_t content;          /* NULL on a build with no offers table: the TLV is then counted unknown */
    node_content_request_fn content_request; /* and a CONTENT TLV heard on an UPLINK, which may be a request for bytes */
    node_inventory_fn inventory;             /* and the other direction: what we HAVE, when asked */
    node_content_status_fn content_status;   /* the volume of it, for every STATUS report */
    /* WHAT WE HAVE ALREADY ACTED ON, including our own originations -- which is what lets a
       gateway act on a BROADCAST at all. See iotdata_node_down.h. */
    iotdata_node_down_acted_t acted;
    node_status_mesh_handler_t status_mesh;
    node_table_count_handler_t table_count;
    node_table_row_handler_t table_row;
    /* the keys `control` handles, so the CONTROL report can advertise them */
    /* The protocol's own settings, and where they persist. Attached after node_begin() rather than
       passed through it: both or neither, since a block that cannot be flushed would answer a
       write with a promise rather than a fact. */
    /* The gateway's own CONFIG, reached through callbacks because the table is compiled into the
       APPLICATION and this header is included before the X-macro that expands it. Both NULL today:
       the gateway keeps its configuration in its own file and has not been migrated, so it answers
       a CONFIG request with an empty report -- which is an answer, and an honest one. */
    iotdata_node_config_build_fn config_build;
    iotdata_node_config_apply_fn config_apply;
    iotdata_node_settings_t *settings;
    /* Told when the settings block has been written, so the live filter table can be rebuilt from
       the policy. `filter_t` lives above this layer, so the policy is handed over rather than
       reached for -- see node_settings_attach. */
    void (*filters)(void *ctx, const iotdata_node_settings_t *settings);
    void *filters_ctx; /* `void *` for the scheduler's reason: gateway_state_t is above this layer */
    iotdata_node_state_t *state;

    const uint8_t *control_actions;
    uint8_t control_actions_count;
    /* The CONTROL TLV's own: the application's keys, and the hook that services them. */
    const uint8_t *control_app_keys;
    uint8_t control_app_keys_count;
    iotdata_node_control_result_t (*control_app)(uint8_t key, const uint8_t *val, uint8_t vlen, uint32_t now_ms, const char **reason);
    char topic_from[128]; /* mqtt */

    time_t start_time;

    /* down frames we are holding for nodes that were not listening when we sent them */
    iotdata_node_down_t down;

    /* stats */
    uint32_t stat_rx, stat_requests, stat_reports, stat_commands, stat_unknown;
    uint32_t stat_reports_failed; /* X2: a report that could not be built leaves a trace */
    /* ours, understood, and declined on a nameable condition: neither serviced nor unheard-of */
    uint32_t stat_refused;
    const char *refusal;

    /* THE VALUE BUDGET, NOT THE PACKET SIZE (X2). This layer PUBLISHES to MQTT and never encodes,
       so an oversized page here was never fatal the way the relay's was -- but it was still a page
       no radio could have carried, which makes it the wrong shape for a report. */
    uint8_t _buffer_kv[IOTDATA_TLV_VALUE_MAX];
    iotdata_encoder_t _iotdata_enc;
    iotdata_decoder_t _iotdata_dec;
    buffer_pool_t *pool;
    char _buffer_blackbox_rec[BLACKBOX_LINE_MAX];
} node_state_t;

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* WHO OWNS THE SCHEDULE: the settings block, and nothing else. There is no fallback to a cadence
   compiled in here, because there was no case for one -- settings are seeded dense, so a subject
   always has a record and a record with no rule means never. Two answers to "when" is how the
   cadence came to differ by accident between a gateway and a relay saying the same doctrine in two
   files. See THE SCHEDULER in iotdata_node_runtime.h, which is now the only one. */

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static int node_build_version(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    return iotdata_node_version_encode(&kv, &(const iotdata_node_version_t){ .caps = st->caps }, sel, sellen);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* RECEIVE: WHAT THIS NODE WILL LISTEN FOR, and H1's own half of it (2026-11-26). Two of its four
 * TWO KEYS HAVE ANYTHING TO SAY HERE: the window LENGTH and the content KINDS this node accepts,
 * both read from the settings block.
 *
 * NOT DELAY_S, AND NOT BECAUSE IT IS UNINTERESTING -- "when can I reach you?" is the one question
 * no other subject answers, and iotdata_node_window_delay_s() answers it on an END DEVICE. This is
 * a LAYER: it keeps its state in its own struct and never calls iotdata_node_attach(), so its inner
 * node has no parameters and none of the window machinery runs on it. It is an always-on router
 * with no window to be outside of, so there is no delay, and the accessor says so rather than
 * guessing. The call stays because the fact is the accessor's to state, not this builder's.
 *
 * NOR TYPES, because no node stores an accepted-TYPES mask (E2/U2). Asking for either is an EMPTY
 * report, which is an answer.
 *
 * THE RULE STILL NEVER FIRES: a REQUEST is answered here, while the scheduler skips RECEIVE's rule
 * because that rule is a window SPECIFICATION (_iotdata_node_sched_is_specification). Both halves
 * are H1 and neither works without the other. */
static int node_build_receive(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const size_t sellen) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    if (st->settings != NULL) {
        /* THIS NODE STATES NO DURATION EITHER, for the relay's reason exactly (I.7(d), fixed here
         * 2026-12-08). A gateway is a mains-powered Linux process: it listens continuously, so it
         * must say NOTHING here rather than a number -- 0 is "unstated", which a holder reads as
         * the system default, and the platform's own builder spells it `receive_always ? 0 :
         * window_s` so that "unstated" and "a window too short to use" cannot look alike.
         *
         * FOUND BY WRITING OUT IOTDATA_NODE_LAYER_DUTIES, which is the seam working before it had
         * ever failed a build: I.7(d) was filed against the RELAY, and answering the RECEIVE_WINDOW
         * duty for the second substituting layer meant reading this function, which had the same
         * defect for the same reason. The window setting is a cadence scope on an always-on node,
         * not a duty cycle it keeps. */
        (void)0;
        if (iotdata_node_select_has_key(sel, sellen, IOTDATA_NODE_RECEIVE_KINDS)) {
            const uint16_t kinds = iotdata_node_settings_kinds(st->settings);
            if (kinds != (uint16_t)IOTDATA_CONTENT_KINDS_ANY)
                iotdata_kvr_add_u16(&kv, IOTDATA_NODE_RECEIVE_KINDS, kinds);
        }
    }
    uint32_t delay_s = 0;
    if (iotdata_node_select_has_key(sel, sellen, IOTDATA_NODE_RECEIVE_DELAY_S) && st->inode != NULL && iotdata_node_window_delay_s(st->inode, &delay_s))
        iotdata_kvr_add_u32(&kv, IOTDATA_NODE_RECEIVE_DELAY_S, (delay_s > (uint32_t)IOTDATA_NODE_RECEIVE_DELAY_S_MAX) ? (uint32_t)IOTDATA_NODE_RECEIVE_DELAY_S_MAX : delay_s);
    return kv.overflow ? -1 : (int)kv.len;
}

static int node_build_settings(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    return st->settings ? iotdata_node_settings_encode(st->settings, &kv, sel, sellen) : (kv.overflow ? -1 : (int)kv.len);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* VARIANT is one key per variant this node PRODUCES, keyed by the variant number.

   A gateway produces none, and says so with an EMPTY TLV rather than by staying silent -- "I
   produce none" is an answer. Its compiled-in variant table is full, but that table is what it can
   DECODE from everybody else, which is a different question and must not be answered here; the
   mesh variant it speaks is not a telemetry variant either.
   AND SINCE 2026-12-03 THE FRAMEWORK AGREES WITH THIS COMMENT, which it did not before: the
   builder reported every compiled map, so "produces" and "can decode" were the same question and
   this override existed to answer the one the shared path got wrong. It is now the SAME CALL every
   node makes, with the produced set stated -- a gateway's is empty. See IOTDATA_NODE_VARIANT_BIT
   in iotdata_node.h. */
static int node_build_variant(__attribute__((unused)) const node_state_t *st, uint8_t *buf, const size_t size) {
    return iotdata_node_variant_encode(buf, size, NULL, 0, NULL, IOTDATA_NODE_VARIANT_PRODUCES_NONE);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* WHAT MAY BE SENT AS A REQUEST: the askable subjects AND this device's verbs, since the verbs
   travel here (2026-12-06) -- which is why it takes `st` now, where the reportable type set alone
   was the protocol's and needed nothing of this device's. */
static int node_build_request(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    return iotdata_node_request_encode(&kv, &(const iotdata_node_control_report_t){ .actions = st->control_actions, .actions_count = st->control_actions_count }, sel, sellen);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static int node_build_control(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    /* THE APPLICATION'S CONTROL KEYS (2026-12-06): the verb pairs moved to the REQUEST report with
       the verbs themselves, and what CONTROL advertises now is what its application implements. */
    return iotdata_node_control_encode(&kv, st->control_app_keys, st->control_app_keys_count, sel, sellen);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static int node_build_status(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *const sel, const uint8_t sellen, iotdata_node_partial_t *const partial) {
    /* `[scope][key]*', which is the shape STATUS has because it is the subject with BOTH: its six
       GROUPS are a coarser unit than its forty KEYS, and a rule narrows by the coarser one (the
       scheduler projects a scope byte and no keys, so `keylen' is 0 and nothing below narrows).
       A request may give neither, the scope alone, or the scope and then keys. */
    const uint8_t scope = (sellen > 0u) ? sel[0] : 0u;
    const uint8_t *const keys = (sellen > 1u) ? sel + 1 : NULL;
    const size_t keylen = (sellen > 1u) ? (size_t)(sellen - 1u) : 0u;
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    const uint32_t cursor = (partial) ? partial->cursor : 0u;
    uint8_t ti = (uint8_t)(cursor >> 16), ri = (uint8_t)(cursor & 0xFFFFu);
    uint8_t packed = 0;
    bool more = false;
    if (cursor == 0) {
        const bool table_count = st->table_count != NULL;
        iotdata_node_status_t s = {
            .uptime_s = st->start_time > 0 ? (uint32_t)(hw_clock() - st->start_time) : 0,
            .reason = IOTDATA_NODE_REASON_UNKNOWN,
            .has_image = iotdata_node_firmware_image_status(&s.image),
            .has_stations = table_count,
            .stations = table_count ? st->table_count(IOTDATA_NODE_STATUS_NODE_PEERS_ENTRY) : 0,
            .has_filters = table_count,
            .filters = table_count ? st->table_count(IOTDATA_NODE_STATUS_FILTERS_ENTRY) : 0,
            .mesh.peers = table_count ? st->table_count(IOTDATA_NODE_STATUS_MESH_PEERS_ENTRY) : 0,
        };
        /* WHAT THIS NODE DECLINED (I.26), from the node layer's own counter. `st->inode` is a
           pointer that may not be set yet and the accessor ASSERTS its node, so it is guarded here
           exactly as iotdata_node_window_delay_s() is above. Sent even at zero: a denominator that
           vanishes when nothing has happened is not a denominator. */
        if (st->inode != NULL) {
            iotdata_node_counters_t cnt;
            iotdata_node_counters(st->inode, &cnt);
            s.has_refused = true;
            s.refused = cnt.refused;
        }
        if (st->status_mesh)
            st->status_mesh(&s.mesh);
        /* THE CONTENT VOLUME, from the content module, exactly as the mesh group comes from the
           mesh's own handler -- it used to be one number off the table seam (§15). */
        if (st->content_status)
            st->content_status(&s.content);
        /* THE PERSISTENCE HEALTH, from the same mapper the runtime's own builder uses rather than
           from a second copy of the rule -- this is one of the three status builders X1 is about,
           and the one fact they must not disagree on is whether this node can keep anything. */
        s.has_persist = _iotdata_node_persist_status(st->state, &s.persist);
        if (iotdata_node_status_encode(&s, &kv, scope, keys, keylen) < 0)
            return -1;
    }
    if (st->table_count && st->table_row) {
        while (ti < IOTDATA_NODE_STATUS_TABLE_COUNT && !more) {
            const iotdata_node_status_table_t *const t = &iotdata_node_status_tables[ti];
            /* A TABLE IS ONE KEY, so a key list narrows the row walk exactly as it narrows the
               scalars: `stat all node-peers-entry' is the rows without the forty fields around them. */
            if ((scope & t->scope) != 0 && iotdata_node_select_has_key(keys, keylen, t->entry)) {
                const uint8_t count = st->table_count(t->entry), width = t->width;
                for (; ri < count; ri++) {
                    uint8_t row[IOTDATA_NODE_STATUS_ENTRY_MAX] = { 0x00 };
                    if (kv.len + 2u + (size_t)width > size) {
                        more = true;
                        break;
                    }
                    if (st->table_row(t->entry, ri, row)) {
                        iotdata_kvr_add(&kv, t->entry, row, width);
                        packed++;
                    }
                }
            }
            /* ADVANCED ONLY WHEN A TABLE FINISHED, which is why this is not the loop's own
               increment any more: an increment runs when the inner loop BREAKS as well as when it
               completes, so a page that stopped mid-table had `ri` reset to 0 under it and the
               cursor said "this table, first row" every single time. The report then re-sent its
               first page for as long as the caller kept asking. Nothing caught it because every
               table in this tree happens to fit one frame -- the content table, which spans a
               store AND a set of offers, is the first that does not. */
            if (!more) {
                ti++;
                ri = 0;
            }
        }
    }
    if (partial) {
        partial->chunk = packed;
        partial->more = more;
        partial->cursor = more ? (uint32_t)(((uint32_t)ti << 16) | ri) : 0u; /* ti is still the table that did not finish */
    }
    return kv.overflow ? -1 : (int)kv.len;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* A node's own settings are PROPRIETARY keys, and this device has none to state -- so the report is
   an EMPTY kvr, which is an answer. The reporting cadence that used to live here is protocol
   configuration and is now SETTINGS' own REPORT key, one per subject, carrying that subject's rule
   list. (It said `control(<subject>, set-trigger)` here too, one generation behind the code.) */
/* The device's own configuration, as the [id|type][value] record stream the store and the wire
   share -- NOT kvr, because a config id is 12 bits and a kvr key is 8. Nothing is attached yet, so
   this reports EMPTY: the gateway's own settings still live in its .cfg file. An empty report is an
   answer, and the truthful one until that migration happens. */
/* `[scope][id:u16]*' at CONFIG's own unit width: a row is addressed by a TWELVE-BIT id and not by
   an 8-bit key, so the selection is a list of u16s. This layer never read the SCOPE at all -- a
   gateway's own config is small and it has no WRITTEN half of its own -- and the ids are new. */
static int node_build_config(const node_state_t *st, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *partial) {
    const uint8_t *const ids = (sellen > 1u) ? sel + 1 : NULL;
    const size_t idlen = (sellen > 1u) ? (size_t)(sellen - 1u) : 0u;
    return (st->config_build) ? st->config_build(buf, size, partial, ids, idlen) : 0;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static int node_build_diagnostics(node_state_t *st, uint8_t *buf, const size_t size, iotdata_node_partial_t *partial) {
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, buf, size);
    iotdata_kvr_add_u8(&kv, IOTDATA_NODE_DIAGNOSTICS_TYPE, IOTDATA_NODE_DIAGNOSTICS_TYPE_BLACKBOX);
    size_t cursor = (partial) ? (size_t)partial->cursor : 0u;
    size_t prev = cursor;
    /* AND THE BUDGET THAT BOUNDS THE WALK, beside the cursor because they rewind together (I.11):
       a dump writes records of its own, so a walk bounded only by the end of the store chases a
       write head it is itself moving. The hook maintains the number; this layer carries it. */
    uint32_t budget = (partial) ? partial->bound : 0u, prev_budget = budget;
    uint8_t packed = 0;
    bool more = false;
    while (iotdata_node_diagnostics_pull(&cursor, &budget, st->_buffer_blackbox_rec, sizeof(st->_buffer_blackbox_rec)) > 0) {
        const size_t n = strlen(st->_buffer_blackbox_rec);
        if (n <= 255u) { /* a KV value length is one byte; larger is unreachable today, and skipped */
            if (kv.len + 2u + n > size) {
                cursor = prev; /* does not fit THIS packet: put it back for the next one */
                budget = prev_budget;
                more = true;
                break;
            }
            iotdata_kvr_add(&kv, IOTDATA_NODE_DIAGNOSTICS_DATA, st->_buffer_blackbox_rec, (uint8_t)n);
            packed++;
        }
        prev = cursor;
        prev_budget = budget;
    }
    if (partial) {
        partial->cursor = more ? (uint32_t)cursor : 0u;
        partial->bound = more ? budget : 0u;
        partial->chunk = packed;
        partial->more = more;
        partial->total = (uint8_t)(partial->index + packed + (more ? 1u : 0u));
    }
    return kv.overflow ? -1 : (int)kv.len;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* THE ENTRIES (X1). The second of the three switches that each held a private opinion about which
 * types exist, now a table the one dispatch in iotdata_node_runtime.h reads. The builders above are
 * untouched and stay this layer's: a gateway's VARIANT packs none because it originates no
 * telemetry, and its STATUS carries mesh and peer tables a sensor has nothing to put in.
 *
 * RECEIVE has no entry, which is the one hole and a deliberate one -- see the note above
 * iotdata_node_build(). CONTENT answers the INVENTORY in either of §15's two scopes, and answers a
 * scope it does not know with a refusal rather than an empty value.
 */
static int node_entry_version(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)p; /* an identity fits one frame -- six keys, the widest of them sixteen bytes */
    return node_build_version((node_state_t *)ctx, buf, size, sel, sellen);
}
static int node_entry_variant(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)sel;
    (void)sellen;
    (void)p;
    return node_build_variant((node_state_t *)ctx, buf, size);
}
static int node_entry_request(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)p;
    return node_build_request((const node_state_t *)ctx, buf, size, sel, sellen);
}
static int node_entry_control(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)p;
    return node_build_control((node_state_t *)ctx, buf, size, sel, sellen);
}
static int node_entry_status(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    return node_build_status((node_state_t *)ctx, buf, size, sel, sellen, p);
}
static int node_entry_config(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    return node_build_config((node_state_t *)ctx, buf, size, sel, sellen, p);
}
static int node_entry_diagnostics(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)sel;
    (void)sellen;
    return node_build_diagnostics((node_state_t *)ctx, buf, size, p);
}
/* CONTENT: THE INVENTORY (NOTES_CONTENT §15). The selection is `[scope][id:u24]` -- the scope
   picks which question (ITEMS, the default, or MANIFESTS), and a content-id picks one object where
   absence means all of them. The store lives behind the content module, which depends on this
   header rather than the other way round, so it arrives as a callback exactly as the TLV consumer
   and the status tables do.
   NO MODULE, NO INVENTORY: length 0, and that is an ANSWER -- a node with no content store holds
   nothing, which a manager cannot otherwise tell from a node that never replied. It is NOT a kvr,
   because CONTENT is the one system TLV that never was. */
static int node_entry_content(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    const node_state_t *const st = (const node_state_t *)ctx;
    if (st->inventory == NULL)
        return 0;
    /* THE SELECTION GOES THROUGH WHOLE, scope byte and ids together: this layer used to pick the
       scope and one id out of it, which made it a second reader of a grammar that now carries a
       set. The one reader is the inventory builder (§15). */
    return st->inventory(buf, size, sel, sellen, p);
}
static int node_entry_receive(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, __attribute__((unused)) iotdata_node_partial_t *p) {
    return node_build_receive((node_state_t *)ctx, buf, size, sel, sellen);
}

static int node_entry_settings(void *ctx, uint8_t *buf, const size_t size, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *p) {
    (void)p;
    /* STRAIGHT THROUGH: SETTINGS' selection is a list of keys, not a scope. */
    return node_build_settings((node_state_t *)ctx, buf, size, sel, sellen);
}

/* THIS LAYER'S ANSWERS TO IOTDATA_NODE_LAYER_DUTIES (I.10), and two of them differ from the
   relay's -- which is the point of answering them per layer rather than asserting one behaviour:

     BUILD_TABLE     complete; iotdata_gateway_test.c asserts the dispatch answers every reportable
                     type.
     RECEIVE_WINDOW  listens CONTINUOUSLY (a mains-powered Linux process), so node_build_receive
                     states no duration. Fixed 2026-12-08 at the same time as the relay's, and
                     found BY answering this duty (I.7(d) had only been filed against the relay).
     DOWN_VERDICT    NOT honoured, AND THAT IS CORRECT FOR WHAT THIS LAYER IS (settled 2026-12-08
                     from Matt's architecture; this answer and I.8 both previously read it as a
                     defect). A gateway is an MQTT<->air bridge, not a flooding mesh node: **what
                     arrives from MQTT is unique by construction**, so there is nothing to dedup on
                     the way down. The DUP this layer sees comes from reusing the HOLD table's
                     offer function -- there `DUP` means "I already hold this exact frame for this
                     target", which is no reason to stay off the air and arguably a reason to try
                     it, since a held frame is one that has NOT been delivered.
                     (TWO MQTT CLIENTS SENDING THE SAME COMMAND would be a genuine duplicate, and
                     this gateway deliberately does NOT dedup that. Changing it would be an
                     architectural decision, not a fix.)
                     THIS LAYER'S REAL DEDUP IS UPWARD AND IS `ddup`: co-existing gateways hearing
                     the same node from different physical locations, deduped on {station, sequence}
                     on a peering fast path before anything is published to MQTT. It is independent
                     of mesh -- a gateway does not need to be a mesh node -- although the ring it
                     uses is still owned by `mesh_state` and named `iotdata_mesh_dedup_*`, which is
                     an ownership mismatch rather than a coupling that bites today.
     PAGED_REPORT    this layer does not page its own reports: PARTIAL is produced by the platform's
                     builders it calls, so the platform's instrumentation applies unchanged.
     COUNTERS        the platform's own, maintained by the platform's paths -- unlike the relay,
                     this layer calls them, so iotdata_node_t's stat_* are live here. ctrl's
                     stat_req_rx/req_bad are this layer's own and are pushed into stat (I.32).

   Adding a duty to the platform's list breaks this build until somebody reads it. */
IOTDATA_NODE_LAYER_DECLARE(5);

static const iotdata_node_build_fn node_build_table[IOTDATA_NODE_TLV_SYSTEM_COUNT] = {
    /* RECEIVE: FILLED 2026-11-26 -- H1, closed, and it needed the scheduler half too */
    [IOTDATA_NODE_TLV_RECEIVE] = node_entry_receive, [IOTDATA_NODE_TLV_VERSION] = node_entry_version,   [IOTDATA_NODE_TLV_VARIANT] = node_entry_variant, [IOTDATA_NODE_TLV_REQUEST] = node_entry_request,
    [IOTDATA_NODE_TLV_CONTROL] = node_entry_control, [IOTDATA_NODE_TLV_STATUS] = node_entry_status,     [IOTDATA_NODE_TLV_CONFIG] = node_entry_config,   [IOTDATA_NODE_TLV_DIAGNOSTICS] = node_entry_diagnostics,
    [IOTDATA_NODE_TLV_CONTENT] = node_entry_content, [IOTDATA_NODE_TLV_SETTINGS] = node_entry_settings,
};

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static const char *node_json_table_kind(const uint8_t k) {
    switch (k) {
    case IOTDATA_NODE_STATUS_STATIONS_KIND_GATEWAY:
        return "gateway";
    case IOTDATA_NODE_STATUS_STATIONS_KIND_RELAY:
        return "relay";
    case IOTDATA_NODE_STATUS_STATIONS_KIND_SENSOR:
        return "sensor";
    default:
        return "unknown";
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* The content STATE words are rendered by iotdata_content_state_str() where the inventory is
   rendered below; this file used to carry a second copy of them for the STATUS row, which has
   become the volume group (§15) and names no object, so it has no state to render. */

// -----------------------------------------------------------------------------------------------------------------------------------------

static void node_json_table_row(cJSON *const arr, const uint8_t entry, const uint8_t *const val, const uint8_t vlen) {
    if (vlen < iotdata_node_status_entry_size(entry))
        return;
    cJSON *const o = cJSON_CreateObject();
    if (o) {
        /* EVERY ROW LEFT BEGINS WITH A STATION, and the exception is worth keeping on the page: the
           CONTENT row did not -- its first three bytes were a u24 content id -- and this hoisted
           line published `station: 16`, which is 0x001003's first two bytes read as a station: a
           field that looks like an answer and is an artefact of the layout. That table is now the
           volume group (§15), so the guard has gone with it; the next table whose row does not
           start with a station needs it back. */
        cJSON_AddNumberToObject(o, "station", (double)iotdata_node_entry_get_u16(val, 0));
        switch (entry) {
        case IOTDATA_NODE_STATUS_NODE_PEERS_ENTRY:
            cJSON_AddStringToObject(o, "kind", node_json_table_kind(val[2]));
            cJSON_AddNumberToObject(o, "variant", val[3]);
            cJSON_AddNumberToObject(o, "rssi", (double)(int8_t)val[4]);
            cJSON_AddNumberToObject(o, "age_secs", (double)iotdata_node_entry_get_u24(val, 5));
            cJSON_AddNumberToObject(o, "packets", iotdata_node_entry_get_u32(val, 8));
            break;
        case IOTDATA_NODE_STATUS_MESH_PEERS_ENTRY:
            cJSON_AddNumberToObject(o, "gateway", (double)iotdata_node_entry_get_u16(val, 2));
            cJSON_AddNumberToObject(o, "cost", val[4]);
            cJSON_AddNumberToObject(o, "generation", iotdata_node_entry_get_u16(val, 5));
            cJSON_AddNumberToObject(o, "rssi", (double)(int8_t)val[7]);
            cJSON_AddNumberToObject(o, "age_secs", (double)iotdata_node_entry_get_u24(val, 8)); /* _secs like its sibling above: it is a duration */
            cJSON_AddBoolToObject(o, "accepting", (val[11] & IOTDATA_NODE_STATUS_MESH_PEERS_FLAG_ACCEPTING) != 0);
            cJSON_AddBoolToObject(o, "parent", (val[11] & IOTDATA_NODE_STATUS_MESH_PEERS_FLAG_PARENT) != 0);
            break;
        case IOTDATA_NODE_STATUS_FILTERS_ENTRY:
            cJSON_AddStringToObject(o, "action", val[2] == IOTDATA_NODE_CONTROL_NODE_FILTERS_ALLOW ? "allow" : val[2] == IOTDATA_NODE_CONTROL_NODE_FILTERS_BLOCK ? "block" : "none");
            cJSON_AddStringToObject(o, "source", val[3] == IOTDATA_NODE_CONTROL_NODE_FILTERS_SCOPE_AUTO ? "auto" : "manual");
            break;
        default:
            break;
        }
        cJSON_AddItemToArray(arr, o);
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* The array a table's rows go into, created on first use and named for the table, so one STATUS
   object can carry the scalars and any of the three tables side by side. */
static cJSON *node_json_table_array(cJSON *const obj, const uint8_t entry) {
    /* The group names are the SCOPE words, so what a reader asks for and what it gets back are
       spelled the same (S1): a report whose groups were "stations" and "peers" against scopes of
       the same two names meaning the opposite tables was the whole defect. */
    const char *const name = entry == IOTDATA_NODE_STATUS_NODE_PEERS_ENTRY ? "node-peers" : entry == IOTDATA_NODE_STATUS_FILTERS_ENTRY ? "filters" : "mesh-peers";
    cJSON *arr = cJSON_GetObjectItem(obj, name);
    if (!arr)
        arr = cJSON_AddArrayToObject(obj, name);
    return arr;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool node_json_value_is_text(const uint8_t *const val, const uint8_t vlen) {
    for (uint8_t i = 0; i < vlen; i++)
        if (val[i] < 0x20 || val[i] > 0x7E)
            return false;
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* A CONFIG payload is config records, [id<<4|type][value], not key/length/value. Each names its row
   and its type, so another node's are read without its table, and come out in conf-set's own shape,
   {id,type,value}: a reply reads as the write it answers, and can be sent back as one. */
/* A CONFIG REPORT RENDERS AS ID AND RAW BYTES, AND MAKES NO CLAIM ABOUT THEM (2026-12-06).
 *
 * The record is a plain kvr -- key, length, value -- and the TYPE is not on the wire: it is inferred
 * from the row table, which only the node that owns the table has. This gateway does not, and never
 * will for an arbitrary node, so there is nothing honest to say about the bytes beyond what they are.
 * Matt, settling it: *"yes it flows back as pure hex and it's up to the application logic (on the
 * other side of mqtt from the gateway) to act appropriately to whatever the config is (packed,
 * unpacked, strings, bytes, etc)."* A gateway plugin that translated rows for a known device is a
 * possible later thing; guessing is not, which is why there is no text-sniffing here -- a binary
 * value that happened to look like text would render as mojibake and read as authoritative.
 *
 * IT USED TO EMIT {"id","type","value"} with a decoded value, which it could do only because the
 * record carried a type nibble. That byte is gone, and a byte per row on an LPWAN was the reason. */
static void node_json_config(cJSON *const obj, const uint8_t *const buf, const size_t len) {
    cJSON *const rows = cJSON_AddArrayToObject(obj, "rows");
    size_t at = 0;
    while (rows != NULL && at < len) {
        uint16_t id = 0;
        const uint8_t *raw = NULL;
        uint8_t vlen = 0;
        const size_t n = iotdata_node_config_record_peek(buf + at, len - at, &id, &raw, &vlen);
        cJSON *const row = (n > 0) ? cJSON_CreateObject() : NULL;
        if (row == NULL)
            break; /* truncated: stop rather than misread the rest */
        cJSON_AddNumberToObject(row, "id", id);
        char hex[2u * 255u + 1u];
        size_t h = 0;
        for (uint8_t i = 0; i < vlen; i++)
            h += (size_t)snprintf(hex + h, sizeof(hex) - h, "%02X", raw[i]);
        hex[h] = '\0';
        cJSON_AddStringToObject(row, "value", hex);
        cJSON_AddItemToArray(rows, row);
        at += n;
    }
}

/* SETTINGS, DECODED RATHER THAN HEXED. A manager could write a schedule through this door and not
   read one back: every rule list arrived as `"report":["00020168001E0000", ...]`, because the
   generic value path hexes anything it has no width for and a rule list has no fixed width. The
   formatter is the protocol's own -- the same one the console prints and the same grammar `sett-set`
   parses -- so what comes out here can be pasted straight back in.
   STILL AN ARRAY, one element per repeated REPORT key, and that is not inertia: an object keyed by
   subject would read more nicely and would stop the array's own guarantee being demonstrable, which
   is that THREE repeated keys arrive as three things rather than one name overwritten twice. Both a
   unit test and a system test assert that shape for that reason. Each element carries its subject,
   so nothing is lost by keeping it. */
static void node_json_settings(cJSON *obj, const uint8_t *kvbuf, const size_t kvlen) {
    size_t cur = 0;
    uint8_t key, vlen;
    const uint8_t *val;
    cJSON *reports = NULL;
    while (iotdata_kvr_next(kvbuf, kvlen, &cur, &key, &val, &vlen)) {
        if (key == IOTDATA_NODE_SETTINGS_STATION && vlen == 2u)
            cJSON_AddNumberToObject(obj, "station", (double)iotdata_node_settings_get_u16(val, 0));
        else if (key == IOTDATA_NODE_SETTINGS_TOTAL && vlen == 1u)
            cJSON_AddNumberToObject(obj, "total", (double)val[0]);
        else if (key == IOTDATA_NODE_SETTINGS_REPORT) {
            uint8_t subject = 0;
            char text[80], namebuf[8]; /* two rules at RULES_MAX, each at most ~28 characters */
            if (!iotdata_node_settings_record_fmt(val, vlen, &subject, text, sizeof(text)))
                continue; /* truncated or unreadable: dropped rather than half-rendered */
            if (reports == NULL)
                reports = cJSON_AddArrayToObject(obj, "report");
            if (reports == NULL)
                return;
            const char *name = iotdata_node_tlv_name(subject);
            if (name == NULL)
                name = snprintf_inline(namebuf, sizeof(namebuf), "0x%02X", subject);
            cJSON *const row = cJSON_CreateObject();
            if (row == NULL)
                return;
            cJSON_AddStringToObject(row, "subject", name);
            cJSON_AddStringToObject(row, "rules", text);
            cJSON_AddItemToArray(reports, row);
        }
    }
}

/* ONE RENDERER FOR A MANIFEST, used by the advertisement and by every entry of a manifests
 * listing, because §15 made the listing entry the SAME BYTES rather than a second encoding. Two
 * applications rendering a manifest two ways is exactly the drift that would make the decision
 * pointless.
 *
 * THE HASH IS A STRING. It is a CRC-64 and JSON numbers are doubles, so any of the top eleven bits
 * being set makes a number silently approximate -- a hash a consumer cannot compare against is
 * worse than no hash.
 */
static void node_json_content_manifest(cJSON *const o, const iotdata_content_manifest_t *const m) {
    char hex[2 + 16 + 1];
    cJSON_AddNumberToObject(o, "content_id", (double)m->id);
    cJSON_AddNumberToObject(o, "generation", m->generation);
    cJSON_AddNumberToObject(o, "size_bytes", (double)m->size);
    cJSON_AddStringToObject(o, "hash", snprintf_inline(hex, sizeof(hex), "0x%016" PRIX64, m->hash));
    /* SIG_NONE MEANS THIS OBJECT *IS* A SIGNATURE STREAM, which is not the same as "unsigned" --
       so it is published as a distinct thing rather than as the id 0. */
    if (m->sig_id == IOTDATA_CONTENT_SIG_NONE)
        cJSON_AddBoolToObject(o, "is_signature", true);
    else
        cJSON_AddNumberToObject(o, "signature_id", (double)m->sig_id);
    /* MINUTES, and which minutes depends on where this came from: an advertisement states the
       expiry FROM RECEIPT, a listing reports what is LEFT (§13's form). Both are this field. */
    if (m->expiry_m == IOTDATA_CONTENT_EXPIRY_INDEFINITE)
        cJSON_AddBoolToObject(o, "indefinite", true);
    else
        cJSON_AddNumberToObject(o, "expiry_mins", m->expiry_m);
    cJSON_AddNumberToObject(o, "encoding", m->encoding);
    cJSON_AddStringToObject(o, "name", (m->name != NULL) ? m->name : "");
}

/* CONTENT IS THE ONE SYSTEM TLV THAT IS NOT A KVR, and until this existed it went through the kvr
 * walk below anyway -- which reads a packed positional value as key/length/value triples and
 * publishes whatever that invents. Nothing noticed because nothing built a CONTENT report; §15's
 * inventory is the first thing that does, so this is what makes either of its scopes readable.
 *
 * THE TAG PICKS THE PARSER, which is what §15 put the scope there for: the two scopes have two
 * entry shapes, fixed items and nested whole manifest values, and a reader must not have to guess
 * from the length which one it is holding.
 */
static void node_json_content(cJSON *const obj, const uint8_t *const val, const size_t vlen) {
    uint8_t kind = 0, tag = 0;
    uint32_t id = 0;
    if (!iotdata_content_header_decode(val, vlen, &kind, &tag, &id)) {
        cJSON_AddStringToObject(obj, "error", "short: not even a content header");
        return;
    }
    switch (kind) {
    case IOTDATA_CONTENT_MANIFEST:
        cJSON_AddStringToObject(obj, "subkind", "manifest");
        break;
    case IOTDATA_CONTENT_RANGES:
        cJSON_AddStringToObject(obj, "subkind", "ranges");
        break;
    case IOTDATA_CONTENT_CHUNKS:
        cJSON_AddStringToObject(obj, "subkind", "chunks");
        break;
    case IOTDATA_CONTENT_INVENTORY:
        cJSON_AddStringToObject(obj, "subkind", "inventory");
        break;
    default:
        cJSON_AddStringToObject(obj, "subkind", "?");
        break;
    }
    if (kind == IOTDATA_CONTENT_MANIFEST) {
        /* ONE MANIFEST PER TLV (§3), so this is an advertisement rather than a listing -- and the
           same renderer serves the nested entries below, because it is the same bytes. */
        iotdata_content_manifest_t m;
        if (iotdata_content_manifest_decode(val, vlen, &m))
            node_json_content_manifest(obj, &m);
        return;
    }
    if (kind == IOTDATA_CONTENT_RANGES || kind == IOTDATA_CONTENT_CHUNKS) {
        /* THE TWO SUB-KINDS THAT MOVE BYTES, and what is published is the SHAPE of the transfer
         * rather than the transfer: which chunks were asked for, which were served, and how many
         * bytes that is. The DATA is deliberately not here -- it is the bulk this whole design
         * exists to pace, and putting it on an MQTT topic would both dwarf every other report and
         * publish an object's contents to anyone reading the bus.
         *
         * This is instrumentation and it is the point: a transfer that stalls is a conversation
         * between two nodes, and without the gateway saying what it HEARD asked and what it SENT
         * back, the only evidence is two stores disagreeing about what should be in them.
         *
         * `tag` is published for both and means something different in each (§5) -- the
         * requester's attempt, and that attempt echoed -- so `attempt` names it for a reader who
         * would otherwise have to know which sub-kind they were looking at to interpret it.
         */
        cJSON_AddNumberToObject(obj, "content_id", (double)id);
        cJSON_AddNumberToObject(obj, "attempt", tag);
        if (kind == IOTDATA_CONTENT_RANGES) {
            cJSON_AddNumberToObject(obj, "maxframes", iotdata_content_ranges_maxframes(val, vlen));
            cJSON *const arr = cJSON_AddArrayToObject(obj, "ranges");
            const size_t n = iotdata_content_ranges_count(vlen);
            uint32_t chunks = 0;
            iotdata_content_range_t r;
            for (size_t i = 0; arr != NULL && i < n; i++) {
                if (!iotdata_content_ranges_get(val, vlen, i, &r))
                    break;
                cJSON *const o = cJSON_CreateObject();
                if (o == NULL)
                    break;
                cJSON_AddNumberToObject(o, "start", r.start);
                cJSON_AddNumberToObject(o, "count", r.count);
                cJSON_AddItemToArray(arr, o);
                chunks += r.count;
            }
            /* ASKING FOR NOTHING IS LEGAL -- a requester with a window open and no holes left --
               so an empty array is an answer and not a parse failure. */
            cJSON_AddNumberToObject(obj, "chunks", (double)chunks);
            return;
        }
        /* CHUNKS. `whole` says the value ends exactly on a run boundary, which is the one thing a
           reader cannot see from the runs themselves -- and a false here is the signature of a
           truncated frame rather than of a responder that served less than was asked. */
        const bool whole = iotdata_content_chunks_valid(val, vlen);
        cJSON_AddBoolToObject(obj, "whole", whole);
        cJSON *const arr = cJSON_AddArrayToObject(obj, "runs");
        size_t cursor = 0, chunks = 0;
        uint16_t start = 0;
        uint8_t count = 0;
        while (arr != NULL && iotdata_content_chunks_next(val, vlen, &cursor, &start, &count, NULL)) {
            cJSON *const o = cJSON_CreateObject();
            if (o == NULL)
                break;
            cJSON_AddNumberToObject(o, "start", start);
            cJSON_AddNumberToObject(o, "count", count);
            cJSON_AddItemToArray(arr, o);
            chunks += count;
        }
        cJSON_AddNumberToObject(obj, "chunks", (double)chunks);
        /* BYTES ON THE WIRE, which is chunks x 32 and may overstate the object's last chunk by up
           to 31: the sender pads a short tail so the walk stays self-delimiting, and the receiver
           clamps from the manifest (§4). Published as sent, not as clamped, because this report is
           about the FRAME -- a reader comparing it against airtime wants the padding counted. */
        cJSON_AddNumberToObject(obj, "bytes", (double)(chunks * (size_t)IOTDATA_CONTENT_CHUNK_BYTES));
        return;
    }
    if (kind != IOTDATA_CONTENT_INVENTORY) {
        cJSON_AddNumberToObject(obj, "content_id", (double)id);
        cJSON_AddNumberToObject(obj, "tag", tag);
        return;
    }
    cJSON_AddStringToObject(obj, "scope", iotdata_node_content_scope_str(tag));
    /* THE HEADER ID IS THE SELECTION HERE, not a subject, and it has three readings (§15) -- so
       `selection` is published for every answer and says which, while `selected` names the object
       only when the selection is one object. A field called content_id would have read as "this
       answer is about this object", and the whole point of publishing the selection is that a
       consumer can tell a NARROWED list from a node's whole inventory: "all" may be cached as what
       that node holds, and the other two may not. */
    cJSON_AddStringToObject(obj, "selection", (id == IOTDATA_CONTENT_INVENTORY_ALL) ? "all" : ((id == IOTDATA_CONTENT_INVENTORY_SET) ? "set" : "one"));
    if (id != IOTDATA_CONTENT_INVENTORY_ALL && id != IOTDATA_CONTENT_INVENTORY_SET)
        cJSON_AddNumberToObject(obj, "selected", (double)id);
    if (tag == IOTDATA_NODE_CONTENT_SCOPE_MANIFESTS) {
        cJSON *const arr = cJSON_AddArrayToObject(obj, "manifests");
        size_t cursor = 0;
        iotdata_content_manifest_t m;
        while (arr != NULL && iotdata_content_inventory_manifest_next(val, vlen, &cursor, &m)) {
            cJSON *const o = cJSON_CreateObject();
            if (o == NULL)
                break;
            node_json_content_manifest(o, &m);
            cJSON_AddItemToArray(arr, o);
        }
        return;
    }
    if (tag == IOTDATA_NODE_CONTENT_SCOPE_ITEMS) {
        cJSON *const arr = cJSON_AddArrayToObject(obj, "items");
        iotdata_content_inventory_item_t e;
        for (uint8_t i = 0; arr != NULL && iotdata_content_inventory_item_decode(val, vlen, i, &e); i++) {
            cJSON *const o = cJSON_CreateObject();
            if (o == NULL)
                break;
            cJSON_AddNumberToObject(o, "content_id", (double)e.id);
            cJSON_AddStringToObject(o, "state", iotdata_content_state_str(e.state));
            cJSON_AddBoolToObject(o, "persistent", (e.flags & IOTDATA_CONTENT_INVENTORY_FLAG_PERSISTENT) != 0);
            /* THE ONE CROSS-REFERENCE between the scopes, and it is one bit on purpose: it says
               "there is more to learn, ask the manifests scope", and nothing more. */
            cJSON_AddBoolToObject(o, "described", (e.flags & IOTDATA_CONTENT_INVENTORY_FLAG_DESCRIBED) != 0);
            cJSON_AddNumberToObject(o, "size_bytes", (double)e.size); /* _bytes, not chunks: §15's whole gain over the status row */
            cJSON_AddNumberToObject(o, "held_bytes", (double)e.held);
            cJSON_AddNumberToObject(o, "idle_secs", (double)e.since_s);
            cJSON_AddItemToArray(arr, o);
        }
        return;
    }
    /* A SCOPE THIS GATEWAY DOES NOT KNOW: say so and publish the number, because a newer node
       answering a question this build has not been taught is a fact worth seeing, and inventing a
       field set for it would not be. */
    char scope_hex[2 + 2 + 1];
    cJSON_AddStringToObject(obj, "scope_raw", snprintf_inline(scope_hex, sizeof(scope_hex), "0x%02X", tag));
}

static void node_json_kvr(node_state_t *st, cJSON *obj, const uint8_t type, const uint8_t *kvbuf, const size_t kvlen) {
    if (type == IOTDATA_NODE_TLV_CONTENT) {
        node_json_content(obj, kvbuf, kvlen);
        return;
    }
    if (type == IOTDATA_NODE_TLV_CONFIG) {
        node_json_config(obj, kvbuf, kvlen);
        return;
    }
    if (type == IOTDATA_NODE_TLV_SETTINGS) {
        node_json_settings(obj, kvbuf, kvlen);
        return;
    }
    size_t cur = 0;
    uint8_t key, vlen;
    const uint8_t *val;
    while (iotdata_kvr_next(kvbuf, kvlen, &cur, &key, &val, &vlen)) {
        char namebuf[4 + 1]; // XXX
        const char *name = iotdata_node_tlv_key_name(type, key);
        if (!name)
            name = snprintf_inline(namebuf, sizeof(namebuf), "0x%02X", key);
        const uint8_t width = iotdata_node_tlv_key_width(type, key);
        if (type == IOTDATA_NODE_TLV_VERSION && iotdata_node_version_decode_json(obj, name, key, val, vlen)) {
            // empty
        } else if (type == IOTDATA_NODE_TLV_STATUS && iotdata_node_status_decode_json(obj, name, key, val, vlen)) {
            /* THE KEY SAYS WHICH VARIANT AND WHICH FLAVOUR, so this groups by the key's index and
               renders one member per flavour -- `{"variant_0":{"name":..,"fields":[..],"labels":[..]}}`.
               IT USED TO READ THE VARIANT OUT OF THE VALUE, which is why the value needed a prefix
               byte and why "variant"/"names" repeated could not simply be used as member names:
               they collided. Keying by variant removed both problems at once, and the three
               flavours are exactly the three members this already rendered -- not luck, the
               flavours were chosen to be what a reader wants separately.
               The slots are rendered as slots: a hex blob says nothing about which field sits
               where, and an empty one is null, which is what the receiver is actually being told. */
        } else if (type == IOTDATA_NODE_TLV_VARIANT) {
            /* Index 15 is the wildcard and is a REQUEST's word, never a reply's: a node answers
               with concrete variants. One arriving here is malformed, so it is dropped rather than
               rendered as a variant_15 that does not exist. */
            if (!iotdata_node_variant_key_is_all(key)) {
                char vbuf[16];
                cJSON *ent = cJSON_GetObjectItem(obj, snprintf_inline(vbuf, sizeof(vbuf), "variant_%u", (unsigned)iotdata_node_variant_key_index(key)));
                if (!ent)
                    ent = cJSON_AddObjectToObject(obj, vbuf);
                if (ent) {
                    switch (iotdata_node_variant_key_flavour(key)) {
                    case IOTDATA_NODE_VARIANT_IDS: {
                        cJSON *const slots = cJSON_AddArrayToObject(ent, "fields");
                        if (slots) {
                            const size_t n = iotdata_node_variant_ids_count(val, vlen);
                            for (size_t i = 0; i < n; i++) {
                                const uint16_t id = iotdata_node_variant_field_at(val, vlen, i);
                                cJSON_AddItemToArray(slots, id == IOTDATA_NODE_VARIANT_FIELD_NONE ? cJSON_CreateNull() : cJSON_CreateNumber((double)id));
                            }
                        }
                        break;
                    }
                    case IOTDATA_NODE_VARIANT_LABELS: {
                        cJSON *const labels = cJSON_AddArrayToObject(ent, "labels");
                        if (labels)
                            for (size_t i = 0;; i++) { /* index 0 is SLOT 0 now: the variant's own name has its own key */
                                const char *const f = iotdata_node_variant_name_at(val, vlen, i);
                                if (!f)
                                    break;
                                cJSON_AddItemToArray(labels, cJSON_CreateString(f));
                            }
                        break;
                    }
                    case IOTDATA_NODE_VARIANT_NAME: {
                        const char *const vn = iotdata_node_variant_name_at(val, vlen, 0);
                        if (vn)
                            cJSON_AddStringToObject(ent, "name", vn);
                        break;
                    }
                    default:
                        break; /* a flavour this gateway does not know: left out rather than guessed at */
                    }
                }
            }
        } else if (type == IOTDATA_NODE_TLV_STATUS && iotdata_node_status_entry_size(key) != 0) {
            node_json_table_row(node_json_table_array(obj, key), key, val, vlen);
        } else if (type == IOTDATA_NODE_TLV_REQUEST && vlen >= 1) {
            /* A SUBSYSTEM'S VERBS GROUP BY SUBJECT -- one array of action numbers per subject,
               `{"node":[0,1],"mesh":[...]}` -- which is what keying by subject made possible.
               THIS ARM WAS CONTROL'S UNTIL 2026-12-06 and moved with the verbs themselves. REQUEST
               now carries both kinds of entry and the two renderings fall out of the kvr alone: an
               ASKABLE subject has no value and reaches the `vlen == 0` arm below as a named boolean,
               a SUBSYSTEM has its action bytes and reaches this one as an array. No range test is
               needed here, because the shape already matches the range.
               IT WAS A DUPLICATE-KEY RENDER UNTIL 2026-11-27 and that is worth recording: every
               entry carried one fixed key, so this loop added a member of that name once per verb
               and a reader of the published JSON saw only the last one. REQUEST had the identical
               defect under the name "request".
               A COMMAND rendered here reads the same way, action first and arguments after, which
               is terse but true: `{"node":[0,30]}` is reboot in thirty seconds.
               CONTROL IS DELIBERATELY NOT HERE. Its keys are the application's, so they have no
               name and no action byte -- they fall through to the plain render below and publish as
               `{"0x00":true}`. */
            cJSON *arr = cJSON_GetObjectItem(obj, name);
            if (!arr)
                arr = cJSON_AddArrayToObject(obj, name);
            if (arr)
                for (uint8_t i = 0; i < vlen; i++)
                    cJSON_AddItemToArray(arr, cJSON_CreateNumber((double)val[i]));
        } else {
            if (width == 1 && vlen == 1)
                cJSON_AddNumberToObject(obj, name, (double)val[0]);
            else if (width == 2 && vlen == 2)
                cJSON_AddNumberToObject(obj, name, (double)iotdata_kvr_u16(val, vlen, 0));
            else if (width == 4 && vlen == 4)
                cJSON_AddNumberToObject(obj, name, (double)iotdata_kvr_u32(val, vlen, 0));
            else if (vlen == 0)
                cJSON_AddBoolToObject(obj, name, true); /* a flag: present, no value */
            else {
                /* NOT COPIED INTO THE RECORD BUFFER: hex of a maximum-length value is 510
                   characters and that buffer is a blackbox LINE. Each rendering keeps its own. */
                char hex[2 * IOTDATA_TLV_LENGTH_MAX + 1]; // XXX
                const char *text;
                if (!node_json_value_is_text(val, vlen)) {
                    size_t h = 0;
                    for (uint8_t i = 0; i < vlen && h + 2 < sizeof(hex); i++)
                        h += (size_t)snprintf(hex + h, sizeof(hex) - h, "%02X", val[i]);
                    text = hex;
                } else {
                    (void)iotdata_kvr_str(val, vlen, st->_buffer_blackbox_rec, sizeof(st->_buffer_blackbox_rec));
                    text = st->_buffer_blackbox_rec;
                }
                /* A REPEATED KEY BECOMES AN ARRAY, and that applies to a RAW value as much as to a
                   text one -- which it did not, and SETTINGS is where it showed: one report record
                   per subject, five of them under one name, and a JSON reader keeps one. The old
                   code collected only the text branch because diagnostics records were the only
                   repeated key there was. A repeated key is a property of the KEY, not of how its
                   value happens to render. */
                cJSON *existing = cJSON_GetObjectItem(obj, name);
                if (!existing)
                    cJSON_AddStringToObject(obj, name, text);
                else {
                    if (!cJSON_IsArray(existing)) {
                        cJSON *arr = cJSON_CreateArray();
                        cJSON_AddItemToArray(arr, cJSON_CreateString(cJSON_GetStringValue(existing)));
                        cJSON_ReplaceItemInObject(obj, name, arr);
                        existing = arr;
                    }
                    cJSON_AddItemToArray(existing, cJSON_CreateString(text));
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void node_publish_from(node_state_t *st, const uint16_t station, const uint8_t type, const uint8_t *kvbuf, const size_t kvlen, const iotdata_node_partial_t *partial) {
    cJSON *root = cJSON_CreateObject();
    if (root) {
        cJSON_AddStringToObject(root, "type", "node"); /* shares the subtree with the other kinds */
        cJSON_AddNumberToObject(root, "station", (double)station);
        cJSON_AddStringToObject(root, "tlv", iotdata_node_tlv_name(type) ? iotdata_node_tlv_name(type) : "?");
        if (partial) {
            cJSON *const jp = cJSON_AddObjectToObject(root, "_partial");
            if (jp) {
                cJSON_AddNumberToObject(jp, "id", partial->id);
                cJSON_AddNumberToObject(jp, "total", partial->total);
                cJSON_AddNumberToObject(jp, "index", partial->index);
            }
        }
        cJSON *data = cJSON_AddObjectToObject(root, "data");
        if (data)
            node_json_kvr(st, data, type, kvbuf, kvlen);
        char *out = cJSON_PrintUnformatted(root);
        if (out) {
            char topic[GW_TOPIC_STATION_MAX];
            (void)mqtt_send(gateway_topic_for_station(topic, sizeof(topic), st->topic_from, station), out, (int)strlen(out));
            PRINTF_INFO("node: report %s (%zu bytes kv)\n", iotdata_node_tlv_name(type) ? iotdata_node_tlv_name(type) : "?", kvlen);
            free(out);
        }
        cJSON_Delete(root);
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool node_report_paged(node_state_t *st, const uint8_t type, const uint8_t *sel, const uint8_t sellen, iotdata_node_partial_t *partial) {
    iotdata_node_partial_begin(partial, iotdata_node_sequence(st->inode));
    /* The room a TLV value has (X2) and the one dispatch (X1). A page this layer publishes is not
       encoded here, but it is still a report, so it is built to the size a report may be.
       AND THE PROTOCOL'S MAXIMUM IS CORRECT HERE, which is worth saying because it looks exactly
       like I.21's bug and is not it: this path ends in node_publish_from(), i.e. MQTT, and never
       reaches a radio -- so what bounds it is what a REPORT may be, which is a protocol property.
       The gateway's air path is node_send_down(), and that one is sized from the radio. */
    const size_t room = iotdata_node_value_room(IOTDATA_MAX_PACKET_SIZE, partial != NULL);
    const int kvlen = iotdata_node_build(st->inode, type, st->_buffer_kv, room < sizeof(st->_buffer_kv) ? room : sizeof(st->_buffer_kv), sel, sellen, partial);
    if (kvlen < 0) { /* not 0: an empty payload is a legitimate report */
        st->stat_reports_failed++;
        return false;
    }
    st->stat_reports++;
    node_publish_from(st, iotdata_node_station(st->inode), type, st->_buffer_kv, (size_t)kvlen, iotdata_node_partial_needed(partial) ? partial : NULL);
    iotdata_node_partial_sent(partial);
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* One chunk, with the SUBJECT's selection -- see iotdata_node_build_fn for what the bytes mean. */
static bool node_report_select(node_state_t *st, const uint8_t type, const uint8_t *const sel, const uint8_t sellen) {
    return node_report_paged(st, type, sel, sellen, &(iotdata_node_partial_t){ 0 });
}

/* The convenience for the subjects whose selection is one scope byte; 0 travels as NO selection,
   which the seam defines as the same answer. */
static bool node_report_scoped(node_state_t *st, const uint8_t type, const uint8_t scope) {
    return node_report_select(st, type, (scope != 0u) ? &scope : NULL, (scope != 0u) ? 1u : 0u);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool node_report(node_state_t *st, const uint8_t type) {
    return node_report_scoped(st, type, 0); /* 0 = every group */
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* HOW THE SCHEDULER EMITS, which is the one thing it cannot know: a gateway's reports are built by
   node_build() above and published to MQTT, not by the runtime's own dispatch over an
   iotdata_node_t. See iotdata_node_schedule_report_fn. Returns whether a frame actually went,
   because a refused one must leave the rule owed. */
static bool node_schedule_report(void *const ctx, const uint8_t subject, const uint8_t *const sel, const uint8_t sellen, const uint32_t now_ms) {
    (void)now_ms; /* a gateway's report goes to a broker: nothing on this path is paced by the air */
    return node_report_select((node_state_t *)ctx, subject, sel, sellen);
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* A SETTINGS WRITE, FROM WHEREVER IT CAME. A write is not a verb, so nothing carries it: the TLV
   IS the write. Apply, persist NOW rather than on the tick -- a station id that is only in RAM is
   one a power cut takes back -- then answer with what is TRUE, which is the whole error channel: a
   value that did not take is simply not in the reply.
 *
 * ONE FUNCTION, because there are two ways in and they must not drift. Over the air is one; the
   other is the control channel addressed to the GATEWAY'S OWN STATION, which did not work at all --
   `node_on_mqtt` answered CONTROL and CONFIG for itself and dropped SETTINGS on the floor, so the
   one node whose channel cannot lose a frame was the one node whose schedule could not be set.
   `source` is for the log, since which way it arrived is the first thing to know. */
static void node_settings_write(node_state_t *const st, const uint8_t *const kvbuf, const size_t kvlen, const char *const source) {
    st->stat_commands++;
    PRINTF_INFO("node: SETTINGS write %s (%u byte(s))\n", source, (unsigned)kvlen);
    if (st->settings && iotdata_node_settings_apply(st->settings, kvbuf, kvlen)) {
        (void)iotdata_node_settings_commit(st->settings, st->state);
        /* a written station takes effect NOW, so the reply goes out as who we have become rather
           than as who we were */
        (void)iotdata_node_station_adopt(st->inode, iotdata_node_settings_station(st->settings));
        if (st->filters) /* AFTER the commit: what the gateway reads is what survived */
            st->filters(st->filters_ctx, st->settings);
    }
    (void)node_report(st, IOTDATA_NODE_TLV_SETTINGS);
}

/* A QUESTION: its own function because it is its own TLV since the split (2026-11-27). */
/* ONE SUBSYSTEM VERB: [action][args] under a subject at 0x40 or above. Its own function because
   REQUEST carries it since 2026-12-06 -- what used to be inline in the CONTROL walk is this. */
static void node_do_action(node_state_t *st, const uint8_t subject, const uint8_t *const val, const uint8_t vlen) {
    const uint8_t action = val[0];
    const uint8_t *const args = (vlen > 1) ? val + 1 : NULL;
    const uint8_t arglen = (uint8_t)(vlen - 1);
    if (subject == IOTDATA_NODE_SUBJECT_NODE && action == IOTDATA_NODE_ACTION_NODE_REBOOT) {
        st->stat_commands++;
        st->reboot_requested = true;
        PRINTF_INFO("node: REBOOT requested (delay=%" PRIu16 "s) -- stopping; the service unit restarts us\n", iotdata_kvr_u16(args, arglen, 0));
    } else if (subject == IOTDATA_NODE_SUBJECT_NODE && action == IOTDATA_NODE_ACTION_NODE_RESET) {
        /* NODE/RESET (2026-12-07, I.19). The policy is iotdata_node_reset_check/_apply and is NOT
           repeated here -- see the note at the relay's copy of this arm, and I.10. A gateway is a
           station like any other and advertises this verb in the one shared `node_actions[]`, so a
           gateway that did not service it was the same lie on a third layer. */
        const char *reason = NULL;
        uint8_t scope = 0;
        const uint16_t mine = iotdata_node_station(st->inode);
        if (iotdata_node_reset_check(mine, args, arglen, &scope, &reason) == IOTDATA_NODE_CONTROL_RESULT_DONE) {
            /* FILTERS IS PASSED AS NULL AND CALLED BELOW, because this layer's hook carries a `ctx`
               (gateway_state_t is above it) and so does not fit the platform's one-argument shape.
               The ORDER the policy promises still holds -- settings, then the filter table, then
               the app -- and it holds for free here because a gateway has NO CONFIG TABLE to reset:
               its configuration is its own file, which is why `config_build`/`config_apply` answer
               a CONFIG request emptily and why there is no config half to sequence against. */
            iotdata_node_reset_apply(st->settings, st->state, mine, scope, NULL, NULL, NULL);
            if (st->filters && st->settings)
                st->filters(st->filters_ctx, st->settings);
            st->stat_commands++;
            st->reboot_requested = true; /* the service unit restarts us, which is this node's reboot */
            PRINTF_INFO("node: RESET (%s) done -- the settings block is back to defaults, restarting\n", (scope == (uint8_t)IOTDATA_NODE_RESET_FACTORY) ? "factory" : "defaults");
        } else {
            st->stat_refused++;
            st->refusal = reason ? reason : "refused, without saying why";
            PRINTF_INFO("node: RESET refused -- %s\n", st->refusal);
        }
    } else {
        const char *reason = NULL;
        switch ((st->control) ? st->control(subject, action, args, arglen, &reason) : IOTDATA_NODE_CONTROL_RESULT_UNKNOWN) {
        case IOTDATA_NODE_CONTROL_RESULT_DONE:
            st->stat_commands++;
            break;
        case IOTDATA_NODE_CONTROL_RESULT_REFUSED:
            st->stat_refused++;
            st->refusal = (reason) ? reason : "refused, without saying why";
            /* NOT "ignored (not implemented)". The gateway runs the same content module as
               a relay, so "updates are switched off" used to be logged here as a verb this
               build does not have -- which is the one thing it is not. */
            PRINTF_INFO("node: verb %02X/%02X refused -- %s\n", subject, action, st->refusal);
            break;
        default:
            st->stat_unknown++; /* skip it, do not fail the packet */
            PRINTF_INFO("node: verb %02X/%02X ignored (not implemented)\n", subject, action);
            break;
        }
    }
}

static void node_process_request(node_state_t *st, const uint8_t *kvbuf, const size_t kvlen) {
    size_t cur = 0;
    uint8_t key, vlen;
    const uint8_t *val;
    while (iotdata_kvr_next(kvbuf, kvlen, &cur, &key, &val, &vlen)) {
        /* REQUEST: the KEY is the SUBJECT (2026-11-27), and its RANGE says how to read the value
           (2026-12-06) -- a selection below 0x40, [action][args] at 0x40 and above, because the
           verbs travel here now. One walk, both kinds. */
        const uint8_t subject = key;
        if (iotdata_node_subject_has_action(subject)) {
            if (vlen >= 1u)
                node_do_action(st, subject, val, vlen);
            else {
                st->stat_unknown++; /* a subsystem names its verb in the value's first byte */
                PRINTF_INFO("node: subsystem 0x%02X named no action\n", subject);
            }
        } else if (iotdata_node_tlv_is_reportable(subject)) {
            st->stat_requests++;
            /* VERBATIM: what the selection means is the subject's. */
            if (!node_report_select(st, subject, (vlen > 0u) ? val : NULL, vlen))
                PRINTF_INFO("node: request for %s -- nothing to report\n", iotdata_node_subject_name(subject) ? iotdata_node_subject_name(subject) : "?");
        } else {
            st->stat_unknown++; /* a proprietary subject, or one from a newer manager */
            PRINTF_INFO("node: request for subject 0x%02X ignored (nothing to report)\n", subject);
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* CONTROL IS THE APPLICATION'S ENTIRELY (2026-12-06): its keys are the app's own, all 256 of them,
   and this walk reads none of them. It used to BE the verb dispatch -- node_do_action above is that
   code -- which is why the first half of the migration left CONTROL still being the verb channel.
   This gateway implements no application commands, so every key is counted unknown: it is a manager
   sending a command for an application that is not this one. */
static void node_process_control(node_state_t *st, const uint8_t *kvbuf, const size_t kvlen) {
    size_t cur = 0;
    uint8_t key, vlen;
    const uint8_t *val;
    while (iotdata_kvr_next(kvbuf, kvlen, &cur, &key, &val, &vlen)) {
        const char *reason = NULL;
        switch ((st->control_app) ? st->control_app(key, val, vlen, 0u, &reason) : IOTDATA_NODE_CONTROL_RESULT_UNKNOWN) {
        case IOTDATA_NODE_CONTROL_RESULT_DONE:
            st->stat_commands++;
            break;
        case IOTDATA_NODE_CONTROL_RESULT_REFUSED:
            st->stat_refused++;
            st->refusal = (reason) ? reason : "refused, without saying why";
            PRINTF_INFO("node: application control key 0x%02X refused -- %s\n", key, st->refusal);
            break;
        default:
            st->stat_unknown++;
            PRINTF_INFO("node: application control key 0x%02X ignored (this gateway implements none)\n", key);
            break;
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static bool node_addressed_to_us(const node_state_t *st, const uint16_t station) {
    return station == iotdata_node_station(st->inode) || station == IOTDATA_STATION_BROADCAST;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* `tlv` says what the payload IS. REQUEST for a question, CONTROL for a command, CONFIG for a write
   -- a write is not a verb, so it travels as its own TLV rather than wrapped in a command, exactly
   as SETTINGS does, and since the split a QUESTION is not a verb either. */
/* `again` says the operator KNOWS this is a repeat and means it. It appends a DISCRIMINATOR, which
   moves the frame hash and so makes this a new down to every table that would otherwise throw it --
   iotdata_node_down.h holds the reasoning and mints the value. Absent by default and never
   inferred: see that header on why an originator must not discriminate every frame. */
static bool node_send_down(node_state_t *st, const uint8_t *kvbuf, const size_t kvlen, const uint16_t target, const uint8_t tlv, const bool again) {
    bool ok = false;
    const buffer_handle_t h = buffer_acquire(st->pool);
    if (h != BUFFER_NONE) {
        uint8_t *const buf = buffer_data(st->pool, h);
        size_t len = 0;
        /* DECLARED IN THIS FRAME, not in the `if` below, and that is load-bearing: iotdata_encode_tlv
           RETAINS the pointer and copies at iotdata_encode_end, so a value staged in a block that
           ends first ships dead stack. That has happened twice in this tree (see the encoder's own
           note) and both times only decoding the assembled frame back out caught it. */
        uint8_t discrim[IOTDATA_NODE_DOWN_DISCRIMINATOR_LEN];
        const size_t discrim_len = again ? iotdata_node_down_discriminator(discrim, sizeof(discrim), hw_time_ms()) : 0u;
        /* THE RADIO'S LIMIT AND NOT THE BUFFER'S (I.21). THIS is the gateway's air path -- the one
           that ends in `st->tx` below -- and it was sized from the pool's buffer, which is
           BUFFER_LENGTH_FRAME = IOTDATA_MAX_PACKET_SIZE and larger than the E22 will accept. A
           command that filled it would be assembled, counted, offered to the hold table, and then
           refused by the driver, so it would appear to have gone and would not have. Low risk
           rather than no risk: every command this builds today is small.
           (I.21's own table named `node_report_paged` as the gateway's broken site. It is not: that
           one PUBLISHES to MQTT and never reaches a radio, so the protocol maximum is the right
           bound there. Corrected in the entry.) */
        const size_t buf_room = (size_t)buffer_room(st->pool, h);
        const size_t air_room = (st->room != NULL) ? st->room() : buf_room;
        ok = iotdata_encode_begin(&st->_iotdata_enc, buf, (air_room < buf_room) ? air_room : buf_room, 0, target, IOTDATA_SEQUENCE_DOWN) == IOTDATA_OK && iotdata_encode_tlv(&st->_iotdata_enc, tlv, kvbuf, (uint8_t)kvlen) == IOTDATA_OK &&
             (discrim_len == 0u || iotdata_encode_tlv(&st->_iotdata_enc, IOTDATA_NODE_TLV_DISCRIMINATOR, discrim, (uint8_t)discrim_len) == IOTDATA_OK) && iotdata_encode_end(&st->_iotdata_enc, &len) == IOTDATA_OK;
        if (ok) {
            /* WHAT WAS PUT IN THE BUFFER, RECORDED ON IT -- the convention every other filler in
               this tree follows, and the line whose absence lost every held down frame this gateway
               originated: the hold table keeps a handle and reads the length back out of the pool.
               iotdata_node_down_offer() now sets it too, from the argument below, so the two cannot
               disagree again; this stays because a filled buffer should say how full it is. */
            buffer_set_len(st->pool, h, (uint16_t)len);
            /* DISOWNED AS IT GOES OUT. Our own broadcast comes back off every relay that hears it,
               and acting on it would double-count and double-report everything we send to the
               fleet. Recording it here makes the echo a repeat BY CONSTRUCTION, which is what
               replaced "a gateway does not act on broadcasts" with the same model every other
               node uses. */
            (void)iotdata_node_down_acted(&st->acted, buf, len, hw_time_ms());
            /* WHAT THIS FRAME IS ABOUT, where it is about anything: a CONTENT manifest is a
               re-statement of one object, so it carries that object's id as a TOPIC and the hold
               table counts re-statements per station against it. Derived HERE rather than asked of
               every caller, because this function is the one place that has both the TLV type and
               the value, and a caller that forgot would silently lose the bound (NOTES_CONTENT
               §16.2). A revocation is excluded by the helper -- it must always get through. */
            const uint32_t topic = iotdata_node_down_topic_of(tlv, kvbuf, kvlen);
            const iotdata_node_down_ev_t ev = iotdata_node_down_offer_topic(&st->down, target, buf, len, h, 0u /* the gateway does not model its own air rate: 0 means "assume it fits" */, topic, hw_time_ms());
            PRINTF_INFO("node: down -> %03" PRIX16 " (%zu bytes, %s, %s%s)\n", target, len, iotdata_node_down_ev_name(ev), iotdata_node_tlv_name(tlv) ? iotdata_node_tlv_name(tlv) : "?", (discrim_len > 0u) ? ", discriminated" : "");
            ok = st->tx(buf, (int)len);
        }
        buffer_unref(st->pool, h); /* written straight to the radio (and copied by the DOWN store) */
    } else
        PRINTF_ERROR("node: down -> %03" PRIX16 " failed: no frame buffer (pool %u/%u)\n", target, (unsigned)buffer_pool_used(st->pool), (unsigned)buffer_pool_total(st->pool));
    return ok;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool node_on_packet(node_state_t *const st, const uint8_t *buf, const size_t len, const uint16_t station) {
    bool ok = false;
    if (iotdata_decode(buf, len, &st->_iotdata_dec) == IOTDATA_OK && st->_iotdata_dec.tlv_count > 0) {
        /* This station has just spoken. If it says it is listening and we are holding a command for
        it, now is the only moment we can deliver -- it may be asleep again by the next tick. We are
        decoding anyway here, so unlike the relay there is nothing to check cheaply first. */
        iotdata_node_receive_t rx;
        if (iotdata_node_receive_find(&st->_iotdata_dec, &rx)) {
            /* Snooped unconditionally: the advertisement is how the table learns this station is
               deliverable at all, so it is recorded even when nothing is held for it yet. */
            size_t held_len = 0;
            const buffer_handle_t held = iotdata_node_down_window(&st->down, station, &rx, 0u /* the gateway does not model its own air rate: 0 means "assume it fits" */, hw_time_ms(), &held_len);
            if (held != BUFFER_NONE) {
                PRINTF_INFO("node: %03" PRIX16 " is listening -> delivering %zu byte(s) held\n", station, held_len);
                (void)st->tx(buffer_data(st->pool, held), (int)held_len);
                buffer_unref(st->pool, held); /* the table handed us a reference of our own */
            }
        }
        /*
         * A DOWN frame carries a COMMAND, not a report -- and we are the one who sent it. Relays
         * rebroadcast a downstream frame on behalf of a station they cannot reach directly, so our own
         * commands come back to us off the air, and republishing one as though a node had reported it
         * would be a lie about who said what.
         *
         * The sequence field is what distinguishes the two directions, so it is what this tests. It
         * used to be approximated by skipping CONTROL TLVs entirely -- which did keep echoes out, and
         * also silently dropped the legitimate CONTROL *report*, the one a node sends to say which
         * commands it accepts. So `node-control` could never work for any station.
         */
        if (iotdata_node_is_down(st->_iotdata_dec.sequence)) {
            /*
             * A DOWN frame ADDRESSED TO US. A gateway is usually the top of the pile and only ever
             * sends these, but it is a station like any other: with two or three gateways, one can
             * address a command at another's station id, and the frame may cross several relay
             * hops to get there. Ignoring it would make a gateway the one node in the fleet that
             * cannot be driven over the air -- which is also why this must reach exactly the same
             * function the MQTT path does, rather than a second implementation that drifts.
             *
             * `station` is the TARGET here, not the sender: IOTDATA_SEQUENCE_DOWN inverts what the
             * field means. An exact match cannot be our own echo, because a gateway never sends a
             * DOWN frame to itself (node_on_mqtt executes those locally instead of airing them).
             *
             * A BROADCAST DOWN IS ACTED ON TOO, and that is the same rule every other node uses.
             * It used to be refused here for a reason that was real and is now solved: we could not
             * tell another node's broadcast from the echo of our own coming back off a relay, and
             * acting on our own echo would double-count and double-report everything we send to the
             * fleet. iotdata_node_down_acted() is the way to tell them apart -- we record every
             * frame we originate as it goes out, so the echo is a repeat by construction, and a copy
             * arriving a second time by another path is a repeat for the same reason.
             *
             * WHICH MATTERS BECAUSE A FLEET HAS MORE THAN ONE OF US. With two or three gateways and
             * a relay between them, an offer or a command that is addressed to everybody is
             * addressed to US as well, and a gateway that quietly skipped those was the one node
             * that could not be told anything the fleet was told. One model, flat, everywhere.
             */
            if (node_addressed_to_us(st, station) && !iotdata_node_down_acted(&st->acted, buf, len, hw_time_ms()))
                for (uint8_t i = 0; i < st->_iotdata_dec.tlv_count; i++) {
                    const iotdata_decoder_tlv_t *const t = &st->_iotdata_dec.tlv[i];
                    if (t->format == IOTDATA_TLV_FMT_RAW && t->type == IOTDATA_NODE_TLV_REQUEST) {
                        st->stat_rx++;
                        /* no sender to name: a DOWN frame's station field is the TARGET, and the
                        header carries nobody's return address */
                        PRINTF_INFO("node: REQUEST over the air, addressed to us (%u byte(s))\n", (unsigned)t->length);
                        node_process_request(st, t->raw, t->length);
                        ok = true;
                    } else if (t->format == IOTDATA_TLV_FMT_RAW && t->type == IOTDATA_NODE_TLV_CONTROL) {
                        st->stat_rx++;
                        PRINTF_INFO("node: CONTROL over the air, addressed to us (%u byte(s))\n", (unsigned)t->length);
                        node_process_control(st, t->raw, t->length);
                        ok = true;
                    } else if (t->format == IOTDATA_TLV_FMT_RAW && t->type == IOTDATA_NODE_TLV_CONTENT && st->content != NULL) {
                        /* AN OFFER FROM SOMEBODY ELSE -- a second gateway, or a relay advertising
                           content of its own. A gateway is a node like any other here and may well
                           want what is being offered. Only the unicast case reaches this, for the
                           same reason CONTROL does: we cannot tell another node's BROADCAST from
                           the echo of our own coming back off a relay. For an OFFER that would be
                           harmless, since the offers table refuses to re-state one of ours and an
                           echo is exactly that -- so admitting broadcast here is a small change,
                           waiting only on counting an echo as an echo rather than as a refusal. */
                        st->stat_rx++;
                        st->content(t->raw, t->length, hw_time_ms());
                        ok = true;
                    } else if (t->format == IOTDATA_TLV_FMT_RAW && t->type == IOTDATA_NODE_TLV_SETTINGS) {
                        st->stat_rx++;
                        node_settings_write(st, t->raw, t->length, "over the air");
                        ok = true;
                    }
                }
        } else
            for (uint8_t i = 0; i < st->_iotdata_dec.tlv_count; i++) {
                const iotdata_decoder_tlv_t *const t = &st->_iotdata_dec.tlv[i];
                if (!iotdata_node_partial_is(t))
                    if (iotdata_tlv_type_is_system(t->type) && t->format == IOTDATA_TLV_FMT_RAW) {
                        st->stat_rx++;
                        iotdata_node_partial_t p;
                        const bool paged = iotdata_node_partial_of(&st->_iotdata_dec, i, &p);
                        node_publish_from(st, station, t->type, t->raw, t->length, paged ? &p : NULL);
                        /* AND IF IT IS SOMEBODY ASKING FOR BYTES, ANSWER IT. Published FIRST and
                           unconditionally, because what a station asked for is worth seeing on the
                           bus whether or not we could serve it -- a request nobody answers is the
                           single most useful line in a stalled transfer's log.
                           NOT GATED ON BEING ADDRESSED TO US: a request is answered promiscuously
                           (NOTES_CONTENT §10), so whoever hears it and holds the bytes may answer,
                           and the uplink we are reading was addressed to nobody in particular. */
                        if (t->type == IOTDATA_NODE_TLV_CONTENT && st->content_request != NULL)
                            (void)st->content_request(station, t->raw, t->length, hw_time_ms());
                        ok = true;
                    }
            }
    }
    return ok;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* A staged payload on its way out, and possibly also for US. `tlv` is what the queue tagged it as:
   a REQUEST question, a CONTROL command, a CONFIG write or a SETTINGS write.
 *
 * ITS OWN CONFIG IT STILL ONLY RELAYS -- that table is the .cfg file, and answering as though a
   write had landed would report something that did not happen. ITS OWN SETTINGS IT APPLIES, because
   those are a state block it keeps like any other node, and because a command addressed to the
   gateway's own station is the one channel in the lab that cannot drop a frame: it is where a
   functional claim about the protocol gets made without a radio in the way. */
static void node_on_mqtt(node_state_t *const st, const uint8_t *kvbuf, const size_t kvlen, const uint16_t target, const uint8_t tlv, const bool again) {
    if (node_addressed_to_us(st, target)) {
        st->stat_rx++;
        if (tlv == IOTDATA_NODE_TLV_REQUEST)
            node_process_request(st, kvbuf, kvlen);
        else if (tlv == IOTDATA_NODE_TLV_CONTROL)
            node_process_control(st, kvbuf, kvlen);
        else if (tlv == IOTDATA_NODE_TLV_CONFIG) {
            st->stat_commands++;
            if (st->config_apply)
                (void)st->config_apply(kvbuf, kvlen, NULL);
            (void)node_report(st, IOTDATA_NODE_TLV_CONFIG);
        } else if (tlv == IOTDATA_NODE_TLV_SETTINGS)
            /* THE PROTOCOL'S OWN SETTINGS IT DOES APPLY TO ITSELF, unlike its CONFIG above: those
               still live in the .cfg file, but the reporting schedule is a state block this node
               keeps exactly as any other node does. */
            node_settings_write(st, kvbuf, kvlen, "from the control channel");
    }
    if (target != iotdata_node_station(st->inode))
        (void)node_send_down(st, kvbuf, kvlen, target, tlv, again);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* Attach the gateway's own configuration. Separate for the reason the relay's is: the table does not
   exist yet when the node layer is set up. Unused while the gateway is unmigrated. */
__attribute__((unused)) static void node_config_attach(node_state_t *const st, const iotdata_node_config_build_fn build, const iotdata_node_config_apply_fn apply) {
    st->config_build = build;
    st->config_apply = apply;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static void node_tick(node_state_t *const st, const uint32_t now_ms) {
    const int stale = iotdata_node_down_tick(&st->down, now_ms);
    if (stale > 0)
        PRINTF_INFO("node: %d held command(s) expired unclaimed (ttl=%" PRIu32 "s)\n", stale, iotdata_node_down_ttl_ms(&st->down) / 1000u);
    /* ARMED ON THE FIRST PASS AND NOT AT ATTACH, so the schedule starts from the loop's own clock --
       the rule this tree states everywhere about now_ms, and the reason the startup burst used to
       be a flag tested right here. */
    if (!st->schedule_begun) {
        st->schedule_begun = true;
        /* AND WHATEVER STARTUP WROTE IS ALREADY IN WHAT WE ARE ABOUT TO ARM. The config file's
           `node-report-*` rows are settings writes, so by the time the first tick runs the dirty
           mask names every subject the operator configured -- and begin() is about to reset all of
           their timing anyway. Taken and discarded: otherwise the arm is immediately undone by the
           reset below, which cleared the AT_STARTUP pending bit begin() had just set, and the
           node announced nothing. Found by the gateway's own suite the moment the mask existed. */
        (void)iotdata_node_settings_dirty_take();
        iotdata_node_schedule_begin(st->inode, now_ms, (uint32_t)st->start_time);
    }
    /* SETTINGS REPORTS ITS OWN CHANGES: the module keeps the flag, this turns it into one
       notification with the pass's clock, and SETTINGS' own ON_CHANGE rule decides whether and when
       anything goes. A write from the console, from a `node-` config key or off the air all land
       here, because all three go through the settings module. */
    {
        /* THE SUBJECTS A WRITE TOUCHED, which the scheduler needs before the notification: their
           rules are new instructions and must not inherit the previous occupants' clocks. */
        const uint32_t moved = iotdata_node_settings_dirty_take();
        if (moved != 0u) {
            iotdata_node_schedule_rules_changed(st->inode, moved, now_ms);
            iotdata_node_schedule_changed(st->inode, IOTDATA_NODE_TLV_SETTINGS, 0, now_ms);
        }
    }
    /* and the one STATUS fact that is a threshold rather than a running number */
    iotdata_node_status_persist_tick(st->inode, st->state, now_ms);
    (void)iotdata_node_schedule_tick(st->inode, now_ms);
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* Where a CONTENT TLV goes. Separate from node_begin() because the offers table is set up after
   it, for the reason gateway_content_attach() gives. */
__attribute__((unused)) static void node_content_attach(node_state_t *const st, const node_content_handler_t fn, const node_content_request_fn request, const node_inventory_fn inventory, const node_content_status_fn content_status) {
    assert(st);
    st->content = fn;
    st->content_request = request;
    st->inventory = inventory;
    st->content_status = content_status;
}

static void node_settings_attach(node_state_t *st, iotdata_node_settings_t *settings, iotdata_node_state_t *state, void (*filters)(void *, const iotdata_node_settings_t *), void *filters_ctx) {
    assert(st);
    st->settings = settings;
    st->state = state;
    /* AND WHOSE FILTER TABLE, for the schedule's reason exactly: the policy is in the settings and
       the live table is the gateway's, a layer above this one, so it is told rather than reached
       for. A setting with nothing to apply it to would read back correctly and do nothing. */
    st->filters = filters;
    st->filters_ctx = filters_ctx;
    /* WHOSE RULES AND WHOSE EMITTER. The gateway never calls iotdata_node_attach(), so the
       scheduler cannot reach either through the node's params: it is told, here, once. */
    iotdata_node_schedule_attach(st->inode, settings, node_schedule_report, st);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* What the radio will take. Optional and separate from node_begin() because it is the APPLICATION's
   answer -- only it holds the driver's configuration -- and because the gateway's own test harness
   drives this layer with no radio at all (I.21). */
static void node_room_attach(node_state_t *st, node_room_handler_t room) {
    st->room = room;
}

static bool node_begin(node_state_t *st, iotdata_node_t *const inode, const iotdata_node_version_caps_t *caps, buffer_pool_t *pool, node_tx_handler_t tx, node_control_handler_t control, node_status_mesh_handler_t status_mesh,
                       node_table_count_handler_t table_count, node_table_row_handler_t table_row, const uint8_t *control_actions, const uint8_t control_actions_count, const char *topic_prefix) {
    assert(st && pool && tx && topic_prefix);
    st->inode = inode;
    st->caps = caps;
    st->pool = pool;
    st->tx = tx;
    st->control = control;
    st->status_mesh = status_mesh;
    st->table_count = table_count;
    st->table_row = table_row;
    st->control_actions = control_actions;
    st->control_actions_count = control_actions_count;
    st->start_time = hw_clock();
    iotdata_node_down_init(&st->down, pool);
    /* WHOSE BUILDERS (X1): said here, in begin(), because this layer has its own answers whether or
       not it has settings yet -- node_settings_attach() runs later and most callers skip it. */
    iotdata_node_build_attach(st->inode, node_build_table, st);
    snprintf(st->topic_from, sizeof(st->topic_from), "%s" IOTDATA_NODE_MQTT_MANAGE_TOPIC_FROM, topic_prefix);
    PRINTF_INFO("node: station=%03" PRIX16 ", responses on %s/<station>\n", iotdata_node_station(st->inode), st->topic_from);
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void node_end(__attribute__((unused)) node_state_t *st) {
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------
