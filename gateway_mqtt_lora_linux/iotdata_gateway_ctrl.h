
// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#include <cjson/cJSON.h>

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* Staged commands waiting for the main loop. Bounded on purpose: they come out of the same pool
   the receive path draws from, so an operator hammering the request topic must not be able to
   starve it. A full queue is an answer ("busy"), not a silent overwrite. */
/* At least IOTDATA_NODE_CONTROL_TARGETS_MAX: one request may name several stations and each becomes its
   own DOWN frame, so a queue shorter than the target limit could never stage a full request. */
#define CTRL_QUEUE_MAX          IOTDATA_NODE_CONTROL_TARGETS_MAX
/* The largest CONTROL payload one command builds: `reports` is the widest, a flag per report type. */
#define CTRL_PAYLOAD_MAX        IOTDATA_NODE_CONTROL_BUILD_MAX /* the vocabulary's own bound: a flat 32 was one character of manifest name short */
/* A config write is bigger: several [id|type][value] records, bounded by what one frame can carry. */
#define CTRL_PAYLOAD_CONFIG_MAX IOTDATA_TLV_VALUE_MAX
#define CTRL_QUEUE_TTL_MS       30000 /* a command nobody could send in 30s is stale, not queued */

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* What a staged payload IS, so the drain knows which TLV to put it in. A command is a CONTROL kvr;
   a config write is a CONFIG record stream, because a write is not a verb and does not need one. */
#define CTRL_TAG_CONTROL        1
#define CTRL_TAG_CONFIG         2
/* A settings write is the third of them, and it is a SETTINGS kvr for the same reason a config write
   is a CONFIG one: a write is not a verb. See iotdata_node_settings_apply(). */
#define CTRL_TAG_SETTINGS       3
/* AND A QUESTION IS THE FOURTH (2026-11-27). It used to be staged as CTRL_TAG_CONTROL, because a
   question and a command were the same TLV; since the split they are not, and WHICH of the two a
   word is belongs to the vocabulary rather than to this queue -- so the tag comes from
   iotdata_node_control_tlv() via ctrl_tag_of_command() below, never from a guess here. */
#define CTRL_TAG_REQUEST        4

// -----------------------------------------------------------------------------------------------------------------------------------------

static const char *ctrl_tag_name(const uint8_t tag) {
    switch (tag) {
    case CTRL_TAG_REQUEST:
        return "REQUEST";
    case CTRL_TAG_CONTROL:
        return "CONTROL";
    case CTRL_TAG_CONFIG:
        return "CONFIG";
    case CTRL_TAG_SETTINGS:
        return "SETTINGS";
    default:
        return "NONE";
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* The TLV a tag travels as. */
static uint8_t ctrl_tag_tlv(const uint8_t tag) {
    switch (tag) {
    case CTRL_TAG_CONFIG:
        return (uint8_t)IOTDATA_NODE_TLV_CONFIG;
    case CTRL_TAG_SETTINGS:
        return (uint8_t)IOTDATA_NODE_TLV_SETTINGS;
    case CTRL_TAG_REQUEST:
        return (uint8_t)IOTDATA_NODE_TLV_REQUEST;
    default:
        return (uint8_t)IOTDATA_NODE_TLV_CONTROL;
    }
}

/* AND THE INVERSE, FOR ONE WORD OF THE VOCABULARY: the tag a resolved command stages under. The
   vocabulary owns the question-or-verb distinction, so this asks it rather than reading the command
   struct's fields -- which is the whole point of iotdata_node_control_tlv(). */
static uint8_t ctrl_tag_of_command(const iotdata_node_control_command_t *const c) {
    return (iotdata_node_control_tlv(c) == (uint8_t)IOTDATA_NODE_TLV_REQUEST) ? (uint8_t)CTRL_TAG_REQUEST : (uint8_t)CTRL_TAG_CONTROL;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* THE QUEUE'S KEY IS THE CALLER'S OWN -- d_module_buffers.h keeps it a plain uint32_t and never
   reads it -- and this caller spends 12 of those 32 bits on a station id. Bit 16 carries the other
   thing the drain has to know: whether the operator asked for this frame to be minted DISTINCT.
 *
 * PACKED RATHER THAN PLUMBED because the queue is the only thing standing between the staging
 * above and node_send_down(), and a parallel array indexed by slot would be a second structure to
 * keep in step with the first -- the kind that goes wrong when a slot is reused. One key, one
 * owner, two accessors, and the station keeps the low half untouched so a key still READS as a
 * station in a debugger. */
#define CTRL_KEY_AGAIN (1u << 16)

static inline uint32_t ctrl_key_make(const uint16_t target, const bool again) {
    return (uint32_t)target | (again ? CTRL_KEY_AGAIN : 0u);
}
static inline uint16_t ctrl_key_target(const uint32_t key) {
    return (uint16_t)(key & 0xFFFFu);
}
static inline bool ctrl_key_again(const uint32_t key) {
    return (key & CTRL_KEY_AGAIN) != 0u;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

typedef struct {
    iotdata_node_t *inode;
    char topic_req[128];
    buffer_pool_t *pool;
    /* Staging queue: produced by the mqtt-thread callback, drained by the main loop. Everything
       the callback wants done goes through here, because the mosquitto thread must not touch the
       radio or any of the node/mesh state the main loop owns.
       A QUEUE and not a single slot, because each request is a deliberate operator action and they
       are not interchangeable: three commands aimed at three stations must all arrive, and a slot
       delivers only the last. Ordering is by arrival -- `due_ms` is when the request landed, so
       they come back out in the order they were sent.
       This is the pool's cross-thread HANDOFF case: the callback acquires a buffer and builds the
       CONTROL payload in it, the main loop takes the handle and releases it. Only one thread ever
       holds a given buffer, so there is no moment where both sides touch the bytes. Neither the
       pool nor the queue needs a mutex HERE, because both carry their own (see the BUFFER_LOCK_*
       macros in iotdata_gateway.c) -- which is why this state has no lock of its own.
       The target station travels as the queue entry's key; the length lives in the buffer. */
    buffer_queue_t queue;
    buffer_queue_entry_t queue_slot[CTRL_QUEUE_MAX];
    node_state_t *node; /* where a drained command goes: the tick needs no more of it than node_on_mqtt() */
    survey_state_t *survey;
    trace_state_t *trace;
    char topic_from[128];
    char _buffer_resp[244];
    char _buffer_blackbox_rec[BLACKBOX_LINE_MAX];
    /* stats (the queue keeps its own: added, expired, rejected) */
    uint32_t stat_req_rx, stat_req_bad;
    /* WHERE THOSE TWO GET REPORTED (I.32). They are counted here and were readable nowhere but a
       unit test, so "did the operator's request arrive?" had no answer from outside the process --
       which is the question a dump-time outage turns on. stat is included BELOW ctrl, so this is a
       downward edge and the push is the right direction; stat cannot read up into us. */
    stat_state_t *stat;
} ctrl_state_t;

/* The mosquitto message callback has no user-data argument, so the state is reached
   through this file-scope pointer, set in ctrl_begin. */
static ctrl_state_t *g_ctrl = NULL;

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/* Management messages are JSON under the management subtree (IOTDATA_NODE_MQTT_MANAGE_TOPIC_FROM),
   one level down per station -- `<prefix>/manage/from/<station>` -- sharing that subtree with the
   node reports. THE SUFFIX IS THE HEX OF THE PAYLOAD'S `station` (gateway_topic_for_station),
   so the topic and the body cannot disagree, and the field stays in the payload because a message
   that ends up in a log or a database should still say who it came from.
   Text that used to be published bare -- a blackbox status line, a record,
   an error -- is now a field, so a client parses one shape instead of sniffing at payloads.
 *
 * "type" is the KIND of message -- not whether anyone asked for it, which the gateway does not
 * always know (see the topic note in iotdata_node_control.h):
 *   node   a node TLV report          (+ "tlv", "data")   -- see node_publish_from; a CONFIG's
 *          "data" is {"rows":[{"id","type","value"}]}, the shape conf-set takes
 *   diag   diagnostic output          (+ "source", and "text" or "index"/"record")
 *   error  the request was not usable (+ "text")
 * and "station" is always the node the message is from, which for these is this gateway.
 *
 * A diag response names its SOURCE, because the blackbox recorder is one possible diagnostic and
 * not the definition of one: a different recorder, or a remote node's DIAGNOSTICS TLV, is the same
 * class of answer from a different place. The payload stays a string -- decoding a blackbox record
 * needs the @blackbox definitions header, which the client has and the gateway does not. */
#define CTRL_DIAG_SOURCE "blackbox" /* the recorder this gateway happens to run */

static void ctrl_respond(ctrl_state_t *const st, cJSON *const root) {
    if (root) {
        const uint16_t station = iotdata_node_station(st->inode);
        cJSON_AddNumberToObject(root, "station", (double)station);
        char *const out = cJSON_PrintUnformatted(root);
        if (out) {
            char topic[GW_TOPIC_STATION_MAX];
            (void)mqtt_send(gateway_topic_for_station(topic, sizeof(topic), st->topic_from, station), out, (int)strlen(out));
            free(out);
        }
        cJSON_Delete(root);
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static cJSON *ctrl_respond_begin(const char *const type, const char *const cmd) {
    cJSON *const root = cJSON_CreateObject();
    if (root) {
        cJSON_AddStringToObject(root, "type", type);
        cJSON_AddStringToObject(root, "cmd", cmd);
    }
    return root;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* The SOURCE is a parameter because the envelope above says it is one: the recorder is a
   diagnostic and not the definition of one, and the content store is a second place the same class
   of answer comes from. A client reads "source" rather than guessing from the text. */
static void ctrl_respond_diag_source(ctrl_state_t *const st, const char *const source, const char *const cmd, const char *const text) {
    cJSON *const root = ctrl_respond_begin("diag", cmd);
    if (root) {
        cJSON_AddStringToObject(root, "source", source);
        cJSON_AddStringToObject(root, "text", text);
        ctrl_respond(st, root);
    }
}

static void ctrl_respond_diag(ctrl_state_t *const st, const char *const cmd, const char *const text) {
    ctrl_respond_diag_source(st, CTRL_DIAG_SOURCE, cmd, text);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_respond_diag_record(ctrl_state_t *const st, const char *const cmd, const int index, const char *const record) {
    cJSON *const root = ctrl_respond_begin("diag", cmd);
    if (root) {
        cJSON_AddStringToObject(root, "source", CTRL_DIAG_SOURCE);
        cJSON_AddNumberToObject(root, "index", index);
        cJSON_AddStringToObject(root, "record", record);
        ctrl_respond(st, root);
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_respond_error(ctrl_state_t *const st, const char *const cmd, const char *const text) {
    cJSON *const root = ctrl_respond_begin("error", cmd);
    if (root) {
        cJSON_AddStringToObject(root, "text", text);
        ctrl_respond(st, root);
    }
    PRINTF_ERROR("ctrl: %s: %s\n", cmd, text);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_diag_enable(const bool on) {
    ctrl_state_t *const st = g_ctrl;
    iotdata_node_diagnostics_enable(on);
    ctrl_respond_diag(st, on ? "diag-enable" : "diag-disable", on ? "enabled" : "disabled");
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_diag_clear(void) {
    ctrl_state_t *const st = g_ctrl;
    iotdata_node_diagnostics_clear();
    ctrl_respond_diag(st, "diag-clear", "cleared");
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_diag_dump(void) {
    ctrl_state_t *const st = g_ctrl;
    /* BOUNDED BY WHAT WAS THERE WHEN IT WAS ASKED (I.11), and this path wanted it for a second
       reason: it walks the WHOLE store in one synchronous loop, and the gateway's backend is a
       FILE that grows for the life of the service. The budget is also its ceiling. */
    size_t cur = 0;
    uint32_t budget = 0;
    int n = 0;
    while (iotdata_node_diagnostics_pull(&cur, &budget, st->_buffer_blackbox_rec, sizeof(st->_buffer_blackbox_rec)) > 0)
        ctrl_respond_diag_record(st, "diag-dump", n++, st->_buffer_blackbox_rec);
    ctrl_respond_diag(st, "diag-dump", snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "dumped %d records", n));
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* `diag-drop` -- THE DELIBERATE-LOSS RULES (iotdata_node_drop.h) AT THE GATEWAY'S OWN DOOR.
 *
 * WHY THE GATEWAY NEEDED ONE AT ALL. It is the HOLDER in every transfer the bench runs, and a
 * holder is half of each failure mode: an answer that is never sent, a burst that stops in the
 * middle, an advertisement that never goes out, a request that is never heard. Every one of those
 * was unreachable while only the esp32 nodes could be armed -- the requester's end can lose an
 * answer it RECEIVED, which looks the same to the requester and nothing like the same to the
 * holder, whose counters then claim frames it never put on the air.
 *
 * AND WHY THROUGH MQTT RATHER THAN A CONSOLE, which is the whole reason this function exists
 * instead of a line in s_gateway_cons: the gateway's console is STDIN (d_console_linux.h), and
 * under a service manager nobody is typing at it -- `console_line_read` simply never has a byte.
 * The control channel is this process's only door, so that is where the verb goes. The relay's is
 * `diag drop` at its console because that is the relay's only door; the words are identical
 * because they are the same words -- see THE VOCABULARY, ONCE, FOR EVERY DOOR in
 * iotdata_node_drop.h. Nothing here parses anything.
 *
 * ONE RESPONSE PER LINE, following diag-dump rather than the single-text commands: four armed rules
 * do not fit in _buffer_resp, and a reply that silently truncated the rule a suite is about to
 * assert on would be the worst possible failure for an instrument whose entire job is to be
 * checkable. */
static void _ctrl_diag_drop_say(const char *const line) {
    ctrl_respond_diag_source(g_ctrl, "drop", "diag-drop", line);
}

/* WORDS, NOT A RULE STRUCT, on the wire between the tool and here. A JSON object with a field per
   rule attribute would be a second grammar to keep in step with the console's -- and the drift
   would not show up as a build failure but as a rule that means something slightly different
   depending on which node it was armed on. So the payload carries the operator's words and this
   does nothing but hand them over.
 *
 * EITHER AN ARRAY OR ONE STRING, because both have a real caller: the control tool sends an array
   (it already has the words split), and a person with mosquitto_pub sends a string. */
#define CTRL_DROP_WORDS_MAX 12
#define CTRL_DROP_WORD_MAX  24

static void ctrl_diag_drop(const cJSON *const root) {
    char words[CTRL_DROP_WORDS_MAX][CTRL_DROP_WORD_MAX];
    char *argv[CTRL_DROP_WORDS_MAX];
    int argc = 0;
    const cJSON *const jr = cJSON_GetObjectItem(root, "rule");
    if (cJSON_IsArray(jr)) {
        const cJSON *e = NULL;
        cJSON_ArrayForEach(e, jr) {
            if (argc >= CTRL_DROP_WORDS_MAX)
                break;
            if (cJSON_IsString(e) && e->valuestring) {
                (void)snprintf(words[argc], sizeof(words[0]), "%s", e->valuestring);
                argv[argc] = words[argc];
                argc++;
            }
        }
    } else if (cJSON_IsString(jr) && jr->valuestring) {
        /* SPLIT ON OUR OWN COPY, since strtok writes into what it is given and the cJSON string is
           the parsed document's. */
        char buf[CTRL_DROP_WORDS_MAX * CTRL_DROP_WORD_MAX];
        (void)snprintf(buf, sizeof(buf), "%s", jr->valuestring);
        for (char *w = strtok(buf, " \t"); w != NULL && argc < CTRL_DROP_WORDS_MAX; w = strtok(NULL, " \t")) {
            (void)snprintf(words[argc], sizeof(words[0]), "%s", w);
            argv[argc] = words[argc];
            argc++;
        }
    }
    /* NO WORDS IS NOT AN ERROR: it is the question "what is armed, and what has it done", which is
       the half of this verb a suite reads rather than writes. */
    iotdata_node_drop_command(argc, argv, _ctrl_diag_drop_say);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* `diag-trace` -- THE DECODED FRAME TRACE (iotdata_node_trace.h) AT THE GATEWAY'S OWN DOOR.
 *
 * AND IT IS `diag-trace` AND NOT `trace` BECAUSE THAT NAME IS TAKEN, by the mesh PATH trace a few
 * hundred lines above -- a different feature answering a different question ("which hops did a
 * record take") and already on this channel. Two verbs called `trace` on one door would be the
 * vocabulary drift this tree keeps paying for, so the frame trace wears the `diag-` prefix that
 * `diag-drop` established: these are the node's own diagnostic state, never a frame addressed to a
 * station. The relay's console has no such clash, so there it is plain `diag trace`.
 *
 * ON/OFF ONLY. The console's version reports when given no argument and so does this, because the
 * question "is it on, and is it seeing anything" is the one a suite asks. */
static void _ctrl_diag_trace_say(const char *const line) {
    ctrl_respond_diag_source(g_ctrl, "trace", "diag-trace", line);
}

/* WORDS, NOT A BOOLEAN, for the reason `diag-drop` spells out above: the console says
 * `diag trace on` and this door must say the same thing, or the two drift into meaning slightly
 * different things on different nodes. The first draft of this took `{"enabled": true}` -- a second
 * grammar, invented here, for a verb whose grammar already existed.
 *
 * THE FIELD IS `rule` because that is the control tool's generic words channel, named after its
 * first user rather than its purpose. Renaming it would break `diag-drop` for no gain; what matters
 * is that one list of words leaves the operator and no one re-interprets it on the way. */
static void ctrl_diag_trace(const cJSON *const root) {
    const cJSON *const jr = cJSON_GetObjectItem(root, "rule");
    const cJSON *first = NULL;
    if (cJSON_IsArray(jr))
        first = cJSON_GetArrayItem(jr, 0);
    else if (cJSON_IsString(jr))
        first = jr;
    if (cJSON_IsString(first) && first->valuestring) {
        if (!strcmp(first->valuestring, "on"))
            iotdata_node_trace_set(true);
        else if (!strcmp(first->valuestring, "off"))
            iotdata_node_trace_set(false);
    }
    char buf[80];
    (void)snprintf(buf, sizeof(buf), "trace: %s, %" PRIu32 " line(s) so far -- lines go to this gateway's journal", iotdata_node_trace_enabled() ? "ON" : "off", iotdata_node_trace_lines());
    _ctrl_diag_trace_say(buf);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* `diag-send` -- THE BURST SENDER AT THE GATEWAY'S OWN DOOR, so the one node that hears everything
 * can also be measured as a TRANSMITTER. Same `diag-` prefix and same reasoning as `diag-trace`.
 *
 * ONE GRAMMAR, AND THAT IS THE WHOLE DESIGN OF THIS FUNCTION. The words are not parsed here: they
 * are handed to iotdata_node_diagnostics_send(), the same parser the relay's console calls, with the
 * module's emit sink REDIRECTED for the duration so its lines come back as this door's response.
 * `diag-drop` solved this by taking a say callback; the diagnostics module already had a settable
 * emitter that returns the previous one, so the seam existed and did not need widening.
 *
 * WHY IT MATTERS MORE THAN TIDINESS: a second parser here would be a second definition of
 * `frame <to|all> <bytes> [count] [gap_ms]`, and the control vocabulary has already rotted once on
 * exactly that (control/Makefile's `make check` exists because of it). A burst asked for over MQTT
 * and the same burst asked for over a console must mean the same thing, or a suite that measures one
 * and asserts about the other is measuring nothing. */
static void _ctrl_diag_send_say(const char *const line) {
    ctrl_respond_diag_source(g_ctrl, "send", "diag-send", line);
}

static void ctrl_diag_send(const cJSON *const root) {
    /* argv[0]/argv[1] ARE SYNTHESISED because the module's parser is a console parser: it expects
       the verb and subject it was called with, and reads a bare `diag send` (argc == 2) as "report".
       So an empty rule list here reports, exactly as typing `diag send` at a console does. */
    char *argv[8];
    char words[6][40];
    /* MUTABLE ARRAYS AND NOT CASTS FROM LITERALS. The parser takes `char **` because a console's
       argv is mutable by convention, and `(char *)"diag"` casts away const -- which the gateway
       build rejects outright, correctly: nothing here may hand a parser memory it must not write. */
    char verb[] = "diag";
    char subject[] = "send";
    int argc = 2;
    argv[0] = verb;
    argv[1] = subject;
    const cJSON *const jr = cJSON_GetObjectItem(root, "rule");
    if (cJSON_IsArray(jr)) {
        const int n = cJSON_GetArraySize(jr);
        for (int i = 0; i < n && argc < (int)(sizeof(argv) / sizeof(argv[0])); i++) {
            const cJSON *const w = cJSON_GetArrayItem(jr, i);
            if (!cJSON_IsString(w) || w->valuestring == NULL)
                continue;
            (void)snprintf(words[argc - 2], sizeof(words[0]), "%s", w->valuestring);
            argv[argc] = words[argc - 2];
            argc++;
        }
    } else if (cJSON_IsString(jr) && jr->valuestring != NULL) {
        (void)snprintf(words[0], sizeof(words[0]), "%s", jr->valuestring);
        argv[2] = words[0];
        argc = 3;
    }
    const iotdata_node_diagnostics_emit_fn was = iotdata_node_diagnostics_emit_set(_ctrl_diag_send_say);
    iotdata_node_diagnostics_send(argc, argv, (uint32_t)hw_time_ms());
    (void)iotdata_node_diagnostics_emit_set(was);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* A CONFIG WRITE, built from JSON into the [id|type][value] record stream the node expects.
 *
 * NUMERIC AND EXPLICITLY TYPED, both on purpose. The gateway does not resolve names: an id is what
 * travels, and the client nearest the operator is the one place that turns a name into one. That is
 * what keeps the gateway free of a name table it would otherwise have to keep in step with every
 * firmware in the fleet -- and what leaves the door open to a gateway on an ESP32.
 *
 * The type has to be stated because a write is not self-describing the way a read is: the node sends
 * id+type+value back, but nothing in "0x051 = 20" says whether 20 is a u8 or a u32, and the record
 * carries the type in its own header. `--config-set 0x051:u8=20`.
 *
 * Returns the bytes built, or 0 -- with `why` set to something an operator can act on.
 */
/* A SETTINGS WRITE, built from JSON into the kvr a node applies.
 *
 * THE RULE LISTS TRAVEL AS TEXT AND ARE PARSED HERE, which is the opposite of what a config write
 * does with its ids -- and the difference is the point. A config id has no grammar: the operator's
 * client turns a name into a number and the gateway stays free of a name table it would have to
 * keep in step with every firmware in the field. A rule list DOES have a grammar, and that grammar
 * already exists once, in C, in iotdata_node_settings.h, where the config file and the device
 * console both read it. A second copy in JavaScript is the drift this tree has already paid for
 * once with the control vocabulary: `make check` in control/ exists because that table rotted on a
 * rename. So the one parser parses, and the client sends the words.
 *
 * SUBJECTS BY NAME for the same reason -- iotdata_node_tlv_from_name() is generated off the type
 * table, so a type added there is addressable without anyone editing this.
 *
 * Returns the bytes built, or 0 -- with `why` set to something an operator can act on.
 */
/* AN APPLICATION CONTROL COMMAND, which had NO WAY TO BE SENT until this (2026-12-06).
 *
 * CONTROL is the application's type entire -- 256 keys, values the application shapes -- and the
 * control VOCABULARY is the platform's table, which by definition cannot name a key it does not
 * own. So the same hole CONFIG already had a lid for: `conf-set` writes rows this gateway has no
 * table for, because a write needs no vocabulary, only a key and some bytes. This is that, for
 * CONTROL. `raw` does not substitute: it still resolves its `cmd` against the platform table.
 *
 *   {"cmd":"ctrl-send","set":{"0x00":"03"}}      key 0x00, value 0x03
 *   {"cmd":"ctrl-send","set":{"0":""}}           key 0, no value -- a command that takes none
 *
 * THE VALUE IS HEX AND NOTHING ELSE, because this gateway cannot know what any key takes: a typed
 * grammar here would be inventing a contract on the application's behalf. The operator holds the
 * device's own documentation; this carries bytes. (The same answer, for the same reason, as a CONFIG
 * report rendering as hex.) */
static size_t ctrl_control_build(const cJSON *const root, uint8_t *const out, const size_t size, const char **const why) {
    const cJSON *const set = cJSON_GetObjectItem(root, "set");
    if (!cJSON_IsObject(set)) {
        *why = "ctrl-send needs a \"set\" object of <key>:<hex>, e.g. {\"0x00\":\"03\"}";
        return 0;
    }
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, out, size);
    bool any = false;
    const cJSON *e = NULL;
    cJSON_ArrayForEach(e, set) {
        if (e->string == NULL)
            continue;
        char *end = NULL;
        const long key = strtol(e->string, &end, 0);
        if (end == e->string || *end != '\0' || key < 0 || key > 0xFF) {
            *why = "an application control key is 0..255";
            return 0;
        }
        if (!cJSON_IsString(e) || e->valuestring == NULL) {
            *why = "a key's value is its argument bytes as HEX, or \"\" for a command that takes none";
            return 0;
        }
        uint8_t val[255];
        size_t vlen = 0;
        const char *h = e->valuestring;
        while (*h) {
            if (h[1] == '\0' || vlen >= sizeof(val)) {
                *why = "the value must be an even number of hex digits, and fit one kvr value";
                return 0;
            }
            char byte[3] = { h[0], h[1], '\0' };
            char *bend = NULL;
            const long b = strtol(byte, &bend, 16);
            if (bend != byte + 2) {
                *why = "the value must be hex digits";
                return 0;
            }
            val[vlen++] = (uint8_t)b;
            h += 2;
        }
        iotdata_kvr_add(&kv, (uint8_t)key, (vlen > 0) ? val : NULL, (uint8_t)vlen);
        any = true;
    }
    if (!any || kv.overflow) {
        *why = any ? "that does not fit one frame" : "ctrl-send needs at least one <key>:<hex>";
        return 0;
    }
    return kv.len;
}

static size_t ctrl_settings_build(const cJSON *const root, uint8_t *const out, const size_t size, const char **const why) {
    const cJSON *const set = cJSON_GetObjectItem(root, "set");
    if (!cJSON_IsObject(set)) {
        *why = "sett-set needs a \"set\" object, e.g. {\"station\":3867,\"status\":\"on-period:360m\"}";
        return 0;
    }
    iotdata_kvr_t kv;
    iotdata_kvr_init(&kv, out, size);
    bool any = false;
    const cJSON *e = NULL;
    cJSON_ArrayForEach(e, set) {
        if (e->string == NULL)
            continue;
        if (strcmp(e->string, "station") == 0) {
            const long v = cJSON_IsNumber(e) ? (long)e->valuedouble : (cJSON_IsString(e) ? strtol(e->valuestring, NULL, 0) : -1);
            if (v <= 0 || v > (long)IOTDATA_STATION_ASSIGNABLE_MAX) {
                *why = "station must be 1..4094";
                return 0;
            }
            iotdata_kvr_add_u16(&kv, IOTDATA_NODE_SETTINGS_STATION, (uint16_t)v);
            any = true;
            continue;
        }
        /* THE FILTER POLICY, which replaced `node-filters-update` and `node-filters-clear` when it
           became a setting (2026-12-06). The value is a comma-separated list of rows:
         *
         *     filter=<index>:<station>:<block|allow|none>[,...]      set, re-point or clear a row
         *     filter=                                               clear the operator's half
         *
         * EACH ROW IS ADDRESSED, which is the point: `filter=3:0x537:block` changes row 3 and says
         * nothing about any other, where the old verb could only restate the pairs it wanted.
         * `none` clears the row named, and an empty value clears all of the operator's rows -- the
         * application's half (index >= 0x80) is not writable from here at all. */
        if (strcmp(e->string, "filter") == 0) {
            if (!cJSON_IsString(e) || e->valuestring == NULL) {
                *why = "filter is <index>:<station>:<block|allow|none>[,...], or empty to clear";
                return 0;
            }
            if (e->valuestring[0] == '\0') {
                iotdata_kvr_add(&kv, IOTDATA_NODE_SETTINGS_FILTER, NULL, 0); /* the empty value: clear */
                any = true;
                continue;
            }
            const char *p = e->valuestring;
            while (*p) {
                char *end = NULL;
                const long index = strtol(p, &end, 0);
                if (end == p || *end != ':' || index < 0 || index >= (long)IOTDATA_NODE_SETTINGS_FILTER_INDEX_PROPRIETARY) {
                    *why = "a filter index is 0..127 -- 128 and up is the device's own half and is not writable";
                    return 0;
                }
                p = end + 1;
                const long station = strtol(p, &end, 0);
                if (end == p || *end != ':' || station < 0 || station > (long)IOTDATA_STATION_MAX) {
                    *why = "a filter row is <index>:<station>:<block|allow|none>";
                    return 0;
                }
                p = end + 1;
                uint8_t action;
                if (strncmp(p, "block", 5) == 0)
                    action = IOTDATA_NODE_CONTROL_NODE_FILTERS_BLOCK, p += 5;
                else if (strncmp(p, "allow", 5) == 0)
                    action = IOTDATA_NODE_CONTROL_NODE_FILTERS_ALLOW, p += 5;
                else if (strncmp(p, "none", 4) == 0)
                    action = IOTDATA_NODE_CONTROL_NODE_FILTERS_NONE, p += 4;
                else {
                    *why = "a filter action is block, allow or none";
                    return 0;
                }
                uint8_t rec[IOTDATA_NODE_SETTINGS_FILTER_ENTRY_SIZE];
                rec[0] = (uint8_t)index;
                rec[1] = (uint8_t)((uint16_t)station >> 8);
                rec[2] = (uint8_t)((uint16_t)station & 0xFFu);
                rec[3] = action;
                iotdata_kvr_add(&kv, IOTDATA_NODE_SETTINGS_FILTER, rec, (uint8_t)sizeof(rec));
                any = true;
                if (*p == ',')
                    p++;
                else if (*p != '\0') {
                    *why = "filter rows are comma-separated";
                    return 0;
                }
            }
            continue;
        }
        /* a subject's whole rule list, in the grammar the file and the console use */
        const int subject = iotdata_node_tlv_from_name(e->string);
        if (subject < 0) {
            *why = "that is not a reportable subject, nor \"station\" or \"filter\"";
            return 0;
        }
        if (!cJSON_IsString(e) || e->valuestring == NULL) {
            *why = "a subject's value is its rule list, as text";
            return 0;
        }
        iotdata_node_settings_rule_t rules[IOTDATA_NODE_SETTINGS_RULES_MAX];
        uint8_t n = 0;
        if (!iotdata_node_settings_rules_parse(e->valuestring, rules, &n)) {
            *why = "a rule is <trigger>[:<n>m][/<scope>[/<specific>]], comma-separated; `never` is a value";
            return 0;
        }
        /* THE RECORD THE WIRE CARRIES, packed here rather than by settings_pack, because that packs
           a whole block from a node's own table and this is a WRITE of one subject. The layout is
           the one iotdata_node_settings_apply() walks: [subject][rule...], each rule RULE_SIZE. */
        uint8_t rec[IOTDATA_NODE_SETTINGS_REPORT_HEAD + IOTDATA_NODE_SETTINGS_RULES_MAX * IOTDATA_NODE_SETTINGS_RULE_SIZE];
        size_t at = 0;
        rec[at++] = (uint8_t)subject;
        for (uint8_t i = 0; i < n; i++) {
            rec[at++] = rules[i].trigger;
            iotdata_node_settings_put_u16(rec, at, rules[i].period_m), at += 2u;
            iotdata_node_settings_put_u16(rec, at, rules[i].scope), at += 2u;
            iotdata_node_settings_put_u16(rec, at, rules[i].specific), at += 2u;
        }
        /* AN EMPTY LIST IS STILL A RECORD, and that is the whole reason omission and emptiness are
           different: `never` has to be sayable, and leaving the subject out says "do not touch it". */
        iotdata_kvr_add(&kv, IOTDATA_NODE_SETTINGS_REPORT, rec, (uint8_t)at);
        any = true;
    }
    if (!any) {
        *why = "nothing to write";
        return 0;
    }
    if (kv.overflow) {
        *why = "the write would not fit one frame";
        return 0;
    }
    return kv.len;
}

static size_t ctrl_config_build(const cJSON *const root, uint8_t *const out, const size_t size, const char **const why) {
    const cJSON *const set = cJSON_GetObjectItem(root, "set");
    if (!cJSON_IsArray(set) || cJSON_GetArraySize(set) == 0) {
        *why = "conf-set needs a non-empty \"set\" array of {id,type,value}";
        return 0;
    }
    size_t at = 0;
    const cJSON *e = NULL;
    cJSON_ArrayForEach(e, set) {
        const cJSON *const jid = cJSON_GetObjectItem(e, "id");
        const cJSON *const jty = cJSON_GetObjectItem(e, "type");
        const cJSON *const jvl = cJSON_GetObjectItem(e, "value");
        if (!cJSON_IsNumber(jid) || !cJSON_IsNumber(jty) || !cJSON_IsNumber(jvl)) {
            *why = "each entry needs numeric id, type and value";
            return 0;
        }
        const uint16_t id = (uint16_t)jid->valuedouble;
        const uint8_t type = (uint8_t)jty->valuedouble;
        const uint8_t w = iotdata_node_config_type_size(type);
        if (id > IOTDATA_NODE_CONFIG_ID_MAX || w == 0) {
            *why = "id out of range, or a type that has no fixed width";
            return 0;
        }
        if (at + IOTDATA_NODE_CONFIG_RECORD_HEAD + w > size) {
            *why = "the write would not fit one frame";
            return 0;
        }
        /* THE KVR RECORD: [key][vlen][value] since 2026-12-06, and the TYPE IS NOT SENT. The `type`
           member of the JSON is this tool's LOCAL statement of the value's WIDTH -- how many bytes
           to frame -- because this gateway has no row table for the target and must be told how wide
           the row is. The node reads the key against its OWN table and refuses a length that
           disagrees, which is the only place that knows the row's bounds anyway. */
        out[at++] = (uint8_t)id;
        out[at++] = w;
        /* Signed and float go in by their own bit pattern; everything else is the integer. The node
           re-reads it through its own table, so a value that disagrees with the row is refused
           THERE -- which is the only place that knows the bounds. */
        uint64_t raw;
        if (type == IOTDATA_NODE_CONFIG_TYPE_FLOAT) {
            const float f = (float)jvl->valuedouble;
            uint32_t bits;
            memcpy(&bits, &f, sizeof(bits));
            raw = bits;
        } else if (iotdata_node_config_type_is_signed(type))
            raw = (uint64_t)(int64_t)jvl->valuedouble;
        else
            raw = (uint64_t)jvl->valuedouble;
        for (uint8_t b = 0; b < w; b++)
            out[at++] = (uint8_t)(raw >> (8u * (w - 1u - b)));
    }
    return at;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_from_message(void *const ctx, const char *const topic __attribute__((unused)), const void *const payload, const int len) {
    ctrl_state_t *const st = (ctrl_state_t *)ctx;
    st->stat_req_rx++;
    cJSON *const root = cJSON_ParseWithLength((const char *)payload, (size_t)len);
    if (root) {
        iotdata_node_control_args_t args;
        const iotdata_node_control_command_t *const c = iotdata_node_control_encode_json(root, &args);
        const cJSON *const jc = cJSON_GetObjectItem(root, "cmd");
        const char *const cmd = (cJSON_IsString(jc) && jc->valuestring) ? jc->valuestring : "";
        /* A config write is not a command, so it does not come through iotdata_node_control_encode_json --
           it is a CONFIG TLV, and it only borrows this path's targeting and staging. */
        /* A survey is a MESH directive, not a node command: it is not addressed to a station and
           it does not travel as a DOWN frame, so it does not belong on the control path above. It
           only shares this channel, which is the operator's one way in. */
        const bool is_survey = (strcmp(cmd, "survey") == 0);
        const bool is_survey_cancel = (strcmp(cmd, "survey-cancel") == 0);
        const bool is_config_set = (strcmp(cmd, "conf-set") == 0);
        const bool is_settings_set = (strcmp(cmd, "sett-set") == 0);
        /* AN APPLICATION CONTROL COMMAND, staged exactly as the two writes are: it needs this path's
           targeting and queueing and none of its vocabulary. */
        const bool is_control_send = (strcmp(cmd, "ctrl-send") == 0);
        const bool is_trace = (strcmp(cmd, "trace") == 0);
        /* AND THE DELIBERATE-LOSS RULES, which are this node's own state and go nowhere: a drop
           rule is not addressed to a station and never becomes a DOWN frame, so like `survey` it
           shares this channel only because it is the operator's one way in. */
        const bool is_diag_drop = (strcmp(cmd, "diag-drop") == 0);
        /* AND THE FRAME TRACE, the same kind of thing: local state, no station, no down frame. */
        const bool is_diag_trace = (strcmp(cmd, "diag-trace") == 0);
        /* AND THE BURST SENDER, local state again -- the frames it emits are built by the
           diagnostics module and are not this command becoming a down frame. */
        const bool is_diag_send = (strcmp(cmd, "diag-send") == 0);
        /* "I KNOW THIS IS A REPEAT AND I MEAN IT." An operator re-sending a command that seemed not
           to arrive is sending bytes every dedup table between here and the node has already seen,
           and each will throw it -- for thirty seconds where we reach the node directly, for a DAY
           where a relay is holding it. This flag appends a DISCRIMINATOR so the frame is a new down
           by construction (iotdata_node_down.h, and NOTES_ISSUES.md I.8).
         *
         * IT APPLIES TO ANY COMMAND, which is why it is read here beside `cmd` rather than inside
         * one builder: the question "did that land?" is the same question whatever was sent, and a
         * flag that worked on ctrl-send but not on a vocabulary verb would be the worse kind of
         * surprise. A survey is the exception by construction -- it is not a down frame at all. */
        const cJSON *const ja = cJSON_GetObjectItem(root, "again");
        const bool again = cJSON_IsTrue(ja);
        if (is_diag_drop) {
            ctrl_diag_drop(root);
        } else if (is_diag_trace) {
            ctrl_diag_trace(root);
        } else if (is_diag_send) {
            ctrl_diag_send(root);
        } else if (is_trace) {
            /* leg defaults to UP, which is the common question ("how does this node reach me") and
               the one that needs no answer frame: the record ends here and is published. DOWN ends
               at the subject instead, so it defaults to asking for an answer -- without one the
               operator has asked a question of a node that will only write it to its own log. */
            const cJSON *const jst = cJSON_GetObjectItem(root, "station");
            const cJSON *const jleg = cJSON_GetObjectItem(root, "leg");
            const cJSON *const jmode = cJSON_GetObjectItem(root, "mode");
            const cJSON *const jresp = cJSON_GetObjectItem(root, "respond");
            const cJSON *const jid = cJSON_GetObjectItem(root, "id");
            const uint16_t station = cJSON_IsString(jst) ? (uint16_t)strtoul(jst->valuestring, NULL, 16) : (cJSON_IsNumber(jst) ? (uint16_t)jst->valuedouble : 0u);
            const bool down = cJSON_IsString(jleg) && strcmp(jleg->valuestring, "down") == 0;
            const bool one = cJSON_IsString(jmode) && strcmp(jmode->valuestring, "one") == 0;
            const bool respond = cJSON_IsBool(jresp) ? cJSON_IsTrue(jresp) : down;
            const uint16_t id = cJSON_IsNumber(jid) ? (uint16_t)((uint16_t)jid->valuedouble & 0x0FFFu) : (cJSON_IsString(jid) ? (uint16_t)(strtoul(jid->valuestring, NULL, 16) & 0x0FFFu) : trace_next_id(st->trace));
            const char *why = "busy";
            if (trace_request(st->trace, id, station, down, one, respond, &why)) {
                cJSON *const r = ctrl_respond_begin("trace", cmd);
                if (r) {
                    cJSON_AddStringToObject(r, "text",
                                            snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "directive %03lX: %s trace of %03lX, %s paths%s", (unsigned long)id, down ? "downward" : "upward", (unsigned long)station,
                                                            one ? "single" : "all", respond ? ", answer requested" : ""));
                    ctrl_respond(st, r);
                }
                PRINTF_INFO("ctrl: trace %03" PRIX16 " -> station=%03" PRIX16 " leg=%s mode=%s respond=%d\n", id, station, down ? "down" : "up", one ? "one" : "all", (int)respond);
            } else {
                ctrl_respond_error(st, cmd, why);
                st->stat_req_bad++;
            }
        } else if (is_survey || is_survey_cancel) {
            const char *why = "busy";
            if (is_survey_cancel) {
                const cJSON *const jid = cJSON_GetObjectItem(root, "id");
                const bool all = !cJSON_IsString(jid) && !cJSON_IsNumber(jid);
                const uint16_t id = all ? 0u : (uint16_t)(cJSON_IsString(jid) ? strtoul(jid->valuestring, NULL, 16) : (unsigned long)jid->valuedouble);
                if (survey_cancel(st->survey, id, all, &why)) {
                    cJSON *const r = ctrl_respond_begin("survey", cmd);
                    if (r) {
                        cJSON_AddStringToObject(r, "text", all ? "cancelled every survey" : snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "cancelled directive %03lX", (unsigned long)id));
                        ctrl_respond(st, r);
                    }
                } else {
                    ctrl_respond_error(st, cmd, why);
                    st->stat_req_bad++;
                }
            } else {
                uint16_t stations[GW_SURVEY_STATIONS_MAX];
                int count = 0;
                const cJSON *const js = cJSON_GetObjectItem(root, "stations");
                if (cJSON_IsArray(js)) {
                    const cJSON *e = NULL;
                    cJSON_ArrayForEach(e, js) {
                        if (count >= (int)(sizeof(stations) / sizeof(stations[0])))
                            break;
                        if (cJSON_IsString(e) && e->valuestring)
                            stations[count++] = (uint16_t)strtoul(e->valuestring, NULL, 0);
                        else if (cJSON_IsNumber(e))
                            stations[count++] = (uint16_t)e->valuedouble;
                    }
                }
                const cJSON *const jd = cJSON_GetObjectItem(root, "duration");
                const cJSON *const jb = cJSON_GetObjectItem(root, "batch");
                const cJSON *const jid = cJSON_GetObjectItem(root, "id");
                const uint16_t duration_m = cJSON_IsNumber(jd) ? (uint16_t)jd->valuedouble : 10u;
                const uint16_t batch_s = cJSON_IsNumber(jb) ? (uint16_t)jb->valuedouble : 30u;
                const uint16_t id = cJSON_IsNumber(jid) ? (uint16_t)((uint16_t)jid->valuedouble & 0x0FFFu) : (cJSON_IsString(jid) ? (uint16_t)(strtoul(jid->valuestring, NULL, 16) & 0x0FFFu) : survey_next_id(st->survey));
                if (survey_request(st->survey, id, duration_m, batch_s, stations, count, &why)) {
                    cJSON *const r = ctrl_respond_begin("survey", cmd);
                    if (r) {
                        cJSON_AddStringToObject(r, "text",
                                                snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "directive %03lX: %d station(s), %um lifetime, %us window (%d running here)", (unsigned long)id, count, (unsigned)duration_m,
                                                                (unsigned)batch_s, survey_count(st->survey)));
                        ctrl_respond(st, r);
                    }
                    PRINTF_INFO("ctrl: survey %03" PRIX16 " -> %d station(s), duration=%um batch=%us\n", id, count, (unsigned)duration_m, (unsigned)batch_s);
                } else {
                    ctrl_respond_error(st, cmd, why);
                    st->stat_req_bad++;
                }
            }
        } else if (is_config_set || is_settings_set || is_control_send) {
            /* THE SAME STAGING FOR ALL THREE, because none of them is a command from the vocabulary:
               build the payload, address it, queue it, and let the drain put it in the TLV the tag
               names. They differ only in which builder runs and which TLV it travels as. */
            const char *why = is_settings_set ? "bad sett-set" : (is_control_send ? "bad ctrl-send" : "bad conf-set");
            uint8_t built[CTRL_PAYLOAD_CONFIG_MAX];
            const size_t n = is_settings_set ? ctrl_settings_build(root, built, sizeof(built), &why) : (is_control_send ? ctrl_control_build(root, built, sizeof(built), &why) : ctrl_config_build(root, built, sizeof(built), &why));
            uint16_t target = IOTDATA_STATION_BROADCAST;
            const cJSON *const jt = cJSON_GetObjectItem(root, "target");
            if (cJSON_IsString(jt) && jt->valuestring)
                target = (uint16_t)strtoul(jt->valuestring, NULL, 0);
            else if (cJSON_IsNumber(jt))
                target = (uint16_t)jt->valuedouble;
            if (n == 0) {
                ctrl_respond_error(st, cmd, why);
                st->stat_req_bad++;
            } else {
                const buffer_handle_t h = buffer_acquire(st->pool);
                const uint32_t now_ms = hw_time_ms();
                if (h == BUFFER_NONE) {
                    ctrl_respond_error(st, cmd, "no frame buffer");
                    st->stat_req_bad++;
                } else {
                    (void)buffer_write(st->pool, h, built, (uint16_t)n);
                    const uint8_t tag = is_settings_set ? (uint8_t)CTRL_TAG_SETTINGS : (is_control_send ? (uint8_t)CTRL_TAG_CONTROL : (uint8_t)CTRL_TAG_CONFIG);
                    if (buffer_queue_add(&st->queue, h, now_ms, now_ms + CTRL_QUEUE_TTL_MS, tag, ctrl_key_make(target, again)))
                        PRINTF_INFO("ctrl: %s target=%03" PRIX16 " -> %zu byte %s%s\n", cmd, target, n, is_settings_set ? "settings" : (is_control_send ? "control" : "config"), again ? ", again" : "");
                    else {
                        ctrl_respond_error(st, cmd, "busy: nothing staged");
                        st->stat_req_bad++;
                    }
                    buffer_unref(st->pool, h);
                }
            }
        } else if (c) {
            /* Built ONCE: every target gets the same payload and differs only in where the DOWN
               frame is addressed, so the fan-out is a copy per target rather than a rebuild. */
            uint8_t built[CTRL_PAYLOAD_MAX];
            iotdata_kvr_t kv;
            iotdata_kvr_init(&kv, built, sizeof(built));
            (void)iotdata_node_control_build(&kv, c, &args);
            const size_t n = kv.overflow ? 0u : kv.len;
            if (n > 0) {
                /* Room for ALL of them, checked before any are staged: half a fan-out is worse
                   than none, because nothing downstream can say which stations got it. */
                if (args.targets_overflow) {
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "too many targets (at most %u)", (unsigned)IOTDATA_NODE_CONTROL_TARGETS_MAX));
                    st->stat_req_bad++;
                } else if (args.contents_overflow) {
                    /* FOR THE TARGETS' REASON, one layer in: a selection cut down to fit would be
                       answered in full, so the answer would describe a question nobody asked (§15). */
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "too many content ids (at most %u)", (unsigned)IOTDATA_NODE_CONTROL_CONTENTS_MAX));
                    st->stat_req_bad++;
                } else if (args.keys_overflow) {
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "too many keys (at most %u)", (unsigned)IOTDATA_NODE_CONTROL_KEYS_MAX));
                    st->stat_req_bad++;
                } else if (args.scope_unknown[0] != '\0') {
                    /* THE SAME RULE AS THE KEY BELOW, and it arrived later only because nobody had
                       asked the scope axis the question: refused and NAMED, never dropped. A scope
                       that resolves to nothing is indistinguishable from an absent one, and absent
                       means the subject's DEFAULT -- so a dropped scope word WIDENS the answer
                       instead of narrowing it, and `stat node,sideways` came back as the default
                       three groups looking exactly like a correct reply. */
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "'%s' is not a scope", args.scope_unknown));
                    st->stat_req_bad++;
                } else if (args.keys_unknown[0] != '\0') {
                    /* NAMED, NOT COUNTED, and refused rather than dropped: a selection missing a
                       word is a narrower question that comes back answered in full confidence.
                       The subject is in the message because the same word can be a key of another
                       subject -- "image" is both a VERSION key and a STATUS one. */
                    const char *const subj = iotdata_node_tlv_name(c->subject);
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "'%s' is not a %s key", args.keys_unknown, (subj != NULL) ? subj : "selectable"));
                    st->stat_req_bad++;
                } else if (buffer_queue_count(&st->queue) + args.targets_count > CTRL_QUEUE_MAX) {
                    ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "busy: %u staged, no room for %u more", (unsigned)buffer_queue_count(&st->queue), (unsigned)args.targets_count));
                    st->stat_req_bad++;
                } else {
                    const uint32_t now_ms = hw_time_ms();
                    unsigned staged = 0;
                    for (uint8_t i = 0; i < args.targets_count; i++) {
                        const buffer_handle_t h = buffer_acquire(st->pool);
                        if (h == BUFFER_NONE)
                            break;
                        (void)buffer_write(st->pool, h, built, (uint16_t)n);
                        if (buffer_queue_add(&st->queue, h, now_ms, now_ms + CTRL_QUEUE_TTL_MS, ctrl_tag_of_command(c), ctrl_key_make(args.targets[i], again)))
                            staged++;
                        buffer_unref(st->pool, h);
                    }
                    if (staged == args.targets_count)
                        PRINTF_INFO("ctrl: %s target=%03" PRIX16 "%s station=%03" PRIX16 " -> %zu byte control x%u (staged %u)\n", cmd, args.target, args.targets_count > 1 ? "+" : "", args.station, n, (unsigned)args.targets_count,
                                    (unsigned)buffer_queue_count(&st->queue));
                    else {
                        ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "staged %u of %u: no frame buffer", staged, (unsigned)args.targets_count));
                        st->stat_req_bad++;
                    }
                }
            } else {
                ctrl_respond_error(st, cmd, snprintf_inline(st->_buffer_resp, sizeof(st->_buffer_resp), "payload would not fit (%zu bytes)", kv.len));
                st->stat_req_bad++;
            }
        } else {
            ctrl_respond_error(st, cmd, "unknown command");
            st->stat_req_bad++;
        }
        cJSON_Delete(root);
    } else {
        PRINTF_ERROR("ctrl: bad JSON request (%d bytes)\n", len);
        st->stat_req_bad++;
    }
    /* ONE PUSH, ON EVERY PATH THROUGH THIS CALLBACK (I.32). Both totals, after the sixteen
       rejection arms above have had their say, so no arm has to remember to report and none of them
       can be the one that forgets. See stat_set_ctrl_counts for why totals and not increments. */
    stat_set_ctrl_counts(st->stat, st->stat_req_rx, st->stat_req_bad);
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_report_peers(const stat_state_t *const s) {
    PRINTF_INFO("exec: peers - %d\n", s->peers_count);
    iotdata_node_order_t ord[sizeof(s->peers) / sizeof(s->peers[0])];
    int ordered = 0;
    for (int i = 0; i < s->peers_count; i++)
        ordered = iotdata_node_order_insert(ord, ordered, (int)(sizeof(ord) / sizeof(ord[0])), s->peers[i].station, (uint16_t)i);
    for (int k = 0; k < ordered; k++) {
        const stat_peer_t *const e = &s->peers[ord[k].slot];
        PRINTF_INFO("exec:   %03" PRIX16 " cost=%" PRIu8 " gen=%" PRIu8 " flags=0x%02" PRIX8 " age=%lds\n", e->station, e->cost, e->generation, e->flags, (long)(hw_clock() - e->last_seen));
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_report_filter(const filter_t *const f) {
    PRINTF_INFO("exec: filters - %d\n", filter_count(f));
    iotdata_node_order_t ord[sizeof(f->e) / sizeof(f->e[0])];
    int ordered = 0;
    for (int i = 0; i < f->count; i++)
        ordered = iotdata_node_order_insert(ord, ordered, (int)(sizeof(ord) / sizeof(ord[0])), f->e[i].station, (uint16_t)i);
    for (int k = 0; k < ordered; k++) {
        const filter_entry_t *const e = &f->e[ord[k].slot];
        PRINTF_INFO("exec:   [%02" PRIX8 "] %03" PRIX16 " %s (%s)\n", e->index, e->station, e->action == FILTER_ALLOW ? "allow" : "block", filter_entry_source(e) == FILTER_AUTO ? "auto" : "manual");
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* THE POLICY INTO THE LIVE TABLE -- what replaced FILTERS_UPDATE and FILTERS_CLEAR. The OPERATOR's
   half is rebuilt wholesale because the setting is the authority, and the APPLICATION's half (index
   >= 0x80) is left alone: it is not in the setting and nothing here may invent or discard it. See
   relay_filters_from_settings(), which is the same function for the same reason. */
static void ctrl_filters_from_settings(void *const ctx, const iotdata_node_settings_t *const settings) {
    process_state_t *const st = (process_state_t *)ctx;
    if (st == NULL || settings == NULL)
        return;
    (void)filter_clear(&st->filter, FILTER_SCOPE_MANUAL);
    const uint8_t n = iotdata_node_settings_filter_count(settings);
    for (uint8_t i = 0; i < n; i++) {
        const iotdata_node_settings_filter_t *const r = iotdata_node_settings_filter_at(settings, i);
        if (r == NULL)
            continue;
        const filter_action_t act = (r->action == IOTDATA_NODE_CONTROL_NODE_FILTERS_ALLOW) ? FILTER_ALLOW : FILTER_BLOCK;
        if (!filter_insert(&st->filter, r->index, r->station, act)) {
            PRINTF_INFO("exec: filters - [%02" PRIX8 "] %03" PRIX16 " dropped, live table full\n", r->index, r->station);
            continue;
        }
        if (act == FILTER_BLOCK) /* make the block take effect on what we already believe */
            (void)stat_mesh_peer_remove(st->state_stat, r->station);
    }
    PRINTF_INFO("exec: filters - %u from settings, %d live\n", (unsigned)n, filter_count(&st->filter));
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void ctrl_content_say(const char *const line) {
    ctrl_state_t *const st = g_ctrl;
    if (st && line)
        ctrl_respond_diag_source(st, "content", "content", line);
}

static iotdata_node_control_result_t ctrl_action_content(const uint8_t action, const uint8_t *const val, const uint8_t vlen, const char **const reason) {
    const iotdata_node_content_emit_fn was = iotdata_node_content_emit_set(ctrl_content_say);
    const iotdata_node_control_result_t r = iotdata_node_content_control(IOTDATA_NODE_SUBJECT_STORE, action, val, vlen, hw_time_ms(), reason);
    (void)iotdata_node_content_emit_set(was);
    return r;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static const uint8_t ctrl_from_iotdata_keys[] = { IOTDATA_NODE_SUBJECT_NODE,
                                                  IOTDATA_NODE_ACTION_NODE_STATIONS_DUMP,
                                                  IOTDATA_NODE_SUBJECT_NODE,
                                                  IOTDATA_NODE_ACTION_NODE_FILTERS_DUMP,
                                                  IOTDATA_NODE_SUBJECT_MESH,
                                                  IOTDATA_NODE_ACTION_MESH_PEERS_UPDATE,
                                                  IOTDATA_NODE_SUBJECT_MESH,
                                                  IOTDATA_NODE_ACTION_MESH_PEERS_CLEAR,
                                                  IOTDATA_NODE_SUBJECT_MESH,
                                                  IOTDATA_NODE_ACTION_MESH_PEERS_DUMP,
                                                  IOTDATA_NODE_DIAGNOSTICS_CONTROL_ACTION_PAIRS IOTDATA_NODE_CONTENT_CONTROL_ACTION_PAIRS };
#define CTRL_FROM_IOTDATA_KEYS_COUNT ((uint8_t)(sizeof(ctrl_from_iotdata_keys) / 2u))

// -----------------------------------------------------------------------------------------------------------------------------------------

/* `val`/`vlen` STAYED IN THE SIGNATURE and nothing in here reads them now: the two NODE actions that
   took arguments were the filter write and the filter clear, and both retired to SETTINGS. The shape
   is the app-control seam's, shared with the relay's and the mesh's arms, so it is not narrowed for
   one of them. */
static bool ctrl_action_node(process_state_t *const st, const uint8_t action, __attribute__((unused)) const uint8_t *const val, __attribute__((unused)) const uint8_t vlen) {
    switch (action) {
    case IOTDATA_NODE_ACTION_NODE_STATIONS_DUMP:
        PRINTF_INFO("exec: CONTROL - STATIONS_DUMP\n");
        netw_report(&st->network, iotdata_node_station(st->state_mesh->inode));
        return true;
    case IOTDATA_NODE_ACTION_NODE_FILTERS_DUMP:
        PRINTF_INFO("exec: CONTROL - FILTERS_DUMP\n");
        ctrl_report_filter(&st->filter);
        return true;
    /* FILTERS_UPDATE AND FILTERS_CLEAR WERE HERE and are retired (2026-12-06): the filter policy is
       SETTINGS key FILTER, so it arrives through iotdata_node_settings_apply() and lands in the live
       table through ctrl_filters_from_settings(). The `stat_mesh_peer_remove()` a BLOCK did went
       with it -- dropping a blocked station from what we already believe is a consequence of the
       POLICY, so it must also happen when the policy comes back from the store at startup, which is
       something the verb could never do because the verb never persisted anything. */
    default:
        return false; /* not ours: the node layer counts it unknown */
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool ctrl_action_mesh(process_state_t *const st, const uint8_t action, const uint8_t *const val, const uint8_t vlen) {
    int n = 0;
    switch (action) {
    case IOTDATA_NODE_ACTION_MESH_PEERS_DUMP:
        PRINTF_INFO("exec: CONTROL - MESH_PEERS_DUMP\n");
        ctrl_report_peers(st->state_stat);
        return true;
    case IOTDATA_NODE_ACTION_MESH_PEERS_UPDATE:
        for (int i = 0; i + IOTDATA_NODE_CONTROL_UPDATE_ENTRY_SIZE <= (int)vlen; i += IOTDATA_NODE_CONTROL_UPDATE_ENTRY_SIZE) {
            const uint16_t station = (uint16_t)(((uint16_t)val[i] << 8) | val[i + 1]);
            if (val[i + 2] == IOTDATA_NODE_CONTROL_MESH_PEER_NONE) {
                PRINTF_INFO("exec: CONTROL - MESH_PEERS_UPDATE %03" PRIX16 " none -> %s\n", station, stat_mesh_peer_remove(st->state_stat, station) ? "removed" : "not present");
                n++;
            } else
                PRINTF_INFO("exec: CONTROL - MESH_PEERS_UPDATE %03" PRIX16 " action=0x%02" PRIX8 " (unknown, ignored)\n", station, val[i + 2]);
        }
        if (n > 0)
            ctrl_report_peers(st->state_stat);
        return true;
    case IOTDATA_NODE_ACTION_MESH_PEERS_CLEAR:
        PRINTF_INFO("exec: CONTROL - MESH_PEERS_CLEAR -> forgetting %d peer(s)\n", st->state_stat->peers_count);
        stat_mesh_peers_clear(st->state_stat);
        return true;

    default:
        return false; /* not ours: the node layer counts it unknown */
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static bool ctrl_action_diag(const uint8_t action, const uint8_t *const val, const uint8_t vlen) {
    switch (action) {
    case IOTDATA_NODE_ACTION_DIAG_BBOX_ENABLE:
        PRINTF_INFO("exec: CONTROL - DIAGNOSTICS_ENABLE -> %s\n", ((vlen >= 1) ? (val[0] != 0u) : true) ? "true" : "false");
        ctrl_diag_enable(((vlen >= 1) ? (val[0] != 0u) : true));
        return true;
    case IOTDATA_NODE_ACTION_DIAG_BBOX_CLEAR:
        PRINTF_INFO("exec: CONTROL - DIAGNOSTICS_CLEAR\n");
        ctrl_diag_clear();
        return true;
    case IOTDATA_NODE_ACTION_DIAG_BBOX_DUMP:
        PRINTF_INFO("exec: CONTROL - DIAGNOSTICS_DUMP\n");
        ctrl_diag_dump();
        return true;
    /* RAW BYTES AT THE RADIO, DELIBERATELY BYPASSING EVERYTHING. No header, no TLV, no station: the
       point of this instrument is that nothing between the command and the module can be blamed for
       what comes out. The receiving node will not decode it and is not meant to -- what is being
       measured is the LENGTH that arrives, which its recorder files whatever the bytes say.
       A FILL PATTERN AND NOT ZEROS, so a torn frame's two halves can be told apart by eye: byte i
       is (i*7+11), the same pattern the node-side injector uses, so both ends read alike. */
    case IOTDATA_NODE_ACTION_DIAG_INJECT: {
        const unsigned want = (vlen >= 1) ? (unsigned)val[0] : 240u;
        uint8_t raw[256];
        const unsigned n = (want > sizeof(raw)) ? (unsigned)sizeof(raw) : (want == 0u ? 1u : want);
        for (unsigned i = 0; i < n; i++)
            raw[i] = (uint8_t)((i * 7u + 11u) & 0xFFu);
        const bool sent = (lora_write(raw, (size_t)n) == ESP_OK);
        PRINTF_INFO("exec: CONTROL - DIAGNOSTICS_INJECT -> %u byte(s) %s (first=%02X last=%02X)\n", n, sent ? "handed to the radio" : "REFUSED by the radio", raw[0], raw[n - 1]);
        return true;
    }

    default:
        return false; /* not ours: the node layer counts it unknown */
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static iotdata_node_control_result_t ctrl_from_iotdata(const uint8_t subject, const uint8_t action, const uint8_t *const val, const uint8_t vlen, const char **const reason) {
    process_state_t *const st = g_exec;
    if (!st)
        return IOTDATA_NODE_CONTROL_RESULT_UNKNOWN;
    switch (subject) {
    /* The mesh tables and the recorder have no refusals to express -- each verb either names
       something this gateway keeps or does not -- so their bools widen to DONE or UNKNOWN. The
       store's answers all three. */
    case IOTDATA_NODE_SUBJECT_NODE:
        return iotdata_node_control_result_of(ctrl_action_node(st, action, val, vlen));
    case IOTDATA_NODE_SUBJECT_MESH:
        return iotdata_node_control_result_of(ctrl_action_mesh(st, action, val, vlen));
    case IOTDATA_NODE_SUBJECT_RECORDER:
        return iotdata_node_control_result_of(ctrl_action_diag(action, val, vlen)); /* the recorder is global: no process state */
    case IOTDATA_NODE_SUBJECT_STORE:
        return ctrl_action_content(action, val, vlen, reason); /* and so is the store */
    default:
        return IOTDATA_NODE_CONTROL_RESULT_UNKNOWN; /* not ours: the node layer counts it unknown */
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void ctrl_tick(ctrl_state_t *const st, const uint32_t now_ms) {
    const uint16_t stale = buffer_queue_expire(&st->queue, now_ms);
    if (stale > 0)
        PRINTF_WARN("ctrl: %u staged command(s) expired unsent\n", (unsigned)stale);
    uint32_t key = 0;
    uint8_t tag = 0;
    const buffer_handle_t h = buffer_queue_take(&st->queue, now_ms, &tag, &key);
    if (h != BUFFER_NONE) {
        node_on_mqtt(st->node, buffer_data(st->pool, h), buffer_len(st->pool, h), ctrl_key_target(key), ctrl_tag_tlv(tag), ctrl_key_again(key));
        buffer_unref(st->pool, h); /* the reference the queue handed over */
    }
}

bool ctrl_begin(ctrl_state_t *st, const char *topic_prefix, iotdata_node_t *inode, node_state_t *node, survey_state_t *survey, trace_state_t *trace, buffer_pool_t *pool, stat_state_t *stat) {
    assert(st && node && survey && trace && pool);
    *st = (ctrl_state_t){ .inode = inode, .node = node, .survey = survey, .trace = trace, .pool = pool, .stat = stat };
    buffer_queue_init(&st->queue, st->queue_slot, CTRL_QUEUE_MAX, pool);
    buffer_queue_set_tag_name(&st->queue, ctrl_tag_name);
    snprintf(st->topic_req, sizeof(st->topic_req), "%s" IOTDATA_NODE_MQTT_MANAGE_TOPIC_REQ, topic_prefix);
    snprintf(st->topic_from, sizeof(st->topic_from), "%s" IOTDATA_NODE_MQTT_MANAGE_TOPIC_FROM, topic_prefix);
    g_ctrl = st;
    if (!mqtt_subscribe(st->topic_req, MQTT_PUBLISH_QOS, ctrl_from_message, st)) {
        PRINTF_ERROR("ctrl: subscribe to '%s' failed\n", st->topic_req);
        return false;
    }
    PRINTF_INFO("ctrl: station=%03" PRIX16 ", request-topic='%s'\n", iotdata_node_station(st->inode), st->topic_req);
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void ctrl_end(ctrl_state_t *st) {
    g_ctrl = NULL;
    buffer_queue_clear(&st->queue); /* requests staged but never drained still hold buffers */
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------
