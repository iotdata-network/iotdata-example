#ifndef IOTDATA_GATEWAY_NODE_CONTENT_H
#define IOTDATA_GATEWAY_NODE_CONTENT_H

// -----------------------------------------------------------------------------------------------------------------------------------------
// THE CONTENT STORE
//
// A directory of bundles, the store above it, and the words that read it. The gateway is the end of
// the line content arrives from rather than a node that consumes any: nothing here registers a
// consumer, so every file is unowned, which the listing says rather than inventing an owner.
//
// WHICH MAKES THE INTAKE A COPY, and deliberately so. ota-bundle writes a file; putting that file
// in this directory, named as its content id in six hex digits, is the whole of loading it. The
// store walks the directory at startup and announces what it finds, so there is no upload protocol
// to speak to a machine you already have a shell on -- and the names are the same six hex digits
// the device backend uses, so the same file means the same thing at both ends of the wire.
//
// A STORE THAT WILL NOT OPEN IS NOT A STARTUP FAILURE, the same as on a relay: content stops
// working, it is said once, and the gateway carries on doing the job it is actually deployed for.
// -----------------------------------------------------------------------------------------------------------------------------------------

static filestore_linux_t gateway_filestore;
static iotdata_node_content_t gateway_content;
static iotdata_node_content_manifests_t gateway_offers;
/* THE NODE, FOR THE ONE CALLBACK THAT HAS NO ctx TO CARRY IT. The content seam's handlers take no
   context -- a node is one node, and the module they call into is a singleton for the same reason --
   so answering a request, which has to put a frame on the down path, needs the node state from
   somewhere. Set once at attach, exactly as the relay's equivalent is. The ORIGINATE callback does
   take a ctx and uses it, which is why only this one needs the static. */
static node_state_t *_gateway_content_node = NULL;

// -----------------------------------------------------------------------------------------------------------------------------------------

/* THE OFFERS TABLE ACROSS A RESTART. The gateway is the node this was NOT built for -- it has a
   real filesystem and sidecars for everything it authors -- and it gets the same block anyway, for
   two reasons. A HEARD offer has no bytes to sit beside here either, so its sidecar cannot hold
   one; and a mechanism that only one device class uses is a mechanism only one device class tests.
   See THE WHOLE TABLE, ACROSS A RESTART in iotdata_node_content_manifest.h. */
static iotdata_node_content_manifests_state_t gateway_offers_image;
static uint64_t gateway_offers_mark = 0u;
/* AND HOW MANY ROWS THE LAST WRITE DESCRIBED: a table that SHRANK is written through, one that grew
   is written behind. The tick says why. */
static uint8_t gateway_offers_rows = 0u;
static iotdata_node_state_t *gateway_content_state = NULL;
static iotdata_node_t *gateway_content_inode = NULL;

/* REGISTERED BEFORE THE LOAD, which on this node means between gateway_state_begin() and
 * gateway_state_restore() -- the state store forbids registering after its one-shot load, and a
 * block that missed it keeps its defaults and silently forgets everything. */
static void gateway_content_state_begin(iotdata_node_state_t *const state) {
    gateway_content_state = state;
    if (!iotdata_node_state_insert(state, IOTDATA_NODE_CONTENT_MANIFESTS_STATE_TAG, IOTDATA_NODE_CONTENT_MANIFESTS_STATE_VERSION, &gateway_offers_image, sizeof(gateway_offers_image), NULL))
        PRINTF_WARN("content: the offers table did not register -- offers will not survive a restart\n");
}

/* AND RESTORED AFTER IT, once the load has filled the image and the node has a clock to date rows
 * against. An always-on node's continuous clock starts near zero at every boot, so a stored stamp
 * reads as being in the future and the rows are dated to now -- which is the honest answer for a
 * machine with no RTC-held clock across a restart. */
static void gateway_content_state_restore(iotdata_node_t *const inode, const uint32_t now_ms) {
    gateway_content_inode = inode;
    iotdata_node_content_manifests_clock(&gateway_offers, iotdata_node_schedule_clock_ms(inode));
    const int back = iotdata_node_content_manifests_persist_restore(&gateway_offers, &gateway_offers_image, iotdata_node_schedule_clock_ms(inode), now_ms);
    if (back > 0)
        PRINTF_INFO("content: %d offer%s remembered across the restart\n", back, (back == 1) ? "" : "s");
}

static void gateway_content_begin(const uint32_t now_ms, const uint16_t station) {
    const char *const dir = iotdata_node_config_string(CONTENT_FILE_DIRECTORY);
    const d_filestore_t *const be = filestore_linux_open(&gateway_filestore, dir, iotdata_node_config_u32(CONTENT_FILE_MAX_BYTES));
    iotdata_node_content_init(&gateway_content, be);
    /* THE GATEWAY IS THE FLEET'S ADVERTISER, which is what the offers table is here for: content
       arrives as a file in a directory and nothing in the file says what it IS, so an operator
       says -- over MQTT or at this console -- and the node reads the size and the hash off its own
       store. A tmpfs store is reported as not persistent, which the STATUS rows then say honestly
       rather than promising durability the directory does not have. */
    /* THE STATION COMES IN RATHER THAN OFF THE INODE, because this runs BEFORE
       iotdata_node_init() -- see the call in iotdata_gateway.c. The settings know it by then. */
    iotdata_node_content_manifests_init(&gateway_offers, (be != NULL) && filestore_linux_persistent(&gateway_filestore), station);
    /* The adapters are initialised even when the store did not open, so the commands still resolve
       and answer "no store" rather than going unrecognised -- a gateway that stopped admitting a
       word because of a missing directory would look like a gateway with older firmware. */
    iotdata_node_content_control_init(&gateway_content, NULL);
    if (!be) {
        PRINTF_ERROR("content: no store -- '%s' could not be opened\n", dir);
        return;
    }
    if (!filestore_linux_persistent(&gateway_filestore))
        PRINTF_WARN("content: '%s' is a tmpfs -- nothing here will survive a reboot\n", dir);
    if (!iotdata_node_config_bool(CONTENT_ENABLED)) {
        /* Not begun, so nothing is announced and no insert can start. What is in the directory
           stays in the directory: see IT IS A GATE ON ACCEPTING in iotdata_node_config_content.h. */
        PRINTF_INFO("content: disabled (path=%s)\n", dir);
        return;
    }
    const int offered = iotdata_node_content_begin(&gateway_content, now_ms);
    /* AFTER begin(), because it walks what begin() discovered -- and said out loud, because an
       operator who authored an offer before a restart needs to know it is still standing. */
    const int back = iotdata_node_content_manifests_restore(&gateway_offers, &gateway_content, now_ms);
    if (back > 0)
        PRINTF_INFO("content: %d offer%s restored from the store\n", back, (back == 1) ? "" : "s");
    uint32_t used = 0u, budget = 0u;
    (void)filestore_linux_info(&gateway_filestore, &used, &budget);
    PRINTF_INFO("content: %" PRIu32 " file(s), %d offered, %u owned, %" PRIu32 " of %" PRIu32 " bytes used (path=%s)\n", iotdata_node_content_count(&gateway_content), offered, (unsigned)gateway_content.owns, used, budget, dir);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

// -----------------------------------------------------------------------------------------------------------------------------------------

/* A CONTENT TLV arrived in a frame addressed to us. Only MANIFEST means anything yet: RANGES and
   CHUNKS belong to the transfer, which is not built. */
static void gateway_content_on_tlv(const uint8_t *const val, const uint8_t vlen, const uint32_t now_ms) {
    /* DELIBERATE LOSS, FIRST OF ALL AND ABOVE EVERY COUNTER (iotdata_node_drop.h), exactly as the
       relay's equivalent hook is placed and for the same reason: a rule armed by `diag-drop rx ...`
       means this value must be treated as if it had never arrived, so nothing below may see it --
       not the offers table, and not its statistics. Here rather than at the radio because this is
       where the sub-kind, the tag and the id are already decoded, which is what lets a rule be
       aimed in protocol terms. */
    if (iotdata_node_drop_should(IOTDATA_NODE_DROP_RX, val, (size_t)vlen)) {
        PRINTF_WARN("content: DROPPED an inbound value ON PURPOSE (diag drop) -- %u byte(s)\n", (unsigned)vlen);
        return;
    }
    uint8_t kind = 0;
    if (!iotdata_content_header_decode(val, vlen, &kind, NULL, NULL) || kind != IOTDATA_CONTENT_MANIFEST)
        return;
    uint32_t id = 0u;
    const iotdata_node_content_status_t rc = iotdata_node_content_manifest_on_wire(&gateway_offers, &gateway_content, val, vlen, now_ms, &id);
    if (rc == IOTDATA_NODE_CONTENT_OK) {
        char line[IOTDATA_NODE_CONTENT_MANIFEST_STR_MAX + 1];
        PRINTF_INFO("content: offer heard -- %s\n", iotdata_node_content_manifest_str(line, sizeof(line), iotdata_node_content_manifest_find(&gateway_offers, id), now_ms));
    } else
        PRINTF_INFO("content: offer %06" PRIx32 " not taken -- %s\n", id, iotdata_node_content_status_name(rc));
}

/* SOMEBODY ASKED FOR BYTES. A RANGES TLV on an uplink we overheard, answered from our own store
 * and sent back as an ordinary down frame addressed to whoever asked (NOTES_CONTENT §10).
 *
 * THE GATEWAY IS A HOLDER LIKE ANY OTHER HERE, with no special standing: this is the same
 * `_transfer_answer()` a relay or a sensor would call, reading the same store interface. Nothing in
 * it knows the node it runs on is the one with the disk.
 *
 * WE ANSWER WITHOUT BEING ADDRESSED, and without remembering anybody. If we do not hold the object
 * the responder builds nothing and we say nothing -- not an error and not a refusal frame, because
 * another holder may be about to answer and a chorus of "haven't got it" would cost more airtime
 * than the object (§10).
 *
 * THE FRAME IS NOT DISCRIMINATED, and must not be: `again` exists to make a RE-SENT command differ
 * from its predecessor, and a CHUNKS answer already differs by construction -- it carries the
 * requester's attempt tag, which the requester moves on every ask (§5). Adding a discriminator
 * would spend bytes to re-solve a solved problem.
 */
/* `now_ms` IS UNUSED, AND THAT IS THE INTERESTING PART rather than an oversight: a responder keeps
   no state, ages nothing and schedules nothing, so it has no use for a clock. The parameter stays
   so the seam matches its sibling handler, and this says why it is ignored. */
static bool gateway_content_request(const uint16_t from, const uint8_t *const val, const uint8_t vlen, __attribute__((unused)) const uint32_t now_ms) {
    /* AND THE SAME INSTRUMENT ON THE HOLDER'S EAR, which loses somebody else's REQUEST before we
       have read it -- the failure mode where a requester asks into silence and recovery rests
       entirely on its own quiet clock. It is a DIFFERENT scenario from losing the answer, and until
       the gateway was hooked it could only be staged at the requester's end, where the ask never
       reached the radio at all. Both now exist, and a suite can say which it means. */
    if (iotdata_node_drop_should(IOTDATA_NODE_DROP_RX, val, (size_t)vlen)) {
        PRINTF_WARN("content: DROPPED an inbound request ON PURPOSE (diag drop) -- %u byte(s), nobody will be answered\n", (unsigned)vlen);
        return false;
    }
    uint8_t kind = 0, tag = 0;
    uint32_t id = 0u;
    if (_gateway_content_node == NULL || !iotdata_content_header_decode(val, vlen, &kind, &tag, &id))
        return false;
    if (kind != IOTDATA_CONTENT_RANGES)
        return false;

    /* THE RADIO'S LIMIT AND NOT THE PROTOCOL'S, WHICH IS I.21 EXACTLY. This path ends in
       node_send_down(), i.e. the air, so what bounds an answer is what the E22 will accept -- not
       IOTDATA_TLV_VALUE_MAX, which is bigger. Building past the radio's room does not truncate: the
       encode inside node_send_down FAILS and the frame never flies, so an answer sized from the
       protocol maximum would be refused every time and the transfer would stall with no error
       anywhere. It did not show up on the 128-byte rung because a 4-chunk answer is 135 bytes and
       fits either way; it would have appeared the moment an answer filled a frame. */
    const size_t air = (_gateway_content_node->room != NULL) ? _gateway_content_node->room() : (size_t)IOTDATA_MAX_PACKET_SIZE;
    uint8_t out[IOTDATA_TLV_VALUE_MAX];
    size_t room = iotdata_node_value_room(air, false);
    if (room > sizeof(out))
        room = sizeof(out);

    /* MAXFRAMES IS THE REQUESTER'S CEILING AND WE HONOUR IT, but it is a ceiling and not an
       instruction: the loop stops on whichever comes first of the frames allowed, the bytes we
       hold, and the radio taking them. A requester that says 15 and asks for one chunk gets one
       frame, because the store runs out first. */
    const uint8_t maxframes = iotdata_content_ranges_maxframes(val, vlen);
    uint32_t skip = 0u, frames = 0u, chunks = 0u;
    size_t bytes = 0u;
    bool refused = false;
    while (frames < (uint32_t)maxframes) {
        uint32_t served = 0u;
        const size_t n = iotdata_node_content_transfer_answer_from(&gateway_content, val, vlen, out, room, &served, skip);
        if (n == 0u)
            break; /* nothing further to say: the object, or our part of it, is exhausted */
        /* AND THE ONE THE GATEWAY WAS HOOKED FOR: A HOLDER THAT STOPS MID-ANSWER. This is the only
         * node in the fleet that serves bytes, so until it could be told to drop its own answers
         * there was no way to stage a burst that begins and does not finish -- the requester's end
         * can lose an answer it RECEIVED, which looks the same to the requester and not at all the
         * same to the holder, whose counters say it served frames it never put on the air.
         *
         * `break` AND NOT `continue`, deliberately: a run of chunks is sequential and the requester
         * assembles on its high-water mark, so serving frame 3 after dropping frame 2 would have
         * the requester discard 3 anyway. Stopping is what a holder whose radio died would do, and
         * it is the scenario worth staging. The drop is counted against the rule either way, which
         * is what a suite asserts. */
        if (iotdata_node_drop_should(IOTDATA_NODE_DROP_TX, out, n)) {
            PRINTF_WARN("content: DROPPED our own answer to %04X for %06" PRIx32 " ON PURPOSE (diag drop) -- %u byte(s) never reached the radio, and the burst stops here\n", from, id, (unsigned)n);
            refused = true;
            break;
        }
        /* AND THE FAULT THAT LOOKS LIKE NOTHING AT ALL (I.59, 2026-12-16). A corrupt rule does the
         * opposite of the one above: the answer still flies, the burst does NOT stop, the requester
         * receives every frame and assembles every chunk on its high-water mark -- and the object
         * fails its crc64 at commit, with every counter on both sides reading healthy the whole way.
         * That path had never been tested on any class, because nothing could provoke it: a value
         * thrown away never reaches a commit. It happened once by accident and cost an hour.
         *
         * HERE, AND ONLY HERE IN THE FLEET. This is the one node that serves bytes, so it is the one
         * node whose outbound answer is the object somebody else will check. It is also the only
         * side where the bytes belong to the caller: a receiver holds a pointer into a frame buffer
         * it does not own, and a corruption hook there would have to cast its const away.
         *
         * AFTER THE DISCARD AND BEFORE THE SEND: a value that never flew cannot also be wrong, and
         * one that flew clean cannot be made wrong afterwards. */
        if (iotdata_node_drop_corrupt(IOTDATA_NODE_DROP_TX, out, n))
            PRINTF_WARN("content: CORRUPTED our own answer to %04X for %06" PRIx32 " ON PURPOSE (diag drop) -- %u byte(s) going out with one bit wrong; it will assemble and fail at commit\n", from, id, (unsigned)n);
        if (!node_send_down(_gateway_content_node, out, n, from, IOTDATA_NODE_TLV_CONTENT, false)) {
            /* THE QUEUE OR THE RADIO SAID NO, which is a reason to stop rather than to retry: the
               requester re-asks from its own high-water mark once it goes quiet, and that re-ask
               is cheaper and better-informed than anything we could decide here. */
            refused = true;
            break;
        }
        skip += served;
        chunks += served;
        bytes += n;
        frames++;
    }
    if (frames == 0u) {
        /* WE HAVE NOTHING FOR THIS ASK, AND WE SAY SO -- I.56. An empty CHUNKS value, four bytes,
         * carrying the ask's own tag: legal since the protocol was written, already handled by
         * every requester, and the one answer that lets a station tell "nobody has it" from "my
         * radio is dead". Until this line the gateway said nothing, and nothing is what a requester
         * cannot distinguish from loss -- so it waited out `stall_s`, five minutes, holding its only
         * insert slot for an object that was not coming.
         *
         * THE GATEWAY IS ALWAYS THE END OF THE CHAIN, which is what entitles it to NAK: it has
         * nowhere to forward an ask to. A caching relay will have to decide per ask, because a relay
         * that forwards has deferred rather than declined.
         *
         * IT IS A TURN AND NOT A VERDICT: the requester counts NAKs against a budget and gives up
         * only when the budget is spent, so a store that was briefly unable to open a file is asked
         * again a round trip later. */
        uint8_t nak[IOTDATA_CONTENT_CHUNKS_SIZE];
        const size_t nlen = iotdata_node_content_transfer_nak(val, vlen, nak, sizeof(nak));
        if (nlen == 0u || !node_send_down(_gateway_content_node, nak, nlen, from, IOTDATA_NODE_TLV_CONTENT, false)) {
            PRINTF_INFO("content: %04X asked for %06" PRIx32 " and we have none of it -- and the refusal would not go out\n", from, id);
            return false;
        }
        PRINTF_INFO("content: %04X asked for %06" PRIx32 " and we have none of it -- refused, in %u byte(s)\n", from, id, (unsigned)nlen);
        return true;
    }
    PRINTF_INFO("content: %04X asked for %06" PRIx32 " attempt %u -- %" PRIu32 " of %u frame(s), %" PRIu32 " chunk(s), %u byte(s)%s\n", from, id, tag, frames, (unsigned)maxframes, chunks, (unsigned)bytes,
                refused ? " -- STOPPED, the radio would take no more" : "");
    return true;
}

/* HOW AN ADVERTISEMENT GETS OUT, and it is the gateway's own down path rather than anything the
   content module could do for itself: a frame has to be hashed into the hold table and flooded,
   and only this layer has the pool, the radio and the table. node_send_down() already takes an
   arbitrary TLV type, so an offer travels by exactly the route a command does. */
static bool gateway_content_originate(void *const ctx, const uint16_t audience, const uint8_t *const tlv, const size_t len) {
    node_state_t *const ns = (node_state_t *)ctx;
    if (ns == NULL || len == 0u)
        return false;
    /* AN OFFER THAT NEVER GOES OUT, which is the fourth door and the one that tests the far end's
       patience rather than its recovery: a node that never hears the manifest cannot fetch, and the
       re-origination cadence is what is supposed to rescue it. Counted against the rule like any
       other drop, and reported as a failed origination so the offers table's `told` does not claim
       an airing that did not happen. */
    if (iotdata_node_drop_should(IOTDATA_NODE_DROP_TX, tlv, len)) {
        PRINTF_WARN("content: DROPPED our own advertisement to %04X ON PURPOSE (diag drop) -- %u byte(s) never reached the radio\n", audience, (unsigned)len);
        return false;
    }
    /* A NEW CAMPAIGN CLEARS WHAT EVERY STATION WAS TOLD, and this is where the two halves of the
     * cap meet. The offers table caps how many times the CADENCE states an offer; the hold table
     * caps how many times each STATION is handed one. Both are released by the same event -- an
     * operator asking, or the offer being described again -- and neither is released by time.
     *
     * `told == 1` IS THAT EVENT, as seen from here: advertise() has just counted this origination,
     * so a 1 means it is the first of a run. That happens after retell() (the operator asked),
     * after author() (it is a new description), and on a row that has never been stated at all.
     * All three are legitimately a fresh start, which is why this needs no flag of its own and no
     * second callback: the count the offers table already keeps says it.
     *
     * A FORWARDER CANNOT DO THIS, which is why only the originator counts -- see §16.2. */
    const uint32_t topic = iotdata_node_down_topic_of(IOTDATA_NODE_TLV_CONTENT, tlv, len);
    if (topic != 0u) {
        const iotdata_node_content_manifest_t *const row = iotdata_node_content_manifest_find(&gateway_offers, topic);
        if (row == NULL || row->told <= 1u)
            (void)iotdata_node_down_topic_forget(&ns->down, topic);
    }
    /* NEVER DISCRIMINATED, and it needs no flag: a re-statement of an offer is already a different
       frame -- the generation bumps and the bytes differ -- so the hash moves on its own. That is
       also why the count above is kept against a TOPIC rather than a hash. */
    return node_send_down(ns, tlv, len, audience, IOTDATA_NODE_TLV_CONTENT, false);
}

/* SEPARATE FROM gateway_content_begin() for the reason the settings attach is separate from
   node_begin(): the store is opened before the node exists -- deliberately, so that a bad
   directory cannot stop a gateway gatewaying -- and an originate callback needs the node. */
/* WHAT WE HAVE, when asked -- either scope (§15), since the scope travels in the selection and the
   builder owns the choice between them. The clock is read here for the reason exec_node_table_row()
   reads one: the build seam carries no now_ms. */
static int gateway_content_inventory(uint8_t *const buf, const size_t size, const uint8_t *const sel, const uint8_t sellen, iotdata_node_partial_t *const p) {
    return iotdata_node_content_inventory_build(&gateway_content, &gateway_offers, buf, size, sel, sellen, p, hw_time_ms());
}

/* HOW MUCH, for every STATUS report -- the volume summary that replaced the per-object table
   (§15). Reads its own clock for gateway_content_inventory()'s reason. */
static void gateway_content_status(iotdata_node_status_content_t *const out) {
    iotdata_node_content_summary(&gateway_content, &gateway_offers, out, hw_time_ms());
}

static void gateway_content_attach(node_state_t *const ns) {
    _gateway_content_node = ns;
    iotdata_node_content_control_offers_init(&gateway_offers, gateway_content_originate, ns);
    node_content_attach(ns, gateway_content_on_tlv, gateway_content_request, gateway_content_inventory, gateway_content_status);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void gateway_content_end(void) {
    iotdata_node_content_end(&gateway_content);
    filestore_linux_close(&gateway_filestore);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* Beside the recorder's tick in the main loop. There is no consumer to tick for yet, so the only
   thing this can resolve today is an insert that was abandoned -- but it is wired now rather than
   when the first consumer lands, because a store whose tick is missing fails by doing nothing. */
/* `station` IS A PARAMETER, exactly as it is on gateway_content_begin() above and for the same
   reason: this module sits below the node in the gateway's include order, so it asks for what it
   needs rather than reaching up for `s_inode`. The tick needs it because a SETTINGS frame can
   re-station the gateway at any moment -- see iotdata_node_content_manifests_station_set. */
static void gateway_content_tick(const uint32_t now_ms, const uint16_t station) {
    const iotdata_node_content_event_t ev = iotdata_node_content_tick(&gateway_content, now_ms);
    /* WHAT THE STORE DECIDED, SAID OUT LOUD -- the same line the relay and the sensor template print
       now, for the reason written up at iotdata_node_content_event_name(): this return value was
       read for REBOOT_REQUIRED and nothing else, so an insert destroyed at commit said nothing
       anywhere. A gateway takes bytes by cable and by MQTT as well as off the air, and it is the one
       node whose store an operator is most likely to be watching. */
    if (ev != IOTDATA_NODE_CONTENT_EVENT_NONE && ev != IOTDATA_NODE_CONTENT_EVENT_REBOOT_REQUIRED) {
        uint32_t _ev_id = 0u, _ev_have = 0u, _ev_want = 0u;
        iotdata_node_content_insert_progress(&gateway_content, &_ev_id, &_ev_have, &_ev_want);
        if (ev == IOTDATA_NODE_CONTENT_EVENT_INSERT_FAILED)
            PRINTF_WARN("content: %06" PRIx32 " %s -- %s, at %" PRIu32 " of %" PRIu32 " byte(s), and the scratch is gone\n", _ev_id, iotdata_node_content_event_name(ev),
                        iotdata_node_content_status_name(iotdata_node_content_insert_why(&gateway_content)), _ev_have, _ev_want);
        else
            PRINTF_INFO("content: %06" PRIx32 " %s (%" PRIu32 " byte(s))\n", _ev_id, iotdata_node_content_event_name(ev), _ev_want);
    }
    if (ev == IOTDATA_NODE_CONTENT_EVENT_REBOOT_REQUIRED)
        PRINTF_WARN("content: a consumer asked for a restart, which this gateway does not do on its own\n");
    /* An offer that has run out stops being offered; the BYTES stay, which is the whole difference
       between expiring and being revoked. Said out loud because an advertiser going quiet is
       something an operator wants to know about rather than discover. */
    /* THE OFFERS POLICY, RE-APPLIED ON EVERY TICK rather than once at begin(). Five config rows set
       it (CONTENT_OFFERS_MAX, _ORIGIN_PCT, _EXPIRE_M, _FULL, _DUP) and the point of their being rows is
       that an operator changes them on a node that is already in the field -- so a policy read only
       at startup would need a reboot to take effect, which is the thing it was made configurable to
       avoid. Six bytes and four table lookups a tick, against a NOTIFY hook that a third
       application could forget to wire; the module clamps what it is given, so this cannot put an
       impossible policy in place. */
    const iotdata_node_content_offers_policy_t _pol = {
        .offers_max = iotdata_node_config_u8(CONTENT_OFFERS_MAX),
        .origin_pct = iotdata_node_config_u8(CONTENT_OFFERS_ORIGIN_PCT),
        .expire_m = iotdata_node_config_u16(CONTENT_OFFERS_EXPIRE_M),
        .full = iotdata_node_config_u16(CONTENT_OFFERS_FULL),
        .dup = iotdata_node_config_u16(CONTENT_OFFERS_DUP),
    };
    iotdata_node_content_manifests_policy_set(&gateway_offers, &_pol);
    /* AND WHO WE ARE, for the same reason and on the same pass: a SETTINGS frame off the air can
       re-station this node at any moment, and the offers table holds a COPY of the station that
       §8's "nothing off the air may touch an offer of ours" is checked against. See
       iotdata_node_content_manifests_station_set for what a stale one costs. */
    const int disowned = iotdata_node_content_manifests_station_set(&gateway_offers, &gateway_content, station);
    if (disowned > 0)
        PRINTF_WARN("content: re-stationed -- %d offer%s of ours dropped, the bytes kept\n", disowned, (disowned == 1) ? "" : "s");
    iotdata_node_content_manifests_clock(&gateway_offers, iotdata_node_schedule_clock_ms(gateway_content_inode));
    const int gone = iotdata_node_content_manifests_tick(&gateway_offers, &gateway_content, now_ms);
    /* AND IF THE TABLE MOVED, SAY SO ONCE. This node's state is written on a deferred tick, so the
       change check is what keeps an unchanged table from costing a write a minute -- see the
       sensor's comment for the other half of that choice.
       AND A WITHDRAWAL IS WRITE-THROUGH, for the reasons relay_node_content.h sets out at length:
       a lost gain is re-stated by its advertiser, a lost withdrawal comes back offering something
       this node has decided to stop offering. It matters less here than on the relay, because our
       durable record for an offer OF OURS is the sidecar beside the bytes and that is written on
       the spot -- the gateway half of that test is what passed while the relay's failed. It still
       matters for the rows we merely HEARD, which have no sidecar and live only in this block. */
    if (gateway_content_state != NULL && iotdata_node_content_manifests_persist_sync(&gateway_offers, &gateway_offers_image, &gateway_offers_mark)) {
        const uint8_t rows = iotdata_node_content_manifests_count(&gateway_offers);
        if (gone > 0 || rows < gateway_offers_rows)
            (void)iotdata_node_state_flush(gateway_content_state);
        else
            iotdata_node_state_touch(gateway_content_state);
        gateway_offers_rows = rows;
    }
    if (gone > 0)
        /* "RELEASED" AND NOT "EXPIRED", because the tick has three ways to free a row since the offers
           policy landed: the offer ran out of its own stated life, the operator's age broom took it, or
           a narrowed cap trimmed the table down to what it is now allowed to hold. One word that covers
           all three beats a word that is wrong for two of them; `cont manifests` is where the breakdown
           is, and it has the counters for it now. */
        PRINTF_INFO("content: %d offer%s released -- what is held is kept\n", gone, (gone == 1) ? "" : "s");
    /* AND SAYING OUR OWN OFFERS AGAIN, which §3 requires of an advertiser: an advertisement ages
       out of the relays' slot tables and nothing re-delivers it, so a node that joins or reboots
       later would never hear about content sitting right here. */
    const uint32_t said = iotdata_node_content_control_readvertise(now_ms);
    if (said != 0u)
        PRINTF_INFO("content: %06" PRIx32 " re-advertised\n", said);
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#endif /* IOTDATA_GATEWAY_NODE_CONTENT_H */
