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

// -----------------------------------------------------------------------------------------------------------------------------------------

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

/* HOW AN ADVERTISEMENT GETS OUT, and it is the gateway's own down path rather than anything the
   content module could do for itself: a frame has to be hashed into the hold table and flooded,
   and only this layer has the pool, the radio and the table. node_send_down() already takes an
   arbitrary TLV type, so an offer travels by exactly the route a command does. */
static bool gateway_content_originate(void *const ctx, const uint16_t audience, const uint8_t *const tlv, const size_t len) {
    node_state_t *const ns = (node_state_t *)ctx;
    if (ns == NULL || len == 0u)
        return false;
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
    iotdata_node_content_control_offers_init(&gateway_offers, gateway_content_originate, ns);
    node_content_attach(ns, gateway_content_on_tlv, gateway_content_inventory, gateway_content_status);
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
static void gateway_content_tick(const uint32_t now_ms) {
    const iotdata_node_content_event_t ev = iotdata_node_content_tick(&gateway_content, now_ms);
    if (ev == IOTDATA_NODE_CONTENT_EVENT_REBOOT_REQUIRED)
        PRINTF_WARN("content: a consumer asked for a restart, which this gateway does not do on its own\n");
    /* An offer that has run out stops being offered; the BYTES stay, which is the whole difference
       between expiring and being revoked. Said out loud because an advertiser going quiet is
       something an operator wants to know about rather than discover. */
    const int gone = iotdata_node_content_manifests_tick(&gateway_offers, &gateway_content, now_ms);
    if (gone > 0)
        PRINTF_INFO("content: %d offer%s expired -- what is held is kept\n", gone, (gone == 1) ? "" : "s");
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
