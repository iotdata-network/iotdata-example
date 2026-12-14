#!/usr/bin/env node

// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------
//
// iotdata_gateway_control.js - drive iotdata node commands and questions over MQTT.
//
// Publishes a JSON management request to <prefix>/manage/req; the gateway
// (iotdata_gateway_ctrl.h) turns it into a node payload, executed locally when it
// is addressed to the gateway itself and aired as a DOWN frame to the target otherwise.
//
// EVERY WORD HERE TRAVELS AS A REQUEST TLV (2026-12-06), question and verb alike: the platform owns
// that one type and what tells a question from a verb is the SUBJECT'S OWN RANGE -- below 0x40 the
// value is a selection, at 0x40 and above it is [action][args]. The CONTROL TLV is the
// APPLICATION's, 256 keys of it, and nothing in this file allocates one; a device's own commands
// (the relay's `measure`, say) are its own vocabulary and not this table's.
//
// There is ONE command namespace: every command here, mesh management included, is a
// subject-and-action from iotdata_node.h. (Mesh management used to be a parallel MANAGE
// vocabulary of its own; it is not any more.) Add a command by adding a key
// there and a line for it in the gateway's ctrl_on_message.
//
// Everything a station says comes back as JSON under <prefix>/manage/from/<station> -- an answer
// to a request and a node's own periodic report arrive the same way -- and the "type" field
// says what it is -- there is no topic per producer to keep track of:
//   {"type":"node", "station":1471,"tlv":"status","data":{...}}          a node TLV report
//   {"type":"diag", "station":1,"cmd":"diag","source":"blackbox","text":"..."}
//   {"type":"diag", "station":1,"cmd":"diag-dump","source":"blackbox","index":0,"record":"..."}
//   {"type":"error","station":1,"cmd":"node-foo","text":"unknown tlv 'foo'"}
//   {"type":"survey","directive":801,"observer":257,"station":1335,"seq":77,"rssi":-119,"snr":-10}
//
// A SURVEY is the one command here that is NOT a node CONTROL key. It is a mesh directive: it
// asks every relay that takes it to report which packets it hears DIRECTLY from the named
// stations, and at what margin. Observations stream back on the same management subtree, one per
// observer per packet -- join them on {station, seq} to get the reception pattern for a single
// transmission. An observer reporting zero for a window says so in words; that is a result (no
// coverage there) and not the same as a relay that never got the directive and stays silent.
// A diag names its source because the blackbox recorder is one possible diagnostic, not the
// definition of one. Records stay strings: decoding one needs the @blackbox definitions header,
// which this tool has and the gateway does not -- pass --definitions and it is decoded in place.
//
// What a command produces still depends on the command: a report that has a TLV (the node ones,
// and mesh state as the mesh scope of STATUS) comes back on that topic; a table dump
// (stations/peers/filters) prints on the target's own console, so watch that via esp32-tool.
//
// Usage:
//   ./iotdata_gateway_control.js [options] <command> [args]
//   ./iotdata_gateway_control.js status --target all
//   ./iotdata_gateway_control.js status --target 0x5BF,0x537,0x538      (one frame each)
//   ./iotdata_gateway_control.js status --target 0x5BF --broker mqtt://192.168.0.61:1883
//   ./iotdata_gateway_control.js conf --target 0x5BF
//   ./iotdata_gateway_control.js conf-set --target 0x5BF 0x051:u8=20 0x042:u32=300000
//   ./iotdata_gateway_control.js raw '{"cmd":"status","target":"all"}'
//   ./iotdata_gateway_control.js survey 0x537 --duration 20 --batch 10 --watch 300
//   ./iotdata_gateway_control.js survey 0x537,0x538 --duration 120 --batch 600
//   ./iotdata_gateway_control.js survey-cancel all
//
// Setup:  npm install        (in this dir; pulls in mqtt)
//
// ------------------------------------------------------------------------------------------------------------------------
// ------------------------------------------------------------------------------------------------------------------------

'use strict';

// mqtt is require()d lazily in main() so --help, --dry-run and arg errors work before `npm install`.

const DEFAULTS = {
    broker: process.env.MQTT_BROKER || 'mqtt://localhost:1883',
    prefix: process.env.IOTDATA_PREFIX || 'iotdata',
    target: 'all',
    watch: 10, // seconds, when --watch is given with no number
    duration: 10, // minutes a survey directive lives for
    batch: 30, // seconds between a relay's survey reports
};

const opts = {
    broker: DEFAULTS.broker,
    prefix: DEFAULTS.prefix,
    target: DEFAULTS.target,
    watch: 0,
    dryRun: false,
    verbose: false,
    debug: false,
    definitions: null,
    duration: DEFAULTS.duration,
    batch: DEFAULTS.batch,
    id: null,
    /* a manifest's fields: all null, so the NODE applies its own defaults rather than this tool
       deciding them in a second place */
    name: null,
    expiry: null,
    encoding: null,
    sig: null,
};

const display = {
    log: (...a) => console.log(...a),
    err: (...a) => console.error(...a),
    verbose: (...a) => opts.verbose && console.error('[verbose]', ...a),
    debug: (...a) => opts.debug && console.error('[debug]', ...a),
};

// ------------------------------------------------------------------------------------------------------------------------
// Target: "all" / "broadcast" / "*" -> broadcast; otherwise a station id (decimal or 0x..), 1..4094.
// ------------------------------------------------------------------------------------------------------------------------

const TARGETS_MAX = 8; // IOTDATA_CONTROL_TARGETS_MAX -- the gateway refuses a longer list outright

/* A STATION HAS TO BE THE WHOLE WORD. parseInt stops at the first character it does not like and
   does NOT complain, so `57d` -- which is how every log line and every `manage/from/<station>`
   topic spells station 0x57D -- became decimal 57, and the command went to a different node. Typing
   back what you just read is the obvious thing to do; it must not silently address somebody else.
   Decimal stays the default, since changing that would redirect existing scripts; what is refused
   is a word that is neither wholly decimal nor 0x-prefixed hex. */
function parseStationWord(s) {
    const w = String(s).toLowerCase();
    if (/^0x[0-9a-f]+$/.test(w)) return parseInt(w, 16);
    if (/^[0-9]+$/.test(w)) return parseInt(w, 10);
    return NaN;
}

function parseTargetOne(t, whole) {
    const s = String(t).toLowerCase();
    if (s === 'all' || s === 'broadcast' || s === '*') return 'all';
    const n = parseStationWord(s);
    if (Number.isNaN(n) || n < 1 || n > 0xffe) throw new Error(`invalid target '${t}'${whole !== t ? ` in '${whole}'` : ''} (use all, or a station id 1..4094 / 0x001..0xFFE -- hex needs the 0x)`);
    return n;
}

// One station, or several comma-separated. A list goes over as a JSON array and the gateway sends
// one DOWN frame per station -- the wire addresses one station at a time, so "several" is the
// gateway's fan-out, not a wire feature. `all` anywhere makes the whole thing a broadcast.
function parseTarget(t) {
    if (t === undefined) throw new Error('--target needs a value');
    const parts = String(t)
        .split(',')
        .map((p) => p.trim())
        .filter((p) => p.length > 0);
    if (parts.length === 0) throw new Error('--target needs a value');
    if (parts.length === 1) return parseTargetOne(parts[0], t);
    const list = parts.map((p) => parseTargetOne(p, t));
    if (list.some((v) => v === 'all')) return 'all';
    const uniq = [...new Set(list)];
    if (uniq.length > TARGETS_MAX) throw new Error(`too many targets in '${t}': ${uniq.length}, at most ${TARGETS_MAX}`);
    return uniq;
}

// A concrete station id (decimal or 0x..) — for block/allow/unfilter/peers-remove.
function parseStation(s) {
    if (s === undefined) throw new Error('this command needs a <station> id (1..4094 or 0x..)');
    const n = parseStationWord(s);
    if (Number.isNaN(n) || n < 1 || n > 0xffe) throw new Error(`invalid station '${s}' (1..4094 or 0x001..0xFFE -- hex needs the 0x)`);
    return n;
}

// ------------------------------------------------------------------------------------------------------------------------
// Command registry — extend here, AND in iotdata_node_control.h, which is the vocabulary that
// actually resolves a name: the gateway looks every `cmd` up there and answers "unknown command"
// for anything it does not hold. This table carries only what C has no room for -- the help text
// and what each command consumes -- so a name present here and absent there is a dead command, and
// `make check` fails on exactly that (see the control Makefile).
// build(args) returns the JSON request body; `target` is attached by buildRequest unless the command sets it.
// ------------------------------------------------------------------------------------------------------------------------

/*
 * The command vocabulary.
 *
 * A subject is FOUR LETTERS, matching the device's own USB CLI (`vers`, `stat`, `logl`, `boot`
 * there), and verbs are full words. So `diag enable` is the same words over MQTT as over serial,
 * and an operator driving a node both ways learns one set.
 *
 * A `mesh` or `node` prefix names WHOSE table is meant, and both are needed because both exist:
 * a node has its own stations and filters, and the mesh has its peers. `diag` prefixes the same
 * way, since the recorder and the cart are two unrelated things that both hang off DIAGNOSTICS.
 *
 * Subjects may be typed space-separated as on the serial CLI, or hyphenated -- `mesh peers clear`
 * and `mesh-peers-clear` are the same command. The wire always carries the hyphenated token.
 *
 * `takes` says what a command consumes from the remaining arguments:
 *   'station'  a station id, required   (which node the command is ABOUT; --target says who to ask)
 *   'content'  a content id, required, read as HEX -- §4's ids are (station << 12) | counter and
 *              are only legible that way, which is why this one is not parsed like a station
 *   'keys'     any number of the subject's own KEY names, or none for all of them. The words are
 *              NOT checked here: the node's key table is the only place they are defined, and a
 *              tool with its own copy of a vocabulary is a tool that disagrees with the node after
 *              the next rename (which is what `make check` exists to catch). A word that is not a
 *              key comes back as an error naming it.
 */
const COMMANDS = {
    // --- the system TLVs: one request each --------------------------------------------------
    'recv': { summary: 'request RECEIVE — when the node is next reachable', takes: 'keys', keys: 'duration-s | kinds | delay-s | types   (delay-s is the one worth asking: "not open now, open in X")' },
    'vers': {
        summary: 'request VERSION — device firmware, platform, build, serial',
        takes: 'keys',
        keys: 'hardware | firmware | software | serial | capabilities | image, any number   (default: all six)',
    },
    /* IT DECLARED NO ARGUMENTS AT ALL UNTIL 2026-12-03, so the key selection the node has always
       accepted for VARIANT could not be produced by any manager -- `vari f1b` published
       {"cmd":"vari","target":"all"} with the word silently dropped, which is the same failure shape
       `conf` had for six days. check-takes could not catch it: it compares DECLARED takes against
       dispatch branches, so a command declaring nothing is invisible to both sides. check-takes-
       present now requires every `request ...` command to say something. */
    'vari': {
        summary: 'request VARIANT — iotdata variant suite produced',
        takes: 'keys',
        keys: 'fields | labels | name, each meaning EVERY variant; suffix one with :N for variant N alone (fields:3, labels:0), N being 0..14   (default: all three, every variant)',
    },
    // TWO WORDS SINCE THE REQUEST SPLIT (2026-11-27): `ctrl request` / `ctrl control` used to pick
    // a half of one inventory, and the halves are two TLVs now -- so `requ` is what you may ASK
    // and `ctrl` what you may TELL.
    // AND BOTH TAKE A SUBJECT LIST (same day, second change): their kvr key is the SUBJECT, so a
    // selection narrows the inventory to the subjects named.
    // WHAT EACH ANSWERS CHANGED ON 2026-12-06, when the verbs moved into REQUEST: `requ` now
    // reports the askable subjects AND this node's verbs -- empty value for a question, a valued
    // one for a verb -- while `ctrl` reports what the node's APPLICATION implements, as bare keys.
    // For most nodes `ctrl` comes back EMPTY, which is the answer: they implement none.
    'requ': {
        summary: 'request REQUEST — what this node may be ASKED for',
        takes: 'keys',
        keys: 'any subject name (version | status | config | settings | content | ...), any number   (default: all askable)',
    },
    'ctrl': {
        summary: 'request CONTROL — the node APPLICATION\'s own commands (empty for most nodes)',
        takes: 'keys',
        keys: 'any verb-bearing subject (node | mesh | status | diagnostics | content), any number   (default: all)',
    },
    'stat': { summary: 'request STATUS — operating status, and the tables', takes: 'scope+keys', scopes: 'node | mesh | node-peers | filters | mesh-peers | content | all, comma-separated   (default: node,mesh,content)   (stations and peers still accepted)', keys: 'a scope first, then any of that scope\'s field names (uptime-s, supply-mv, mesh-cost, ...); none means every field' },
    /* A ROW IS ADDRESSED BY A TWELVE-BIT ID AND NEVER BY A NAME, which is the decision conf-set
       records at length below: the gateway resolves no names and should not, so a NAME is the
       console's question and an ID is the protocol's.
       UNTIL 2026-12-02 THIS DECLARED NO ARGUMENTS AT ALL, so the row selection the node has taken
       since 2026-11-26 (ARG_SCOPE_CONFIG_IDS) could not be produced by any manager -- and the
       failure was the worst of the three available: an unknown positional is DROPPED here, so
       `conf 0x0F0` asked the unqualified question and the whole table came back looking like the
       answer about one row. The same hole `sett` was in, found the same way. */
    'conf': {
        summary: "request CONFIG — the device's own settable values",
        takes: 'scope+rows',
        scopes: 'all | written   (default: all)',
        rows: '<id> [<id> ...] after the scope word, in hex (0x0F0) or decimal   (default: every row)',
    },
    'conf-set': { summary: 'write one or more config values', takes: 'config', config: '<id>:<type>=<value> ...   e.g. 0x051:u8=20 0x042:u32=300000' },
    'sett': {
        summary: 'request SETTINGS — the station id and the reporting schedule',
        takes: 'keys',
        keys: 'station | report | total, any number   (default: all)',
    },
    'sett-set': {
        summary: 'write the station id, or a subject\'s whole reporting rule list',
        takes: 'settings',
        settings:
            'station=<id> | filter=<rows> | <subject>=<rules> ...   e.g. station=0xF1B status=on-period:360m,on-change:1m/0x0001\n' +
            '                        a rule is <trigger>[:<n>m][/<scope>[/<specific>]], comma-separated; `never` is a value\n' +
            '                        triggers: at-startup, on-period, on-change, on-event\n' +
            '                        subjects: receive, version, variant, request, control, status, config, diagnostics, content, settings\n' +
            '                        A LIST IS AN ASSIGNMENT, NOT A PATCH: a list that omits a rule removes it.\n' +
            '                        filter=<index>:<station>:<block|allow|none>[,...]  -- who this node accepts frames from\n' +
            '                        EACH ROW IS ADDRESSED BY ITS INDEX, so one row changes without restating the rest;\n' +
            '                        `none` clears the row named, and `filter=` with no value clears all of them.\n' +
            '                        index is 0..127: 128 and up is the device\'s OWN half and is not writable from here.',
    },
    /* NOTHING, AND THAT IS A DECISION RATHER THAN AN OMISSION -- iotdata_node.h says so in as many
       words: DIAGNOSTICS's two keys are TYPE and DATA, and TYPE is the HEADER that says what the
       DATA is. They are a framing pair, not independent parts, so narrowing to one yields records
       with no statement of what they are, or a statement over nothing. What it WANTS to narrow by
       is a severity floor and a category, and both are still undefined. Said out loud because an
       absent `takes` and a deliberate one used to look identical. */
    'diag': { summary: 'request DIAGNOSTICS — diagnostic operations and recordings', takes: 'nothing' },
    'cont': {
        summary: 'request CONTENT — the inventory: what a node holds, or what it offers',
        takes: 'scope+content',
        scopes: 'items | manifests   (default: items)   plus any number of content ids to ask about just those\n' +
            '                        NOT `content manifests`, which prints to the NODE\'s own console and so is\n' +
            '                        only readable if you are standing at it; this comes back over the air',
    },
    /* NOTHING, because this one is not a subject's request at all: it asks for every reportable
       subject in turn, so a key selection would have to name keys of a dozen different
       vocabularies. Narrow by asking the subject instead. */
    'reports': { summary: 'request every report the node can produce, in type order', takes: 'nothing' },

    // --- generic system control ---------------------------------------------------------------
    'boot': { summary: 'restart the node' },

    // --- diag: the recorder -------------------------------------------------------------------
    'diag-bbox-enable': { summary: 'enable recording' },
    'diag-bbox-disable': { summary: 'disable recording' },
    'diag-bbox-clear': { summary: 'clear recordings' },
    'diag-bbox-dump': { summary: 'dump recordings (to console)' },
    // RAW BYTES AT THE RADIO -- a measuring instrument, not a feature: no header, no TLV, no
    // station, so nothing between the command and the module can be blamed for what comes out.
    // The size is the word (as diag-bbox-enable/disable are), and these two bracket the 119-byte
    // frame tear. Listed HERE as well as in the C table because `make check` validates only that
    // REQUEST commands declare what they take -- it does not check that every C vocabulary word
    // exists on this side, which is how a word can be sendable by one door and not the other.
    'diag-inject-120': { summary: 'inject 120 raw bytes straight at the radio (frame-size diagnosis)' },
    'diag-inject-240': { summary: 'inject 240 raw bytes straight at the radio (frame-size diagnosis)' },

    // --- the cart -------------------------------------------------------------------------------
    // `diag-cart-enable` AND `diag-cart-disable` WERE HERE and are gone (I.18/I.6, 2026-12-08): the
    // cart is the RELAY's own CONTROL key now, not a platform verb, so it is sent by key with
    // `ctrl-send 0x01=01` / `0x01=00` and its operational note lives in that command's help below.
    // It is named on the relay's OWN console as `cart open|close`, which is the only place a word
    // for an application key can be resolved -- see _APP in iotdata_node_control.h.

    // --- node management ----------------------------------------------------------------------
    // The tables have no read command of their own: each is `stat` with that table's scope word,
    // since a table IS a STATUS scope. Only what a scope cannot say -- print it on your own
    // console, change it -- is a command.
    'node-stations-dump': { summary: "print the stations table on the node's console" },
    // `node-filters-update` and `node-filters-clear` WERE HERE and retired 2026-12-06: the filter
    // policy is a SETTING, so it is written with `sett-set filter=...` and it PERSISTS, which the
    // verbs never did. The dump stays -- it prints the live table, learned rows included, which no
    // setting carries.
    'node-filters-dump': { summary: "print the filters table on the node's console" },
    'node-rollback': { summary: 'boot the PREVIOUS firmware image and keep it -- refused if there is not one' },
    // THE STATION TYPED IS THE TARGET'S OWN, and saying it twice is the guard rather than a
    // redundancy: a node refuses a reset whose token is not its own id, so one BROADCAST frame
    // cannot clear a site. Two verbs rather than one with a scope word, so the irreversible one has
    // to be named in full and cannot be reached by a typo in the other.
    'node-reset-defaults': { summary: 'put the settings block and the config table back to their defaults, then reboot -- the station id survives', takes: 'station', station: "the TARGET's own id, as an identity token: a node refuses unless it matches, so a broadcast reset does nothing" },
    'node-reset-factory': { summary: 'as node-reset-defaults, and the node also clears what it owns -- its content store and its recorder -- then reboots; the station id still survives', takes: 'station', station: "the TARGET's own id, as an identity token: a node refuses unless it matches, so a broadcast reset does nothing" },

    // --- mesh management ----------------------------------------------------------------------
    'mesh-peers-update': { summary: 'update one peer in the table', takes: 'station+action', actions: 'remove | none' },
    'mesh-peers-clear': { summary: 'remove all peers (forcing re-discovery)' },
    'mesh-peers-dump': { summary: "print the peers table on the node's console" },

    // --- content ------------------------------------------------------------------------------
    // Insert and download are absent and are not an omission: both are a byte STREAM, and the
    // only thing here that can carry one is the node's own serial console (esp32-tool) until the
    // CONTENT TLVs exist. What can be asked of a store from a distance is everything else: what it
    // holds, what it has been TOLD that is, and -- for the node that owns an offer -- saying so.
    'content-list': { summary: "print the content store on the node's console" },
    'content-delete': { summary: 'delete one file from the store', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },
    'content-inspect': { summary: 'describe one file, and parse it if it is an OTA bundle', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },
    'content-validate': { summary: 'read one file back and report its CRC-64', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },
    'content-ota': { summary: 'what the firmware consumer is doing, and what the last attempt did' },
    'content-ota-apply': { summary: 'arm one held bundle to be applied now, clearing its refusal and attempt count', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },

    // --- content: the OFFERS half ---------------------------------------------------------------
    // A manifest says what some content IS, which the bytes cannot: §3 leaves provisioning out of
    // the protocol, so the source is a person. THE SIZE AND THE HASH ARE NOT TYPED HERE -- the node
    // reads them off its own store when it authors the entry, so the only thing that can be got
    // wrong is the description, and the reply states what was written down.
    'content-manifest': {
        summary: 'describe content this node holds, so it can be offered',
        takes: 'manifest',
        manifest: '<id in hex> --sig <id in hex>|self   [--name <text>] [--expiry <minutes>|indefinite] [--encoding <hex>]',
    },
    'content-manifests': { summary: "print the offers this node knows, held or not, on its console (see `cont manifests` for the answer over the air)" },
    'content-advertise': {
        summary: "put one of this node's OWN offers on the air (a cache may not re-originate one)",
        takes: 'content+audience',
        contents: '<id in hex> [<station>]   station omitted = broadcast, which is the normal case',
    },
    'content-revoke': { summary: 'withdraw an offer: announce it, then destroy the bytes here', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },
    'content-forget': { summary: 'drop an offer from this node and KEEP the bytes -- nothing is announced; works on an offer we merely heard', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },
    /* THE ONLY WAY TO START A TRANSFER ON A NODE THAT SLEEPS. A relay can be told at its console;
       a sensor's console is polled at boot and in-window only, and reaching it resets the node --
       which discards the heard offer the fetch would name. Refused with a reason on a node that
       does not fetch, rather than going unknown. */
    'content-fetch': { summary: 'tell a node to start fetching content it has been OFFERED (it refuses an id nobody has described to it)', takes: 'content', contents: '<id in hex>   e.g. 1a2b3c' },

    // --- deliberate loss: THIS gateway's own state, not a node command --------------------------
    /* THE WORDS ARE THE NODE LAYER'S AND THIS TOOL DOES NOT PARSE THEM, which is the point of
       passing them through as a list: iotdata_node_drop.h owns the grammar, and a relay's console
       and this command therefore cannot drift. A second grammar here would not fail to build -- it
       would quietly mean something slightly different depending on which node you armed.
       IT IS NOT ADDRESSED TO ANYBODY. A drop rule is state inside the gateway process; it never
       becomes a DOWN frame, so `--target` is dropped exactly as `survey` drops it. To arm a rule on
       a RELAY, type `diag drop ...` at that relay's console. */
    'diag-drop': {
        summary: "discard CONTENT on purpose at THIS gateway, to test the recovery (not persisted -- a restart ends it)",
        takes: 'words',
        words:
            '<rx|tx|txrx> <manifest|ranges|chunks|inventory|any> [<id in hex>] [chunk <n>] [first|nth|every <n>]\n' +
            '                        clear                 forget every rule\n' +
            '                        (no words)            show what is armed and what each rule has actually DROPPED\n' +
            '                        e.g. diag-drop tx chunks 1a2b3c nth 2   lose the second answer frame of a burst',
    },

    /* THE DECODED FRAME TRACE at this gateway. `diag-trace` and not `trace`: that word is taken by
       the mesh PATH trace below, a different feature answering a different question, and two verbs
       of one name on one door is the drift this table exists to prevent. Words, like diag-drop, so
       the relay's console `diag trace on` and this say the same thing. Not addressed to anybody:
       it is this process's own state and never becomes a DOWN frame. */
    'diag-trace': {
        summary: 'one decoded line per frame, in THIS gateway\'s journal (not persisted -- a restart ends it)',
        takes: 'words',
        words:
            'on | off              start or stop tracing\n' +
            '                        (no words)            report whether it is on, and how many lines it has written',
    },

    /* THE BURST SENDER at this gateway, so the node that hears everything can be measured as a
       transmitter too. Same `diag-` prefix and same reasoning as diag-trace, and words again --
       the gateway hands these straight to the SAME parser the relay's console uses, so a burst
       asked for here and a burst typed at a console are one grammar and not two.
       `frame` ADDRESSES A RECEIVER, `all` broadcasts, and a bare size is the RAW form that puts
       bytes on the air with no iotdata header -- the one that tests the driver rather than the
       codec. A burst is RAM-only and a restart ends it, like the trace. */
    'diag-send': {
        summary: 'transmit probe frames from THIS gateway, to measure the radio rather than the app',
        takes: 'words',
        words:
            'frame <to|all> <bytes> [count] [gap_ms]   iotdata frames, encoded and decodable\n' +
            '                        <bytes> [count] [gap_ms]                  raw bytes, no header -- driver only\n' +
            '                        stop                                      abandon a burst in flight\n' +
            '                        (no words)                                report the burst\'s state',
    },

    // --- mesh diagnostics: a DIRECTIVE, not a node command --------------------------------------
    'survey': { summary: 'ask the mesh who hears a station, and how well', takes: 'stations', stations: '<station> [<station> ...] or a comma-separated list, with --duration/--batch/--id' },
    'survey-cancel': { summary: 'retire a survey directive (or every one)', takes: 'id', ids: '<id in hex> | all   (default: all)' },

    // --- power user ---------------------------------------------------------------------------
    /* AN APPLICATION CONTROL COMMAND, which had no word at all until 2026-12-06. CONTROL is the
       application's type and this table is the PLATFORM's vocabulary, so by definition no word here
       can name an application key -- the same hole `conf-set` fills for CONFIG, and for the same
       reason: a write needs no vocabulary, only a key and some bytes. `raw` is not a substitute; it
       resolves its `cmd` against this table too.
       THE VALUE IS HEX because the gateway cannot know what any key takes. The operator holds the
       device's documentation; this carries bytes. */
    'ctrl-send': {
        summary: "request CONTROL send — a node APPLICATION's own command, by key",
        takes: 'control',
        control:
            '<key>=<hex> ...   e.g. 0x00=03 (key 0, one argument byte) or 0=  (key 0, no argument)\n' +
            '                        a key is 0..255 and is the APPLICATION\'s, not the platform\'s: what it means\n' +
            '                        comes from the device, which is why the value is bytes and not a typed grammar.\n' +
            '                        0x01=01 / 0x01=00 on a RELAY opens and closes the CART window -- the 5V rail to\n' +
            '                        the side Pi and modem. With CART_INTERVAL_MIN=0 there is no periodic window, so\n' +
            '                        this is the ONLY way the rail comes up: it is the one key here a remote site\n' +
            '                        depends on. 0x01=00 is the way back from a window that will not close, short of\n' +
            '                        the node\'s own two-hour backstop. (It was `diag-cart-enable` until 2026-12-08.)\n' +
            '                        both the relay and the sensor use 0x00 measure, whose argument is a sensor mask\n' +
            '                        (0x01 environment, 0x02 solar, absent or 0 = every group permitted). on a sensor\n' +
            '                        the mask is also bounded by its SEND_MASK config row, and a request naming only\n' +
            '                        groups that row forbids is REFUSED (the reason stays on the node).',
    },
    'raw': { summary: 'send a raw JSON request, e.g. raw \'{"cmd":"stat"}\'' },
};

/* Resolve leading argument words into a command name, longest match first, so a space-separated
   subject reads as it does on the serial console. Returns [name, remaining args]. */
function resolveCommand(words) {
    for (let n = Math.min(4, words.length); n >= 1; n--) {
        const joined = words.slice(0, n).join('-');
        if (COMMANDS[joined] !== undefined) return [joined, words.slice(n)];
    }
    return [words[0] ?? '', words.slice(1)];
}

// A record arrives as a string field inside the response envelope, because decoding it needs the
// @blackbox definitions header that only this side has. With --definitions, decode it in place so
// the printed response is JSON the whole way down.
function convertResponse(text, convert) {
    let obj;
    try {
        obj = JSON.parse(text);
    } catch {
        // not the envelope: telemetry, or a bare line from something that does not wrap
        return text
            .split('\n')
            .map((l) => convert(l.trim()) ?? l)
            .join('\n');
    }
    if (obj !== null && typeof obj === 'object' && typeof obj.record === 'string') {
        const decoded = convert(obj.record.trim());
        if (decoded !== null) {
            try {
                return JSON.stringify({ ...obj, record: JSON.parse(decoded) });
            } catch {
                /* leave the raw record in place */
            }
        }
    }
    return text;
}

/* The CONFIG wire types, as iotdata_node_config.h numbers them. */
const CONFIG_TYPES = { bool: 0, u8: 1, i8: 2, u16: 3, i16: 4, u32: 5, i32: 6, u64: 7, i64: 8, float: 9, string: 10, blob: 11 };

/*
 * `<id>:<type>=<value>` — numeric id, explicit type.
 *
 * NUMERIC because the gateway does not resolve names, and should not: an id is what travels, and the
 * client nearest the operator is the one place that turns a name into one. A gateway with no name
 * table is a gateway that cannot fall out of step with the firmware in the field — and one that
 * could run on an ESP32.
 *
 * EXPLICITLY TYPED because a write is not self-describing the way a read is. A node reports
 * id+type+value, but "0x051 = 20" does not say whether 20 is a u8 or a u32, and the record on the
 * wire carries the type in its own header. Nothing here validates the VALUE: the node owns the
 * bounds, and it answers with what is now true — so a refused value is simply absent from the reply.
 */
/* ONE ROW ID, for the READ side. An assignment carries a type because a write is not
   self-describing; a read needs the id alone, since the reply states each row's type itself. The
   bound is CONFIG's own -- twelve bits, which is why a row id is not a kvr key and travels as a
   u16 -- and ZERO IS REFUSED rather than sent, because the node's parser drops a 0 id and the
   request would quietly become the unqualified one. */
function parseConfigRow(name, word) {
    const id = Number.parseInt(word, String(word).toLowerCase().startsWith('0x') ? 16 : 10);
    if (!Number.isInteger(id) || id <= 0 || id > 0x0fff) throw new Error(`${name}: row '${word}' is not an id in 0x001..0xFFF`);
    return id;
}

function parseConfigAssignments(args) {
    if (args.length === 0) throw new Error('conf-set: needs at least one <id>:<type>=<value>');
    return args.map((a) => {
        const m = /^([^:]+):([a-z0-9]+)=(.+)$/i.exec(a);
        if (!m) throw new Error(`conf-set: '${a}' is not <id>:<type>=<value>, e.g. 0x051:u8=20`);
        const id = Number.parseInt(m[1], m[1].toLowerCase().startsWith('0x') ? 16 : 10);
        if (!Number.isInteger(id) || id < 0 || id > 0x0fff) throw new Error(`conf-set: id '${m[1]}' is not in 0x000..0xFFF`);
        const type = CONFIG_TYPES[m[2].toLowerCase()];
        if (type === undefined) throw new Error(`conf-set: unknown type '${m[2]}' (one of ${Object.keys(CONFIG_TYPES).join(', ')})`);
        const value = Number(m[3]);
        if (!Number.isFinite(value)) throw new Error(`conf-set: value '${m[3]}' is not a number`);
        return { id, type, value };
    });
}

/* A SETTINGS WRITE: `station=<id>` and `<subject>=<rule list>`, passed through as words.
 *
 * NOT PARSED HERE, and that is the opposite of what conf-set does with its ids. A config id has no
 * grammar -- a name becomes a number in the client, which is what keeps the gateway free of a name
 * table it would have to keep in step with every firmware in the field. A RULE LIST DOES have a
 * grammar, and that grammar already exists once, in C, where the config file and the device console
 * both read it. A second copy here is exactly the drift `make check` in this directory exists to
 * catch: the control vocabulary rotted on a rename once already. So the words travel and the one
 * parser parses them -- and a refusal comes back naming what was wrong, from the code that knows.
 */
function parseSettingsAssignments(args) {
    if (args.length === 0) throw new Error('sett-set: needs at least one <station|subject>=<value>');
    const set = {};
    for (const a of args) {
        const eq = a.indexOf('=');
        if (eq <= 0 || eq === a.length - 1) throw new Error(`sett-set: '${a}' is not <station|subject>=<value>, e.g. status=on-period:360m`);
        const key = a.slice(0, eq);
        const value = a.slice(eq + 1);
        if (set[key] !== undefined) throw new Error(`sett-set: '${key}' given twice`);
        /* the station is the one numeric field, and it is numeric on the wire: sent as a number so
           the gateway does not have to guess whether "0xF1B" is a station or a rule list */
        if (key === 'station') {
            const n = Number.parseInt(value, value.toLowerCase().startsWith('0x') ? 16 : 10);
            if (!Number.isInteger(n) || n < 1 || n > 4094) throw new Error(`sett-set: station '${value}' is not 1..4094`);
            set[key] = n;
        } else set[key] = value;
    }
    return set;
}

function buildRequest(name, args) {
    if (name === 'raw') {
        if (args[0] === undefined) throw new Error('raw: needs a JSON request, e.g. raw \'{"cmd":"stat"}\'');
        let req;
        try {
            req = JSON.parse(args[0]);
        } catch (e) {
            throw new Error('raw: invalid JSON: ' + e.message);
        }
        if (req.target === undefined) req.target = opts.target;
        if (opts.again) req.again = true;
        return req;
    }
    /* The name is sent as typed: the gateway resolves it against iotdata_node_control.h, so one
       place maps a name to a CONTROL key rather than two that must agree. This table is for help
       and local validation only -- which is why a name it holds and the C table does not fails
       here, locally, instead of travelling and coming back "unknown command". */
    const spec = COMMANDS[name];
    if (!spec) throw new Error(`unknown command '${name}' (try --help)`);
    /* §4's ids are (station << 12) | counter and are only legible in hex, which is why this is not
       parsed the way a station is. */
    const parseContent = (cmd, word) => {
        if (word === undefined) throw new Error(`${cmd}: name a content id (in hex)`);
        if (!/^(0[xX])?[0-9a-fA-F]{1,6}$/.test(word)) throw new Error(`${cmd}: '${word}' is not a content id`);
        return word;
    };
    const req = { cmd: name, target: opts.target };
    /* SET ON EVERY COMMAND, not declared per-command in COMMANDS, because it is not an argument --
       it says something about the FRAME rather than about what the frame asks for, and "did that
       land?" is the same question whatever was sent. So it is a global option beside --target,
       which is the other thing that describes the frame rather than the command. */
    if (opts.again) req.again = true;
    if (spec.takes === 'settings') req.set = parseSettingsAssignments(args);
    else if (spec.takes === 'station') req.station = parseStation(args[0]);
    else if (spec.takes === 'station+action') {
        req.station = parseStation(args[0]);
        if (args[1] !== undefined) req.action = args[1];
    } else if (spec.takes === 'content') {
        req.content = parseContent(name, args[0]);
    } else if (spec.takes === 'content+audience') {
        /* The audience is who the OFFER is for and not who the command is for: --target picks the
           node that will advertise, and this picks whom it advertises TO. Omitted means everybody,
           which is what an advertisement normally is -- a named station is the test rig's way of
           isolating one path, since a broadcast cannot be told from a relay's repeat of it. */
        req.content = parseContent(name, args[0]);
        if (args[1] !== undefined) req.station = parseStation(args[1]);
    } else if (spec.takes === 'manifest') {
        /* NAMED RATHER THAN POSITIONAL, because a program should not have to count words -- the
           node's own console takes the same fields in order, since four optional words in a row is
           still readable by hand. Every one of them has a default, and `indefinite` is the expiry
           default because 0 is §3's revocation sentinel: forgetting to say costs nothing, and must
           never withdraw the thing it was meant to offer. */
        req.content = parseContent(name, args[0]);
        /* THE SIGNATURE STREAM IS REQUIRED HERE AND NOWHERE BELOW. §3 makes it "mandatory to
           provide, optional to use", and this is one of the two places that provides -- the other
           being the node's own console. Every layer under them takes any value, forgivingly,
           because a manifest off the air may legitimately carry 0 (it IS a signature stream) and
           refusing one would make us the arbiter of somebody else's implementation. Here, where a
           PERSON is describing an offer, forgetting it has to be impossible.
           `self` is the deliberate zero: a signature stream's own manifest names none, since
           hashing the hashes would recurse without end. */
        if (opts.sig === null) throw new Error(`${name}: name the signature stream with --sig <id>, or --sig self if this IS one`);
        req.sig = opts.sig === 'self' || opts.sig === 'none' ? '0' : parseContent(name, opts.sig);
        if (opts.name !== null) req.name = opts.name;
        if (opts.expiry !== null) req.expiry = opts.expiry;
        if (opts.encoding !== null) req.encoding = opts.encoding;
    } else if (spec.takes === 'scope+content') {
        /* THE SCOPE FIRST AND THE IDS AFTER IT, which is the wire's order and not just this
           parser's: the selection is [scope][id:u24]*, so an id cannot be named without a scope to
           put it after. All omitted is the unqualified question -- everything a node holds.
           ONE ID TRAVELS AS A STRING AND SEVERAL AS AN ARRAY, which is the spelling `target`
           already has: asking about one object is the common case and should not have to be written
           as a list of one. */
        /* AND THE SCOPE WORD IS CHECKED HERE, which no other scope is: everywhere else a word this
           tool does not know is the node's to reject, and the cost of being wrong is an error back.
           Here it is silence -- `cont 1a2b3c` would travel as the scope "1a2b3c", which the node
           reads as the default scope with NO id, and the answer would be a node's whole inventory
           presented as the answer about one object. */
        if (args[0] !== undefined && !['items', 'content', 'manifests'].includes(args[0]))
            throw new Error(`${name}: '${args[0]}' is not a scope -- name the scope first (items|manifests), then the ids`);
        if (args[0] !== undefined) req.scope = args[0];
        const ids = args.slice(1).map((w) => parseContent(name, w));
        if (ids.length === 1) req.content = ids[0];
        else if (ids.length > 1) req.content = ids;
    } else if (spec.takes === 'scope+keys') {
        /* THE SCOPE FIRST AND ITS FIELD NAMES AFTER IT, as `[scope][key:u8]*' on the wire -- so a
           key cannot be named without a scope to put it after, which is also what the help says.
           FOUND MISSING 2026-12-02, and it had been missing since `stat` grew keys on 2026-11-26:
           the command declared `scope+keys` and no branch here read it, so EVERY scope word was
           dropped in silence. The node reads an absent scope as STATUS_SCOPE_DEFAULT, which is
           node|mesh|content -- so `stat content` and `stat node` answered the same thing and the
           assertions on them passed, while the three TABLE scopes (node-peers, filters,
           mesh-peers) were simply unreachable from a manager: each one asked for a table and got
           the default set back. Exactly the `conf` fault above, in the one command most used.
           THE SCOPE WORD IS CHECKED HERE, which the NODE deliberately does not do -- its parser is
           lenient because a member name has already said what the word was for. That leniency is
           what made this silent, so the check belongs on this side, where the operator is. */
        if (args[0] !== undefined) {
            const SCOPES = ['node', 'mesh', 'node-peers', 'mesh-peers', 'filters', 'content', 'all', 'stations', 'peers'];
            const words = args[0].split(',').map((w) => w.trim()).filter((w) => w.length > 0);
            const unknown = words.filter((w) => !SCOPES.includes(w));
            if (words.length === 0 || unknown.length > 0)
                throw new Error(`${name}: '${unknown.join(',') || args[0]}' is not a scope -- name the scope first (${SCOPES.join(' | ')}), then the field names`);
            req.scope = words.join(',');
            if (args.length > 1) req.keys = args.slice(1).join(',');
        }
    } else if (spec.takes === 'scope+rows') {
        /* THE SCOPE FIRST AND THE IDS AFTER IT, as `[scope][id:u16]*' on the wire -- the same order
           and the same reason as scope+content above. AND THE SCOPE WORD IS CHECKED HERE, for the
           reason that one is: `conf 0x0F0` would otherwise travel as the scope word "0x0F0", which
           a node reads as scope ALL with no ids, and its whole table would come back as the answer
           about one row. */
        if (args[0] !== undefined && !['all', 'written'].includes(args[0]))
            throw new Error(`${name}: '${args[0]}' is not a scope -- name the scope first (all|written), then the row ids`);
        if (args[0] !== undefined) req.scope = args[0];
        const rows = args.slice(1).map((w) => parseConfigRow(name, w));
        if (rows.length > 0) req.rows = rows;
    } else if (spec.takes === 'keys') {
        /* ONE WORD PER KEY, travelling as a comma-separated string -- which the node reads either
           way (a JSON array is accepted too), and a string is what an operator just typed. NO
           WORDS IS THE UNQUALIFIED REQUEST and sends no `keys` member at all, so `vers` is byte
           for byte the request it was before keys existed. */
        if (args.length > 0) req.keys = args.join(',');
        /* THE `scope` KIND HAD ONE USER, node-filters-clear, and went with it when the filter policy
           became a setting (2026-12-06). The branch is removed rather than left standing, because an
           unreachable arm is what check-takes exists to find -- see the `station` advisory it still
           prints, which predates this.
           AND THE KIND IS NAMED HERE WITHOUT ITS DECLARATION SPELLING, deliberately: check-takes
           greps the SOURCE TEXT, so a comment quoting that spelling is indistinguishable from a
           command declaring it, and this comment failed the check once for exactly that. */
    } else if (spec.takes === 'config') req.set = parseConfigAssignments(args);
    else if (spec.takes === 'control') {
        /* <key>=<hex>, and the hex is passed through verbatim: the gateway parses it, because the
           gateway is what must refuse a bad one with a reason an operator reads. */
        if (args.length === 0) throw new Error('ctrl-send: needs at least one <key>=<hex>, e.g. 0x00=03');
        req.set = {};
        for (const a of args) {
            const eq = a.indexOf('=');
            if (eq <= 0) throw new Error(`ctrl-send: '${a}' is not <key>=<hex>, e.g. 0x00=03`);
            req.set[a.slice(0, eq)] = a.slice(eq + 1);
        }
    }
    else if (spec.takes === 'stations') {
        /* A survey is not addressed to anybody: the gateway airs it and whoever hears it decides.
           Sending a target would suggest otherwise, so it is left off. */
        delete req.target;
        const words = args
            .join(',')
            .split(',')
            .map((w) => w.trim())
            .filter((w) => w.length > 0);
        if (words.length === 0) throw new Error('survey: name at least one station to watch for');
        req.stations = words.map(parseStation);
        req.duration = opts.duration;
        req.batch = opts.batch;
        if (opts.id !== null) req.id = opts.id;
    } else if (spec.takes === 'words') {
        /* PASSED THROUGH VERBATIM, as a list, because the gateway's node layer is what knows the
           grammar -- and because splitting here and joining there is two chances to disagree about
           a space. No target: the rule is the gateway's own state (see the table entry). */
        delete req.target;
        req.rule = args;
    } else if (spec.takes === 'id') {
        delete req.target;
        const word = (args[0] ?? 'all').toLowerCase();
        if (word !== 'all' && word !== '*') req.id = word;
    }
    return req;
}

// ------------------------------------------------------------------------------------------------------------------------

function usage() {
    display.log('iotdata_gateway_control.js - drive iotdata node CONTROL commands over MQTT\n');
    display.log('Usage: iotdata_gateway_control.js [options] <command> [args]\n');
    display.log('Options:');
    display.log(`  --broker <url>   MQTT broker      (default: ${DEFAULTS.broker}, or $MQTT_BROKER)`);
    display.log(`  --prefix <p>     topic prefix     (default: ${DEFAULTS.prefix}, or $IOTDATA_PREFIX)`);
    display.log('  --target <t>     all | broadcast | <station id: 1..4094 or 0x..> | a comma-separated list of ids (default: all)');
    display.log(`  --watch [secs]   after sending, print live telemetry for N seconds (default ${DEFAULTS.watch})`);
    display.log('  --definitions <hdr>  blackbox record header (with // @blackbox tag=...); while watching,');
    display.log('                   convert recognised record lines (e.g. a blackbox-dump reply) CSV -> JSON');
    display.log(`  --duration <min> survey: how long the directive lives, in MINUTES (default ${DEFAULTS.duration})`);
    display.log(`  --batch <secs>   survey: how often each relay reports, in SECONDS (default ${DEFAULTS.batch})`);
    display.log('  --id <hex>       survey: the directive id (default: the gateway picks one).');
    display.log('                   Re-sending the SAME id is safe -- relays already surveying pass it on and carry on unchanged');
    display.log('  --again          send this as a DELIBERATE repeat. A down frame is deduplicated by the hash of its');
    display.log('                   whole content, so re-sending a command unchanged is thrown by every node that');
    display.log('                   already saw it -- for 30s where the gateway reaches the node directly, and for a');
    display.log('                   DAY where a relay is holding it. This adds a DISCRIMINATOR so the frame is new.');
    display.log('                   Use it when a command seemed not to arrive; never by default, or a flood cannot end');
    display.log('  --dry-run | -n   print the request that would be sent, do not connect');
    display.log('  --verbose | --debug | --help\n');
    display.log('Commands  (spaced or hyphenated: `mesh peers clear`):');
    /* Measured, not a constant: the names grew prefixes (node-, mesh-, diag-bbox-, diag-cart-)
       and a hardcoded column silently stopped aligning when they did. */
    const w = Math.max(...Object.keys(COMMANDS).map((n) => n.length));
    const pad = ''.padEnd(w);
    for (const [name, c] of Object.entries(COMMANDS)) {
        display.log(`  ${name.padEnd(w)} ${c.summary}`);
        if (c.takes === 'station') display.log(`  ${pad}   takes <station>`);
        if (c.takes === 'station+action') display.log(`  ${pad}   takes <station> <action>`);
        if (c.takes === 'config') display.log(`  ${pad}   takes ${c.config}`);
        if (c.takes === 'settings') display.log(`  ${pad}   takes ${c.settings}`);
        if (c.takes === 'stations') display.log(`  ${pad}   takes ${c.stations}`);
        if (c.takes === 'id') display.log(`  ${pad}   takes ${c.ids}`);
        if (c.takes === 'content') display.log(`  ${pad}   takes ${c.contents}`);
        if (c.takes === 'words') display.log(`  ${pad}   takes ${c.words}`);
        if (c.actions) display.log(`  ${pad}   action: ${c.actions}`);
        if (c.scopes) display.log(`  ${pad}   scope: ${c.scopes}`);
        if (c.keys) display.log(`  ${pad}   keys: ${c.keys}`);
        if (c.rows) display.log(`  ${pad}   rows: ${c.rows}`);
    }
}

// ------------------------------------------------------------------------------------------------------------------------

function parseArgv(argv) {
    const rest = [];
    for (let i = 0; i < argv.length; i++) {
        const a = argv[i];
        if (a === '--broker') opts.broker = argv[++i];
        else if (a === '--prefix') opts.prefix = argv[++i];
        else if (a === '--target') opts.target = parseTarget(argv[++i]);
        else if (a === '--definitions' || a === '--records') opts.definitions = argv[++i];
        else if (a === '--duration') opts.duration = Number(argv[++i]);
        else if (a === '--batch') opts.batch = Number(argv[++i]);
        else if (a === '--id') opts.id = argv[++i];
        else if (a === '--name') opts.name = argv[++i];
        else if (a === '--expiry') opts.expiry = argv[++i]; /* a string: `indefinite` is a legal value */
        else if (a === '--encoding') opts.encoding = argv[++i];
        else if (a === '--sig') opts.sig = argv[++i];
        else if (a === '--watch') {
            const n = Number(argv[i + 1]);
            if (!Number.isNaN(n) && argv[i + 1] !== undefined) {
                opts.watch = n;
                i++;
            } else opts.watch = DEFAULTS.watch;
        } else if (a === '--again') opts.again = true;
        else if (a === '--dry-run' || a === '-n') opts.dryRun = true;
        else if (a === '--verbose' || a === '-v') opts.verbose = true;
        else if (a === '--debug') opts.debug = true;
        else if (a === '--help' || a === '-h') {
            usage();
            process.exit(0);
        } else if (a.startsWith('--')) throw new Error(`unknown option '${a}'`);
        else rest.push(a);
    }
    return rest;
}

// ------------------------------------------------------------------------------------------------------------------------
// Record CSV -> JSON, using the blackbox csv2json module + a component's record header. Returns a
// function line->JSON-string for recognised records, or null for anything else (so callers keep the
// raw line). Returns null overall (records stay CSV) if csv2json or the header can't be loaded.
// ------------------------------------------------------------------------------------------------------------------------

function makeRecordConverter(defsPath) {
    const fs = require('fs');
    const path = require('path');
    // csv2json lives in the blackbox repo, a sibling under iotdata-depend; env override for other layouts.
    const modPath = process.env.BLACKBOX_CSV2JSON || path.resolve(__dirname, '../../../iotdata-depend/blackbox/js/csv2json.js');
    let parseDefinitions, csvLineToJson;
    try {
        ({ parseDefinitions, csvLineToJson } = require(modPath));
    } catch (e) {
        display.err(`warning: csv2json not found at ${modPath} (${e.message}); records stay CSV`);
        return null;
    }
    let schema;
    try {
        schema = parseDefinitions(fs.readFileSync(defsPath, 'utf8'));
    } catch (e) {
        display.err(`warning: cannot read definitions '${defsPath}' (${e.message}); records stay CSV`);
        return null;
    }
    const tags = Object.keys(schema);
    display.verbose(`csv2json: ${tags.length} record type(s) from ${defsPath}: ${tags.join(', ') || '(none)'}`);
    return (line) => {
        if (!line) return null;
        const tag = line.split(',', 1)[0];
        if (!Object.prototype.hasOwnProperty.call(schema, tag)) return null; // not a known record → leave as CSV/text
        try {
            return JSON.stringify(csvLineToJson(line, schema));
        } catch {
            return null;
        }
    };
}

// ------------------------------------------------------------------------------------------------------------------------

/* When every address of a name fails, Node raises an AggregateError whose message is EMPTY, with the
   reasons in .errors -- so say what failed, and what each address said. */
function mqttError(e) {
    const what = e.message || e.code || String(e);
    const each = Array.isArray(e.errors) ? e.errors.map((x) => `${x.address}${x.port ? ':' + x.port : ''} ${x.code || x.message}`) : [];
    return each.length ? `${what} (${each.join(', ')})` : what;
}

async function main() {
    let rest;
    try {
        rest = parseArgv(process.argv.slice(2));
    } catch (e) {
        display.err('error: ' + e.message);
        process.exit(2);
    }
    if (rest.length === 0) {
        usage();
        process.exit(1);
    }

    /* longest-match, so `mesh peers clear` reads as it does on the serial console */
    const [command, args] = resolveCommand(rest);
    let request;
    try {
        request = buildRequest(command, args);
    } catch (e) {
        display.err('error: ' + e.message);
        process.exit(2);
    }

    const topicReq = `${opts.prefix}/manage/req`;
    const payload = JSON.stringify(request);

    if (opts.dryRun) {
        display.log(`(dry-run) -> ${topicReq}  ${payload}`);
        return;
    }

    let mqtt;
    try {
        mqtt = require('mqtt');
    } catch {
        display.err("error: the 'mqtt' package is not installed — run: npm install (in this dir)");
        process.exit(1);
    }

    /* THE BROKER BY ITS IPv4 ADDRESS, when it has one: the fleet's broker listens on IPv4 only, and an
       mDNS lookup for either family can come back with the IPv6 addresses alone -- every one refused.
       TLS keeps the name, which its certificate is checked against. */
    let broker = opts.broker;
    try {
        const u = new URL(opts.broker);
        if (u.protocol === 'mqtt:' || u.protocol === 'tcp:') {
            const { address } = await require('dns').promises.lookup(u.hostname, { family: 4 });
            if (address !== u.hostname) {
                u.hostname = address;
                broker = u.toString();
            }
        }
    } catch {
        /* no IPv4 address for it: connect by name, as given */
    }
    display.verbose(`connecting to ${opts.broker}${broker !== opts.broker ? ` (${broker})` : ''}`);
    const client = mqtt.connect(broker);

    client.on('error', (e) => {
        display.err(`error: mqtt: ${mqttError(e)}`);
        process.exit(1);
    });

    await new Promise((resolve) => client.on('connect', resolve));
    display.verbose('connected');

    await new Promise((resolve, reject) => client.publish(topicReq, payload, { qos: 0 }, (e) => (e ? reject(e) : resolve()))).catch((e) => {
        display.err(`error: publish failed: ${e.message}`);
        process.exit(1);
    });
    display.log(`-> ${topicReq}  ${payload}`);

    if (opts.watch > 0) {
        const watchTopic = `${opts.prefix}/#`;
        const convert = opts.definitions ? makeRecordConverter(opts.definitions) : null;
        display.log(`watching ${watchTopic} for ${opts.watch}s  (replies and reports arrive on ${opts.prefix}/manage/from/<station> as JSON; table dumps go to the target's own console)`);
        client.on('message', (topic, msg) => {
            const text = msg.toString();
            display.log(`<- ${topic}  ${convert ? convertResponse(text, convert) : text}`);
        });
        await new Promise((resolve, reject) => client.subscribe(watchTopic, (e) => (e ? reject(e) : resolve()))).catch((e) => {
            display.err(`error: subscribe failed: ${e.message}`);
            process.exit(1);
        });
        await new Promise((resolve) => setTimeout(resolve, opts.watch * 1000));
    }

    client.end();
}

main();
