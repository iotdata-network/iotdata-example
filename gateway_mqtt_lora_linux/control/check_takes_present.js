/* EVERY `request ...` COMMAND MUST SAY WHAT IT TAKES, even if the answer is nothing.
 *
 * check-takes in the Makefile compares DECLARED `takes` strings against the dispatch branches that
 * read them, which catches a takes nobody handles and a branch nobody declares. It cannot catch the
 * third case, and that is the one that actually shipped twice: a command declaring NO takes at all
 * is invisible to both sides of that comparison. `conf` went six days unable to send a row id, and
 * `vari` could never send a key selection for VARIANT at all -- an unknown positional is DROPPED by
 * the parser, so the symptom is a command that works and quietly ignores half of what you typed.
 *
 * THE AUTHORITY IS iotdata_node.h's SELECTION TABLE: every reportable subject accepts a selection,
 * whether that is `[key]*` or `[scope][key]*`. So a request command with nothing to say is a bug
 * until somebody writes `takes: 'nothing'`, which makes the claim visible and reviewable rather
 * than absent. Parsed by brace depth rather than by regex, because the entries are a mix of
 * one-liners and blocks and a regex over that reads into the following entry -- which it did, while
 * this check was being written, and reported `vari` as compliant.
 */
const fs = require('fs');
const src = fs.readFileSync(`${__dirname}/iotdata_gateway_control.js`, 'utf8');

const at = src.indexOf('const COMMANDS = {');
if (at < 0) {
    console.error('check-takes-present: no COMMANDS table found');
    process.exit(2);
}
let i = src.indexOf('{', at), depth = 0, start = -1, name = null;
const entries = [];
/* EITHER QUOTE STYLE, and that is not pedantry: this pattern only matched a SINGLE-quoted summary,
   so writing one with double quotes -- which is what you reach for when the text contains an
   apostrophe -- dropped that command out of the check silently. The count went from 10 to 9 and
   nothing failed. A check whose coverage can shrink without saying so is the same class of problem
   as the `takes` mismatch this file exists to catch. */
const IS_REQUEST = /summary:\s*['"]request\b/;

for (; i < src.length; i++) {
    const c = src[i];
    if (c === '{') {
        depth++;
        if (depth === 2) start = i;
    } else if (c === '}') {
        depth--;
        if (depth === 1 && start >= 0 && name) {
            entries.push([name, src.slice(start, i + 1)]);
            start = -1;
            name = null;
        }
        if (depth === 0) break;
    } else if (depth === 1) {
        /* a key at the table's own level: 'name': { ... }  or  'name': { ... },  */
        const m = /^'([a-z0-9-]+)':\s*\{/.exec(src.slice(i));
        if (m) {
            name = m[1];
            /* a one-liner closes on the same construct; let the brace walk find it */
        }
    }
}

const bad = [];
for (const [cmd, body] of entries) {
    if (!IS_REQUEST.test(body)) continue;
    if (!/\btakes:\s*'/.test(body)) bad.push(cmd);
}
if (bad.length) {
    console.error(`takes: a request command that declares no arguments at all (say takes: 'nothing' if that is really true):`);
    for (const c of bad) console.error(`  ${c}`);
    process.exit(1);
}
console.log(`takes-present: ${entries.filter(([, b]) => IS_REQUEST.test(b)).length} request command(s), each declaring what it takes`);
