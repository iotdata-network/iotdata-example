
##
## iotdata gateway control — install only
##

TARGET=iotdata_gateway_control
SCRIPT=$(TARGET).js

all: node_modules
	@echo "nothing to build ($(SCRIPT) is a script); use 'make install'"

node_modules: package.json
	npm install --omit=dev
	@touch node_modules
deps: node_modules
.PHONY: deps

check: $(SCRIPT)
	node --check $(SCRIPT)
	@echo "syntax OK"
	@$(MAKE) --no-print-directory check-vocabulary
	@$(MAKE) --no-print-directory check-takes
	@$(MAKE) --no-print-directory check-takes-present

# Every command this script offers must exist in iotdata_node_control.h, because THAT is what the
# gateway resolves a `cmd` against -- a name only this side knows travels over MQTT and comes back
# "unknown command". Six names are local by design: `raw` never leaves this script; conf-set,
# sett-set and ctrl-send are WRITES rather than verbs, so they travel as a CONFIG, SETTINGS or
# CONTROL TLV and not as a command (see ctrl_settings_build); and survey and survey-cancel are
# handled in the gateway's own ctrl_from_message rather than through the control table.
# ctrl-send IS LOCAL FOR A STRONGER REASON than the other two: CONTROL is the APPLICATION's type, so
# the platform vocabulary this check validates against cannot ever name one of its keys. The header is absent in an installed copy, so a missing one skips the check
# rather than failing it.
# diag-drop IS LOCAL BECAUSE IT NAMES NO STATION: a drop rule is state inside the gateway process
# and never becomes a DOWN frame, so there is nothing for the control vocabulary to carry. The same
# words reach a RELAY at its own console (`diag drop ...`), which is that node's only door --
# iotdata_node_drop.h owns the grammar for both.
VOCABULARY=../../../iotdata-platform/include/iotdata_node_control.h
VOCABULARY_LOCAL=conf-set sett-set ctrl-send survey survey-cancel raw diag-drop diag-trace diag-send
# BOTH DIRECTIONS, because only one of them was ever checked. A verb here that the node dropped is a
# rename rotting, which this always caught. A verb the NODE has and this does not is a command that
# can be typed at a console and never sent over MQTT -- which is how content-ota and rollback were
# added without anyone noticing they were unreachable from a manager. Deliberate omissions go in
# VOCABULARY_SKIP, so that "not offered" is a decision on the record rather than an oversight.
VOCABULARY_SKIP=
check-vocabulary: $(SCRIPT)
	@if [ ! -f $(VOCABULARY) ]; then echo "no $(VOCABULARY), skipping vocabulary check"; exit 0; fi; \
	grep -oE "^[[:space:]]+\{ \"[a-z-]+\"" $(VOCABULARY) | tr -d '{" \t' | sort -u > .vocab.c; \
	grep -oE "^[[:space:]]+'[a-z-]+':" $(SCRIPT) | tr -d "': \t" | sort -u > .vocab.js; \
	for n in $(VOCABULARY_LOCAL); do echo $$n; done | sort -u >> .vocab.c; \
	sort -u -o .vocab.c .vocab.c; \
	dead=`comm -23 .vocab.js .vocab.c`; \
	missing=`comm -13 .vocab.js .vocab.c`; \
	for n in $(VOCABULARY_SKIP); do missing=`echo "$$missing" | grep -vx $$n || true`; done; \
	rm -f .vocab.c .vocab.js; \
	if [ -n "$$dead" ]; then echo "vocabulary: offered here but unknown to the gateway:"; echo "$$dead" | sed 's/^/  /'; exit 1; fi; \
	if [ -n "$$missing" ]; then echo "vocabulary: in the node's table and NOT offered here:"; echo "$$missing" | sed 's/^/  /'; \
	  echo "add them to $(SCRIPT), or to VOCABULARY_SKIP if they are deliberately node-only"; exit 1; fi; \
	echo "vocabulary OK"
.PHONY: check-vocabulary

# EVERY `takes` MUST HAVE A BRANCH THAT READS IT. `takes` is a free-form string shared between the
# command table and buildRequest, and nothing made the two agree -- so when `stat` was given keys on
# 2026-11-26 and its `takes` became 'scope+keys', the branch that used to read 'scope' stopped
# matching and EVERY scope word was dropped in silence. The node reads an absent STATUS scope as the
# default set (node|mesh|content), so `stat content` and `stat node` answered the same thing and
# every assertion on them still passed, while `stat node-peers`, `stat filters` and `stat mesh-peers`
# became unreachable from a manager: each asked for a table and got the default back. Found
# 2026-12-02, by which time it had also happened to `conf`.
#
# THE DEAD DIRECTION IS A WARNING AND NOT A FAILURE: a branch no command declares is unreachable
# code, which costs nothing and may be a command about to be added.
#
# `nothing` IS EXCLUDED FROM THE DECLARED SET, because it names the ABSENCE of arguments -- there is
# by definition no branch to read it, so it would land in `missing` and fail for being what it says.
# It exists so that "this command takes no arguments" can be WRITTEN DOWN: an absent `takes` and a
# deliberate one were indistinguishable, which is the hole check-takes-present now closes.
check-takes: $(SCRIPT)
	@grep -oE "takes: '[a-z+]+'" $(SCRIPT) | sed "s/takes: //" | tr -d "'" | sort -u | grep -v '^nothing$$' > .takes.decl; \
	grep -oE "spec\.takes === '[a-z+]+'" $(SCRIPT) | sed "s/spec.takes === //" | tr -d "'" | sort -u > .takes.disp; \
	missing=`comm -23 .takes.decl .takes.disp`; \
	dead=`comm -13 .takes.decl .takes.disp`; \
	rm -f .takes.decl .takes.disp; \
	if [ -n "$$dead" ]; then echo "takes: a branch no command declares (unreachable):"; echo "$$dead" | sed 's/^/  /'; fi; \
	if [ -n "$$missing" ]; then echo "takes: DECLARED BY A COMMAND AND READ BY NO BRANCH -- its arguments are silently dropped:"; \
	  echo "$$missing" | sed 's/^/  /'; exit 1; fi; \
	echo "takes OK"
.PHONY: check-takes

# AND EVERY REQUEST COMMAND MUST DECLARE SOMETHING, which check-takes above cannot see: it compares
# declared values against dispatch branches, so a command declaring NO `takes` at all is absent from
# both sides and passes. That is the case that actually shipped -- twice. See the script's own notes.
check-takes-present: $(SCRIPT)
	@node check_takes_present.js
.PHONY: check-takes-present

format:
	@command -v prettier >/dev/null && prettier --write $(SCRIPT) || echo "prettier not installed, skipping"

.PHONY: all check format

##

DEV_PACKAGES=nodejs npm
install-dev:
	apt install -y $(DEV_PACKAGES)
remove-dev:
	apt purge -y $(DEV_PACKAGES)
.PHONY: install-dev remove-dev

##

INSTALL=iotdata-gateway-control
DIR_INSTALL=/usr/local/bin
DIR_LIB=/usr/local/lib/iotdata-gateway-control
install_target: $(SCRIPT) node_modules
	install -d $(DIR_LIB)
	install -m 755 $(SCRIPT) $(DIR_LIB)/$(INSTALL)
	rm -rf $(DIR_LIB)/node_modules
	cp -a node_modules $(DIR_LIB)/node_modules
	ln -sfn $(DIR_LIB)/$(INSTALL) $(DIR_INSTALL)/$(INSTALL)
install: install_target
uninstall:
	rm -f $(DIR_INSTALL)/$(INSTALL)
	rm -rf $(DIR_LIB)
.PHONY: install install_target uninstall

##
