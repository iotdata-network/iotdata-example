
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

# Every command this script offers must exist in iotdata_node_control.h, because THAT is what the
# gateway resolves a `cmd` against -- a name only this side knows travels over MQTT and comes back
# "unknown command". Five names are local by design: `raw` never leaves this script; conf-set and
# sett-set are WRITES rather than verbs, so they travel as a CONFIG or SETTINGS TLV and not as a
# command (see ctrl_settings_build); and survey and survey-cancel are handled in the gateway's own
# ctrl_from_message rather than through the control table. The header is absent in an installed copy, so a missing one skips the check
# rather than failing it.
VOCABULARY=../../../iotdata-platform/include/iotdata_node_control.h
VOCABULARY_LOCAL=conf-set sett-set survey survey-cancel raw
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
