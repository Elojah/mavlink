GO                 = go
GOFMT              = gofmt
PYTHON             = python3
# Pinned, like golangci-lint in CI. go run leaves go.mod alone.
BENCHSTAT          = $(GO) run golang.org/x/perf/cmd/benchstat@v0.0.0-20260908200009-22c9c6c9d4da

# Which benchmarks run (a regexp), how many times benchcmp and compare run each, and what benchcmp compares the working
# tree with.
BENCH             ?= .
BENCH_COUNT       ?= 10
BENCH_BASE        ?= main
BENCH_DIR          = .bench
BENCH_FLAGS        = -run '^$$' -bench '$(BENCH)' -benchmem

# How long fuzz runs each target, and the targets, as package:name.
FUZZ_TIME         ?= 30s
FUZZ_TARGETS       = .:FuzzReader .:FuzzUnmarshal ./vehicle:FuzzVehicle

# The modules tidy, lint and test cover. tools/mavgen is one of its own, so that the XML it reads stays out of the
# library's module, bench another, so that gomavlib, which it compares the library with, stays out of its go.mod, and
# so are the commands, so that pflag and x/sys do.
CMDS               = cmd/mavlinkd cmd/mavlink
MODULES            = . tools/mavgen bench $(CMDS)

# MAVLink's message definitions, which dialects vendors at DIALECTS_REF.
DIALECTS_REPO      = https://github.com/mavlink/mavlink
DIALECTS_REF      ?= 4e2d89b80930fcf03b5f55b50adffa43547e1157
DIALECTS_DIR       = tools/mavgen/xml
# The files generated, and those they include, which dialects vendors too.
DIALECTS           = minimal standard common ardupilotmega uAvionix icarous loweheiser cubepilot csAirLink

# pymavlink, MAVLink's reference implementation, which vectors runs at PYMAVLINK_REF, its generator on the vendored
# definitions.
PYMAVLINK_REPO     = https://github.com/ArduPilot/pymavlink
PYMAVLINK_REF     ?= 57b4352e74bb57400c5e0e602fecae7dfae3552c

# The packages tinygo-test covers, the examples tinygo-run and tinygo-build cover, and the board tinygo-build targets.
TINYGO             = tinygo
TINYGO_TARGET     ?= pico
TINYGO_PACKAGES    = . ./dialect/... ./command ./param ./vehicle
EXAMPLES           = $(patsubst %/,%,$(wildcard examples/*/))
# Prints the lines under // Output: in an example's main_test.go, without their //.
EXAMPLE_OUTPUT     = awk '/\/\/ Output:/ { f = 1; next } f && /^}/ { f = 0 } f { sub(/^\t\/\/ ?/, ""); print }'

# For CI
ifneq ($(wildcard ./bin/golangci-lint),)
	GOLINT = $(CURDIR)/bin/golangci-lint
else
	GOLINT = golangci-lint
endif

V                 = 0
Q                 = $(if $(filter 1,$V),,@)
M                 = $(shell printf "\033[0;35m▶\033[0m")

.PHONY: all
all: check

# Tidy
.PHONY: tidy
tidy: ## Run go mod tidy, in each module
	$(info $(M) running go mod tidy) @
	$Q for m in $(MODULES); do (cd $$m && $(GO) mod tidy) || exit 1; done

# Check
.PHONY: check
check: lint test ## Run lint and tests

# Lint
.PHONY: lint
lint: ## Run golangci-lint, in each module
	$(info $(M) running $(GOLINT))
	$Q for m in $(MODULES); do (cd $$m && $(GOLINT) run) || exit 1; done

# Test
.PHONY: test
# GOMAXPROCS 1 interleaves goroutines differently from several cores, and -shuffle, whose seed -v prints, catches tests
# that depend on each other. Each benchmark runs once too, since go test alone compiles them but never runs them.
test: ## Run tests with race detector, shuffled, with GOMAXPROCS 1 and 4, and each benchmark once, in each module
	$(info $(M) running go test) @
	$Q for m in $(MODULES); do (cd $$m && $(GO) test -cover -race -shuffle=on -cpu 1,4 -v -bench . -benchtime 1x ./...) || exit 1; done

# Dialects
.PHONY: generate
generate: ## Generate dialect/ from the vendored definitions
	$(info $(M) running go generate) @
	$Q $(GO) generate ./dialect

.PHONY: dialects
# GitHub serves a commit by its hash, so a shallow fetch of DIALECTS_REF is enough.
dialects: ## Vendor MAVLink's message definitions at DIALECTS_REF, then generate
	$(info $(M) vendoring $(DIALECTS_REPO) at $(DIALECTS_REF)) @
	$Q set -e; \
	src=$$(mktemp -d); trap 'rm -rf "$$src"' EXIT; \
	git -C "$$src" init -q; \
	git -C "$$src" fetch -q --depth 1 $(DIALECTS_REPO) $(DIALECTS_REF); \
	git -C "$$src" checkout -q FETCH_HEAD; \
	mkdir -p $(DIALECTS_DIR); rm -f $(DIALECTS_DIR)/*.xml; \
	for d in $(DIALECTS); do cp "$$src/message_definitions/v1.0/$$d.xml" $(DIALECTS_DIR)/; done; \
	cp "$$src/COPYING" $(DIALECTS_DIR)/COPYING; \
	echo $(DIALECTS_REF) > $(DIALECTS_DIR)/REF
	$Q $(MAKE) --no-print-directory generate

.PHONY: vectors
# pymavlink's generator runs on the vendored definitions, so that the vectors and the library share them. Its generated
# Python needs nothing but the standard library: no fastcrc, no lxml, whose absence only skips validation.
vectors: ## Encode random messages with pymavlink into testdata/pymavlink.txt
	$(info $(M) encoding random messages with pymavlink at $(PYMAVLINK_REF)) @
	$Q set -e; \
	src=$$(mktemp -d); trap 'rm -rf "$$src"' EXIT; \
	git -C "$$src" init -q pymavlink; \
	git -C "$$src/pymavlink" fetch -q --depth 1 $(PYMAVLINK_REPO) $(PYMAVLINK_REF); \
	git -C "$$src/pymavlink" checkout -q FETCH_HEAD; \
	mkdir -p testdata; \
	$(PYTHON) -I tools/vectors/gen.py "$$src" $(DIALECTS_DIR) "$$src/gen" > testdata/pymavlink.txt.tmp; \
	mv testdata/pymavlink.txt.tmp testdata/pymavlink.txt

# TinyGo
.PHONY: tinygo
tinygo: tinygo-test tinygo-run tinygo-build ## Run tinygo-test, tinygo-run and tinygo-build

.PHONY: tinygo-test
tinygo-test: ## Run the tests with TinyGo, but those needing a socket
	$(info $(M) running tinygo test) @
	$Q for p in $$($(GO) list $(TINYGO_PACKAGES)); do $(TINYGO) test $$p || exit 1; done

.PHONY: tinygo-run
# An example passes if it prints its Example's output block.
tinygo-run: ## Run each example with TinyGo, and diff what it prints with its Example's output
	$(info $(M) running each example with tinygo run) @
	$Q set -e; \
	out=$$(mktemp -d); trap 'rm -rf "$$out"' EXIT; \
	for e in $(EXAMPLES); do \
		echo "$(M) $$e"; \
		$(EXAMPLE_OUTPUT) $$e/main_test.go > "$$out/want"; \
		$(TINYGO) run ./$$e > "$$out/got"; \
		diff -u "$$out/want" "$$out/got"; \
	done

.PHONY: tinygo-build
# -size short prints how much flash and RAM each takes.
tinygo-build: ## Build each example with TinyGo for TINYGO_TARGET (pico), without running it
	$(info $(M) building each example for $(TINYGO_TARGET) with tinygo build) @
	$Q set -e; \
	out=$$(mktemp -d); trap 'rm -rf "$$out"' EXIT; \
	for e in $(EXAMPLES); do \
		echo "$(M) $$e"; \
		$(TINYGO) build -target=$(TINYGO_TARGET) -size short -o "$$out/main.elf" ./$$e; \
	done

# Install
.PHONY: install
install: ## Install the commands, mavlinkd and mavlink, in GOBIN
	$(info $(M) running go install) @
	$Q for m in $(CMDS); do $(GO) install -C $$m . || exit 1; done

# Fuzz
.PHONY: fuzz
fuzz: ## Run each fuzz target for FUZZ_TIME (30s)
	$(info $(M) running each fuzz target for $(FUZZ_TIME)) @
	$Q for t in $(FUZZ_TARGETS); do \
		echo "$(M) $$t"; \
		$(GO) test -run '^$$' -fuzz "^$${t##*:}\$$" -fuzztime $(FUZZ_TIME) $${t%%:*} || exit 1; \
	done

# Bench
.PHONY: bench
bench: ## Run benchmarks (BENCH=regexp)
	$(info $(M) running go test -bench) @
	$Q $(GO) test $(BENCH_FLAGS) ./...

# The runs alternate between the two trees, so that drift, such as a laptop heating up, affects both alike. The results
# stay in $(BENCH_DIR), for benchstat with other flags.
.PHONY: benchcmp
benchcmp: ## Compare benchmarks of BENCH_BASE (main) and the working tree with benchstat
	$(info $(M) running benchmarks of $(BENCH_BASE) and the working tree, $(BENCH_COUNT) times each) @
	$Q set -e; \
	base=$$(mktemp -d); trap 'rm -rf "$$base"' EXIT; \
	git archive -o "$$base/src.tar" $(BENCH_BASE); tar -x -f "$$base/src.tar" -C "$$base"; \
	mkdir -p $(BENCH_DIR); rm -f $(BENCH_DIR)/base.txt $(BENCH_DIR)/worktree.txt; \
	for i in $$(seq $(BENCH_COUNT)); do \
		echo "$(M) run $$i of $(BENCH_COUNT)"; \
		(cd "$$base" && $(GO) test $(BENCH_FLAGS) -count 1 ./...) >> $(BENCH_DIR)/base.txt; \
		$(GO) test $(BENCH_FLAGS) -count 1 ./... >> $(BENCH_DIR)/worktree.txt; \
	done
	$Q $(BENCHSTAT) $(BENCH_BASE)=$(BENCH_DIR)/base.txt worktree=$(BENCH_DIR)/worktree.txt

# Each benchmark of bench/ runs both libraries in turn, as sub-benchmarks lib=mavlink and lib=gomavlib, which benchstat
# puts in columns.
.PHONY: compare
compare: ## Compare the library with gomavlib, BENCH_COUNT times, with benchstat
	$(info $(M) running the benchmarks of bench/, $(BENCH_COUNT) times) @
	$Q mkdir -p $(BENCH_DIR)
	$Q cd bench && $(GO) test $(BENCH_FLAGS) -count $(BENCH_COUNT) . > ../$(BENCH_DIR)/gomavlib.txt
	$Q $(BENCHSTAT) -col /lib $(BENCH_DIR)/gomavlib.txt

## Helpers

.PHONY: go-version
go-version: ## Print go version used in this makefile
	$Q echo $(GO)

.PHONY: fmt
fmt: ## Format code
	$(info $(M) running $(GOFMT)) @
	$Q $(GOFMT) -l -w .

.PHONY: doc
doc: ## Print package documentation
	$(info $(M) running go doc) @
	$Q $(GO) doc -all .

.PHONY: help
help: ## Print this
	@grep -E '^[ a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "\033[36m%-15s\033[0m %s\n", $$1, $$2}'
