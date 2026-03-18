IDF = source ~/Code/espressif/esp-idf/export.sh >/dev/null 2>&1

PORT ?= /dev/cu.usbmodem1101
SRCS = $(wildcard main/*.c)

.PHONY: flash-monitor
flash-monitor: build/pid-demonstrator.bin ## Build, flash, and monitor (default)
	bash -c '$(IDF) && idf.py -p $(PORT) flash monitor'

build/pid-demonstrator.bin: $(SRCS) main/CMakeLists.txt CMakeLists.txt sdkconfig
	bash -c '$(IDF) && idf.py build'

.PHONY: build
build: build/pid-demonstrator.bin ## Build firmware

.PHONY: flash
flash: build/pid-demonstrator.bin ## Flash firmware to device
	bash -c '$(IDF) && idf.py -p $(PORT) flash'

.PHONY: monitor
monitor: ## Serial monitor (Ctrl+] to exit)
	bash -c '$(IDF) && idf.py -p $(PORT) monitor'

.PHONY: clean
clean: ## Remove build artifacts
	bash -c '$(IDF) && idf.py fullclean'

.PHONY: help
help: ## Show this help
	@grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*?## "}; {printf "  %-16s %s\n", $$1, $$2}'
