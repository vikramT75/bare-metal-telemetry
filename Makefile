CXX       := arm-none-eabi-g++
HOST_CXX  := g++
SIZE      := arm-none-eabi-size
OBJCOPY   := arm-none-eabi-objcopy
QEMU      := qemu-system-arm

BUILD_DIR := build
ELF       := $(BUILD_DIR)/telemetry_fw.elf
BIN       := $(BUILD_DIR)/telemetry_fw.bin
MAP       := $(BUILD_DIR)/telemetry_fw.map
UNIT_BIN  := $(BUILD_DIR)/unit_tests
HARNESS   := $(BUILD_DIR)/fault_harness

CRC_BITWISE ?= 0

CXXFLAGS  := -std=c++17 -mcpu=cortex-m3 -mthumb -Os \
             -ffreestanding -nostdlib -fno-exceptions -fno-rtti \
             -fno-threadsafe-statics -ffunction-sections -fdata-sections \
             -DTELEMETRY_CRC16_BITWISE=$(CRC_BITWISE) \
             -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion

HOST_FLAGS := -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion

LDFLAGS   := -T linker.ld -nostdlib -Wl,--gc-sections -Wl,-Map=$(MAP)

SRCS      := firmware/startup.cpp firmware/main.cpp
OBJS      := $(patsubst firmware/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))
SHARED_HDRS := firmware/cobs.hpp firmware/crc16.hpp firmware/failsafe_fsm.hpp \
               firmware/protocol.hpp firmware/ring_buffer.hpp

.PHONY: all clean size qemu test-unit test-harness test

all: $(ELF) $(BIN) $(HARNESS) size

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: firmware/%.cpp $(SHARED_HDRS) firmware/hal_lm3s6965.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(ELF): $(OBJS) linker.ld
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $(OBJS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(UNIT_BIN): host/unit_tests.cpp $(SHARED_HDRS) | $(BUILD_DIR)
	$(HOST_CXX) $(HOST_FLAGS) $< -o $@

$(HARNESS): host/fault_harness.cpp $(SHARED_HDRS) | $(BUILD_DIR)
	$(HOST_CXX) $(HOST_FLAGS) $< -o $@

test-unit: $(UNIT_BIN)
	./$(UNIT_BIN)

test-harness: $(ELF) $(HARNESS)
	./$(HARNESS) $(ELF)

test: test-unit test-harness

size: $(ELF)
	$(SIZE) -A $<
	$(SIZE) -B $<

qemu: $(ELF)
	$(QEMU) -M lm3s6965evb -kernel $(ELF) -nographic -monitor none -serial stdio

clean:
	rm -rf $(BUILD_DIR)
