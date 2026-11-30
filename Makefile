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

.PHONY: all clean size qemu test-unit

all: $(ELF) $(BIN) size

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: firmware/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(ELF): $(OBJS) linker.ld
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $(OBJS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(UNIT_BIN): host/unit_tests.cpp firmware/cobs.hpp firmware/crc16.hpp firmware/ring_buffer.hpp firmware/protocol.hpp firmware/failsafe_fsm.hpp | $(BUILD_DIR)
	$(HOST_CXX) $(HOST_FLAGS) $< -o $@

test-unit: $(UNIT_BIN)
	./$(UNIT_BIN)

size: $(ELF)
	$(SIZE) -A $<
	$(SIZE) -B $<

qemu: $(ELF)
	$(QEMU) -M lm3s6965evb -kernel $(ELF) -nographic -monitor none -serial stdio

clean:
	rm -rf $(BUILD_DIR)
