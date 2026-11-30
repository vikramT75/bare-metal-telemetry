CXX       := arm-none-eabi-g++
SIZE      := arm-none-eabi-size
OBJCOPY   := arm-none-eabi-objcopy
QEMU      := qemu-system-arm

BUILD_DIR := build
ELF       := $(BUILD_DIR)/telemetry_fw.elf
BIN       := $(BUILD_DIR)/telemetry_fw.bin
MAP       := $(BUILD_DIR)/telemetry_fw.map

CXXFLAGS  := -std=c++17 -mcpu=cortex-m3 -mthumb -Os \
             -ffreestanding -nostdlib -fno-exceptions -fno-rtti \
             -fno-threadsafe-statics -ffunction-sections -fdata-sections \
             -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion

LDFLAGS   := -T linker.ld -nostdlib -Wl,--gc-sections -Wl,-Map=$(MAP)

SRCS      := firmware/startup.cpp firmware/main.cpp
OBJS      := $(patsubst firmware/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))

.PHONY: all clean size qemu

all: $(ELF) $(BIN) size

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: firmware/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(ELF): $(OBJS) linker.ld
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $(OBJS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

size: $(ELF)
	$(SIZE) -A $<
	$(SIZE) -B $<

qemu: $(ELF)
	$(QEMU) -M lm3s6965evb -kernel $(ELF) -nographic -serial stdio

clean:
	rm -rf $(BUILD_DIR)
