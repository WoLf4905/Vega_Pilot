# ============================================================
# ARIES V3 - Bare-Metal Firmware Makefile
# Target: VEGA RISC-V (THEJAS32)
# Toolchain: Arduino VEGA GCC 13.2.0
# ============================================================

PROJECT ?= firmware

BUILD       ?= build
SRC_DIR      = src
STARTUP_DIR  = startup
INCLUDE_DIR  = include
LINKER_DIR   = linker
TEST_DIR     = tests/host

# Prefer the repository-local, checksum-pinned toolchain. A caller may still
# override TOOLCHAIN on the make command line.
LOCAL_TOOLCHAIN := $(CURDIR)/arduino/packages/vega/tools/riscv32-vega-elf-gcc/002/bin
USER_TOOLCHAIN  := $(HOME)/.arduino15/packages/vega/tools/riscv32-vega-elf-gcc/002/bin
TOOLCHAIN       ?= $(if $(wildcard $(LOCAL_TOOLCHAIN)/riscv32-vega-elf-gcc),$(LOCAL_TOOLCHAIN),$(USER_TOOLCHAIN))

CC      = $(TOOLCHAIN)/riscv32-vega-elf-gcc
AS      = $(TOOLCHAIN)/riscv32-vega-elf-gcc
OBJCOPY = $(TOOLCHAIN)/riscv32-vega-elf-objcopy
OBJDUMP = $(TOOLCHAIN)/riscv32-vega-elf-objdump
SIZE    = $(TOOLCHAIN)/riscv32-vega-elf-size
NM      = $(TOOLCHAIN)/riscv32-vega-elf-nm
READELF = $(TOOLCHAIN)/riscv32-vega-elf-readelf

HOST_CC ?= cc
PYTHON  ?= python3

ARCH = rv32i_zicsr
ABI  = ilp32

LINKER = $(LINKER_DIR)/link1.lds

ELF = $(BUILD)/$(PROJECT).elf
BIN = $(BUILD)/$(PROJECT).bin
MAP = $(BUILD)/$(PROJECT).map

C_SOURCES   = $(wildcard $(SRC_DIR)/*.c)
ASM_SOURCES = $(wildcard $(STARTUP_DIR)/*.S)

C_OBJECTS   = $(patsubst $(SRC_DIR)/%.c,$(BUILD)/%.o,$(C_SOURCES))
ASM_OBJECTS = $(patsubst $(STARTUP_DIR)/%.S,$(BUILD)/%.o,$(ASM_SOURCES))
OBJECTS     = $(ASM_OBJECTS) $(C_OBJECTS)
DEPS        = $(OBJECTS:.o=.d)

OPTIMIZATION ?= -Os

# Serial role mapping. Defaults match the current bring-up harness; override
# on the command line to test the final airframe mapping without editing files.
GPS_UART ?= UART_1
TELEMETRY_UART ?= UART_2
MAVLINK_UART ?= UART_0
MAVLINK_BAUD ?= 115200

CPPFLAGS = \
	-I$(INCLUDE_DIR) \
	-isystem lib/mavlink \
	-include sys/cdefs.h \
	-DBOARD_GPS_UART=$(GPS_UART) \
	-DBOARD_TELEMETRY_UART=$(TELEMETRY_UART) \
	-DBOARD_MAVLINK_UART=$(MAVLINK_UART) \
	-DBOARD_MAVLINK_BAUD=$(MAVLINK_BAUD)

ASCPPFLAGS = \
	-I$(INCLUDE_DIR) \
	-isystem lib/mavlink

CFLAGS = \
	$(OPTIMIZATION) \
	-std=c11 \
	-march=$(ARCH) \
	-mabi=$(ABI) \
	-ffunction-sections \
	-fdata-sections \
	-ffreestanding \
	-fno-common \
	-fstack-usage \
	-MMD -MP \
	-Wall \
	-Wextra \
	-Werror \
	-Wshadow \
	-Wstrict-prototypes \
	-Wmissing-prototypes \
	-g3

ASFLAGS = \
	-march=$(ARCH) \
	-mabi=$(ABI) \
	-MMD -MP \
	-g3

LDFLAGS = \
	-march=$(ARCH) \
	-mabi=$(ABI) \
	-T $(LINKER) \
	-nostartfiles \
	-nostdlib \
	-Wl,--gc-sections \
	-Wl,--fatal-warnings \
	-Wl,-Map=$(MAP) \
	-Wl,--cref

LDLIBS = \
	-Wl,--start-group \
	-lm \
	-lc \
	-lgloss \
	-lgcc \
	-Wl,--end-group

HOST_BUILD = $(BUILD)/host
HOST_CFLAGS = \
	-std=c11 \
	-O2 \
	-g3 \
	-Wall \
	-Wextra \
	-Werror \
	-Wshadow \
	-Wstrict-prototypes \
	-Wmissing-prototypes \
	-I$(INCLUDE_DIR) \
	-isystem lib/mavlink

HOST_RING_TEST    = $(HOST_BUILD)/test_ring_buffer
HOST_MAVLINK_TEST = $(HOST_BUILD)/test_mavlink_protocol
HOST_TRANSPORT_TEST = $(HOST_BUILD)/test_mavlink_transport
HOST_SERIAL_TEST  = $(HOST_BUILD)/test_serial_port
HOST_UBX_TEST     = $(HOST_BUILD)/test_ubx_protocol
HOST_GPS_TEST     = $(HOST_BUILD)/test_gps_service
HOST_I2C_TEST     = $(HOST_BUILD)/test_i2c
HOST_TESTS        = $(HOST_RING_TEST) $(HOST_MAVLINK_TEST) \
	$(HOST_TRANSPORT_TEST) $(HOST_SERIAL_TEST) $(HOST_UBX_TEST) \
	$(HOST_GPS_TEST) $(HOST_I2C_TEST)

UART_LOOPBACK_OBJECT = $(BUILD)/test_uart_loopback_main.o
UART_LOOPBACK_ELF    = $(BUILD)/uart_loopback.elf
UART_LOOPBACK_BIN    = $(BUILD)/uart_loopback.bin
UART_LOOPBACK_MAP    = $(BUILD)/uart_loopback.map

MAVLINK_POLL_OBJECT = $(BUILD)/test_mavlink_polling_main.o
MAVLINK_POLL_ELF    = $(BUILD)/mavlink_polling_test.elf
MAVLINK_POLL_BIN    = $(BUILD)/mavlink_polling_test.bin
MAVLINK_POLL_MAP    = $(BUILD)/mavlink_polling_test.map

SERIAL_LOOPBACK_OBJECT = $(BUILD)/test_serial_loopback_main.o
SERIAL_LOOPBACK_ELF    = $(BUILD)/serial_loopback.elf
SERIAL_LOOPBACK_BIN    = $(BUILD)/serial_loopback.bin
SERIAL_LOOPBACK_MAP    = $(BUILD)/serial_loopback.map

I2C_SCAN_OBJECT = $(BUILD)/test_i2c_scan_main.o
I2C_SCAN_ELF    = $(BUILD)/i2c_scan.elf
I2C_SCAN_BIN    = $(BUILD)/i2c_scan.bin
I2C_SCAN_MAP    = $(BUILD)/i2c_scan.map

UART1_LOOP_OBJECT = $(BUILD)/test_uart1_loopback_main.o
UART1_LOOP_ELF    = $(BUILD)/uart1_loopback.elf
UART1_LOOP_BIN    = $(BUILD)/uart1_loopback.bin
UART1_LOOP_MAP    = $(BUILD)/uart1_loopback.map

PORT ?= /dev/ttyUSB0
VEGA_FLASHER_DIR = $(CURDIR)/arduino/packages/vega/tools/vegaflasher/002
VEGA_XMODEM_DIR  = $(CURDIR)/arduino/packages/vega/tools/vegaxmodem/002
VEGA_FLASHER     = $(VEGA_FLASHER_DIR)/xmodemflasher
VEGA_FLASH_RESET = $(VEGA_FLASHER_DIR)/reset
VEGA_XMODEM      = $(VEGA_XMODEM_DIR)/xmodem_transfer
VEGA_UART_RESET  = $(VEGA_XMODEM_DIR)/reset

.PHONY: all check-tools clean flash flash-vega flash-xmodem size \
	disassemble symbols readelf test test-sanitize test-python uart-loopback \
	mavlink-polling-test serial-loopback i2c-scan gps-uart2 uart1-loopback \
	telemetry-uart2

all: check-tools $(ELF) $(BIN)

check-tools:
	@test -x "$(CC)" || { echo "Missing VEGA compiler: $(CC)" >&2; exit 1; }
	@test -x "$(OBJCOPY)" || { echo "Missing VEGA objcopy: $(OBJCOPY)" >&2; exit 1; }

$(BUILD) $(HOST_BUILD):
	mkdir -p $@

$(BUILD)/%.o: $(SRC_DIR)/%.c | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: $(STARTUP_DIR)/%.S | $(BUILD)
	$(AS) $(ASCPPFLAGS) $(ASFLAGS) -c $< -o $@

$(UART_LOOPBACK_OBJECT): tests/target/uart_loopback_main.c include/uart.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(MAVLINK_POLL_OBJECT): tests/target/mavlink_polling_main.c include/mavlink_protocol.h include/mavlink_transport.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(SERIAL_LOOPBACK_OBJECT): tests/target/serial_loopback_main.c include/serial_port.h include/board_config.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(I2C_SCAN_OBJECT): tests/target/i2c_scan_main.c include/i2c.h include/mavlink_protocol.h include/mavlink_transport.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(UART1_LOOP_OBJECT): tests/target/uart1_loopback_main.c include/uart.h include/mavlink_protocol.h include/mavlink_transport.h | $(BUILD)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJECTS) $(LINKER) | $(BUILD)
	$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@
	$(SIZE) -B $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

$(UART_LOOPBACK_ELF): $(BUILD)/start.o $(BUILD)/uart.o $(UART_LOOPBACK_OBJECT) $(LINKER) | $(BUILD)
	$(CC) $(subst $(MAP),$(UART_LOOPBACK_MAP),$(LDFLAGS)) $(BUILD)/start.o $(BUILD)/uart.o $(UART_LOOPBACK_OBJECT) $(LDLIBS) -o $@
	$(SIZE) -B $@

$(UART_LOOPBACK_BIN): $(UART_LOOPBACK_ELF)
	$(OBJCOPY) -O binary $< $@

uart-loopback: check-tools $(UART_LOOPBACK_BIN)
	@echo "Built polling UART0 loopback image: $(UART_LOOPBACK_BIN)"

$(MAVLINK_POLL_ELF): $(BUILD)/interrupt_entry.o $(BUILD)/start.o \
		$(BUILD)/interrupt.o $(BUILD)/mavlink_protocol.o \
		$(BUILD)/mavlink_transport.o $(BUILD)/serial_port.o $(BUILD)/ring_buffer.o \
		$(BUILD)/uart.o $(MAVLINK_POLL_OBJECT) $(LINKER) | $(BUILD)
	$(CC) $(subst $(MAP),$(MAVLINK_POLL_MAP),$(LDFLAGS)) \
		$(BUILD)/interrupt_entry.o $(BUILD)/start.o $(BUILD)/interrupt.o \
		$(BUILD)/mavlink_protocol.o $(BUILD)/mavlink_transport.o \
		$(BUILD)/serial_port.o $(BUILD)/ring_buffer.o $(BUILD)/uart.o \
		$(MAVLINK_POLL_OBJECT) \
		$(LDLIBS) -o $@
	$(SIZE) -B $@

$(MAVLINK_POLL_BIN): $(MAVLINK_POLL_ELF)
	$(OBJCOPY) -O binary $< $@

mavlink-polling-test: check-tools $(MAVLINK_POLL_BIN)
	@echo "Built Timer0-independent MAVLink diagnostic image: $(MAVLINK_POLL_BIN)"

$(SERIAL_LOOPBACK_ELF): $(BUILD)/start.o $(BUILD)/serial_port.o \
		$(BUILD)/ring_buffer.o $(BUILD)/uart.o $(SERIAL_LOOPBACK_OBJECT) \
		$(LINKER) | $(BUILD)
	$(CC) $(subst $(MAP),$(SERIAL_LOOPBACK_MAP),$(LDFLAGS)) \
		$(BUILD)/start.o $(BUILD)/serial_port.o $(BUILD)/ring_buffer.o \
		$(BUILD)/uart.o $(SERIAL_LOOPBACK_OBJECT) $(LDLIBS) -o $@
	$(SIZE) -B $@

$(SERIAL_LOOPBACK_BIN): $(SERIAL_LOOPBACK_ELF)
	$(OBJCOPY) -O binary $< $@

serial-loopback: check-tools $(SERIAL_LOOPBACK_BIN)
	@echo "Built three-port serial echo image: $(SERIAL_LOOPBACK_BIN)"

$(I2C_SCAN_ELF): $(BUILD)/interrupt_entry.o $(BUILD)/start.o \
		$(BUILD)/interrupt.o $(BUILD)/timebase.o $(BUILD)/i2c.o \
		$(BUILD)/i2c_hw.o $(BUILD)/mavlink_protocol.o \
		$(BUILD)/mavlink_transport.o $(BUILD)/serial_port.o \
		$(BUILD)/ring_buffer.o $(BUILD)/uart.o $(I2C_SCAN_OBJECT) \
		$(LINKER) | $(BUILD)
	$(CC) $(subst $(MAP),$(I2C_SCAN_MAP),$(LDFLAGS)) \
		$(BUILD)/interrupt_entry.o $(BUILD)/start.o $(BUILD)/interrupt.o \
		$(BUILD)/timebase.o $(BUILD)/i2c.o $(BUILD)/i2c_hw.o \
		$(BUILD)/mavlink_protocol.o $(BUILD)/mavlink_transport.o \
		$(BUILD)/serial_port.o $(BUILD)/ring_buffer.o $(BUILD)/uart.o \
		$(I2C_SCAN_OBJECT) $(LDLIBS) -o $@
	$(SIZE) -B $@

$(I2C_SCAN_BIN): $(I2C_SCAN_ELF)
	$(OBJCOPY) -O binary $< $@

i2c-scan: check-tools $(I2C_SCAN_BIN)
	@echo "Built I2C bus scanner image: $(I2C_SCAN_BIN)"

$(UART1_LOOP_ELF): $(BUILD)/interrupt_entry.o $(BUILD)/start.o \
		$(BUILD)/interrupt.o $(BUILD)/timebase.o $(BUILD)/mavlink_protocol.o \
		$(BUILD)/mavlink_transport.o $(BUILD)/serial_port.o \
		$(BUILD)/ring_buffer.o $(BUILD)/uart.o $(UART1_LOOP_OBJECT) \
		$(LINKER) | $(BUILD)
	$(CC) $(subst $(MAP),$(UART1_LOOP_MAP),$(LDFLAGS)) \
		$(BUILD)/interrupt_entry.o $(BUILD)/start.o $(BUILD)/interrupt.o \
		$(BUILD)/timebase.o $(BUILD)/mavlink_protocol.o \
		$(BUILD)/mavlink_transport.o $(BUILD)/serial_port.o \
		$(BUILD)/ring_buffer.o $(BUILD)/uart.o $(UART1_LOOP_OBJECT) \
		$(LDLIBS) -o $@
	$(SIZE) -B $@

$(UART1_LOOP_BIN): $(UART1_LOOP_ELF)
	$(OBJCOPY) -O binary $< $@

uart1-loopback: check-tools $(UART1_LOOP_BIN)
	@echo "Built UART1 jumper-loopback image: $(UART1_LOOP_BIN)"

# Diagnostic build for the final airframe mapping. The default firmware keeps
# GPS on UART1; this image moves it to UART2 without editing board_config.h.
gps-uart2:
	$(MAKE) BUILD=build/gps_uart2 PROJECT=firmware_gps_uart2 \
		GPS_UART=UART_2 TELEMETRY_UART=UART_1
	@echo "Built UART2 GPS image: build/gps_uart2/firmware_gps_uart2.bin"

# Bring-up image with the SiK telemetry radio on UART2 at 57600. GPS stays on
# UART1, so the telemetry link carries HEARTBEAT, GPS_RAW_INT, and diagnostics.
telemetry-uart2:
	$(MAKE) BUILD=build/telemetry_uart2 PROJECT=firmware_telemetry_uart2 \
		MAVLINK_UART=UART_2 MAVLINK_BAUD=57600
	@echo "Built UART2 telemetry image: build/telemetry_uart2/firmware_telemetry_uart2.bin"

size: $(ELF)
	$(SIZE) -B $(ELF)

disassemble: $(ELF)
	$(OBJDUMP) -d $(ELF)

symbols: $(ELF)
	$(NM) $(ELF)

readelf: $(ELF)
	$(READELF) -lW -SW $(ELF)

# Deliberately fail rather than pretending that flashing happened. Select the
# method explicitly because it depends on the ARIES boot-select configuration.
flash:
	@echo "No default flash method is selected." >&2
	@echo "Use 'make flash-vega PORT=/dev/ttyUSB0' or 'make flash-xmodem PORT=/dev/ttyUSB0'." >&2
	@false

flash-vega: $(BIN)
	@test -c "$(PORT)" || { echo "Serial device not found: $(PORT)" >&2; exit 1; }
	@test -x "$(VEGA_FLASHER)" || { echo "Flasher not executable: $(VEGA_FLASHER)" >&2; exit 1; }
	@test -x "$(VEGA_FLASH_RESET)" || { echo "Reset helper not executable: $(VEGA_FLASH_RESET)" >&2; exit 1; }
	$(VEGA_FLASH_RESET)
	$(VEGA_FLASHER) "$(PORT)" "$(BIN)"

flash-xmodem: $(BIN)
	@test -c "$(PORT)" || { echo "Serial device not found: $(PORT)" >&2; exit 1; }
	@test -x "$(VEGA_XMODEM)" || { echo "XMODEM tool not executable: $(VEGA_XMODEM)" >&2; exit 1; }
	@test -x "$(VEGA_UART_RESET)" || { echo "Reset helper not executable: $(VEGA_UART_RESET)" >&2; exit 1; }
	$(VEGA_UART_RESET)
	$(VEGA_XMODEM) "$(PORT)" "$(BIN)"

$(HOST_RING_TEST): $(TEST_DIR)/test_ring_buffer.c src/ring_buffer.c include/ring_buffer.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/ring_buffer.c $(TEST_DIR)/test_ring_buffer.c -o $@

$(HOST_MAVLINK_TEST): $(TEST_DIR)/test_mavlink_protocol.c src/mavlink_protocol.c include/mavlink_protocol.h include/mavlink_transport.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/mavlink_protocol.c $(TEST_DIR)/test_mavlink_protocol.c -o $@

$(HOST_TRANSPORT_TEST): $(TEST_DIR)/test_mavlink_transport.c src/mavlink_transport.c src/serial_port.c src/ring_buffer.c include/mavlink_transport.h include/serial_port.h include/ring_buffer.h include/uart.h include/interrupt.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/ring_buffer.c src/serial_port.c src/mavlink_transport.c $(TEST_DIR)/test_mavlink_transport.c -o $@

$(HOST_SERIAL_TEST): $(TEST_DIR)/test_serial_port.c src/serial_port.c src/ring_buffer.c include/serial_port.h include/ring_buffer.h include/uart.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/ring_buffer.c src/serial_port.c $(TEST_DIR)/test_serial_port.c -o $@

$(HOST_UBX_TEST): $(TEST_DIR)/test_ubx_protocol.c src/ubx_protocol.c include/ubx_protocol.h include/layer1/gps_sample.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/ubx_protocol.c $(TEST_DIR)/test_ubx_protocol.c -o $@

$(HOST_GPS_TEST): $(TEST_DIR)/test_gps_service.c src/gps_service.c src/ubx_protocol.c include/gps_service.h include/ubx_protocol.h include/serial_port.h include/board_config.h include/layer1/gps_sample.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/ubx_protocol.c src/gps_service.c $(TEST_DIR)/test_gps_service.c -o $@

$(HOST_I2C_TEST): $(TEST_DIR)/test_i2c.c src/i2c.c include/i2c.h include/i2c_hw.h include/timebase.h | $(HOST_BUILD)
	$(HOST_CC) $(HOST_CFLAGS) src/i2c.c $(TEST_DIR)/test_i2c.c -o $@

test: $(HOST_TESTS) test-python
	$(HOST_RING_TEST)
	$(HOST_MAVLINK_TEST)
	$(HOST_TRANSPORT_TEST)
	$(HOST_SERIAL_TEST)
	$(HOST_UBX_TEST)
	$(HOST_GPS_TEST)
	$(HOST_I2C_TEST)

test-sanitize:
	$(MAKE) BUILD="$(BUILD)/sanitize" \
		HOST_CFLAGS="$(HOST_CFLAGS) -fno-omit-frame-pointer -fsanitize=address,undefined" \
		test

test-python:
	$(PYTHON) -c 'import ast, pathlib; files=sorted(pathlib.Path("tools").glob("*.py")); [ast.parse(path.read_text(), filename=str(path)) for path in files]; print(f"Parsed {len(files)} Python tools")'

clean:
	@test -n "$(BUILD)" && test "$(BUILD)" != "/" && test "$(BUILD)" != "."
	rm -rf "$(BUILD)"

-include $(DEPS)
