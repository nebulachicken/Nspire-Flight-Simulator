# FlightSim v4 - TI-Nspire CX II / Ndless
# Requires the official Ndless SDK tool wrappers and support libraries.

APP       := flightsim
CC        := nspire-gcc
LD        := nspire-ld
GENZEHN   := genzehn
MAKE_PRG  := make-prg

# nspire-tools resolves the SDK root from the installed SDK wrapper directory.
NDLESS_SDK ?= $(shell nspire-tools path 2>/dev/null)
ifeq ($(strip $(NDLESS_SDK)),)
$(error Could not locate the Ndless SDK. Add ndless-sdk/bin to PATH or set NDLESS_SDK)
endif

# -O2 for speed (the renderer is the hot spot); build with DEBUG=1 for -O0 -g.
OPT     ?= -O2
CFLAGS  := -std=gnu99 -Wall -Wextra -Wno-unused-parameter -marm \
           -ffunction-sections -fdata-sections
LDFLAGS := -Wl,--gc-sections
LDLIBS  := -L$(NDLESS_SDK)/lib -lndls -lsyscalls -lm
ZEHNFLAGS := --name "FlightSim" --uses-lcd-blit true
OBJECTS := main.o earth.o atmosphere.o airports.o flight.o
ZLIB := $(NDLESS_SDK)/tools/zehn_loader/zlib/libz.a

ifeq ($(DEBUG),1)
  CFLAGS += -O0 -g
else
  CFLAGS += $(OPT)
endif

all: $(APP).tns

main.o: main.c earth.h atmosphere.h airports.h flight.h darkstar_mesh.h
	$(CC) $(CFLAGS) -c $< -o $@

atmosphere.o: atmosphere.c atmosphere.h earth.h
	$(CC) $(CFLAGS) -c $< -o $@

airports.o: airports.c airports.h
	$(CC) $(CFLAGS) -c $< -o $@

flight.o: flight.c flight.h earth.h
	$(CC) $(CFLAGS) -c $< -o $@

earth.o: earth.c earth.h atmosphere.h
	$(CC) $(CFLAGS) -I"$(NDLESS_SDK)/thirdparty/zlib" -c $< -o $@

$(ZLIB):
	$(MAKE) -C "$(NDLESS_SDK)/tools/zehn_loader" zlib/libz.a

# The Ndless linker includes libnspireio, which supplies the HUD's bitmap font.
# Build the SDK's bundled dependency on demand in a fresh checkout.
$(NDLESS_SDK)/lib/libnspireio.a:
	@test -d "$(NDLESS_SDK)/thirdparty/nspire-io" || { \
		echo "Ndless nspire-io submodule is missing; clone the SDK with --recurse-submodules"; \
		exit 1; \
	}
	$(MAKE) -C "$(NDLESS_SDK)/thirdparty" nspireio
	@test -f "$@" || { echo "Failed to build $@"; exit 1; }

$(APP).elf: $(OBJECTS) $(ZLIB) | $(NDLESS_SDK)/lib/libnspireio.a
	$(LD) $(OBJECTS) "$(ZLIB)" -o $@ $(LDFLAGS) $(LDLIBS)

$(APP).tns: $(APP).elf
	$(GENZEHN) --input $< --output $@.zehn $(ZEHNFLAGS)
	$(MAKE_PRG) $@.zehn $@
	rm -f $@.zehn

clean:
	rm -f *.o $(APP).elf $(APP).tns $(APP).tns.zehn

.PHONY: all clean
