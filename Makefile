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

CFLAGS  := -std=gnu99 -Wall -Wextra -Wno-unused-parameter -marm \
           -ffunction-sections -fdata-sections
LDFLAGS := -Wl,--gc-sections
LDLIBS  := -L$(NDLESS_SDK)/lib -lndls -lsyscalls -lm
ZEHNFLAGS := --name "FlightSim"

ifeq ($(DEBUG),1)
  CFLAGS += -O0 -g
else
  CFLAGS += -Os
endif

all: $(APP).tns

main.o: main.c
	$(CC) $(CFLAGS) -c $< -o $@

$(APP).elf: main.o
	$(LD) $^ -o $@ $(LDFLAGS) $(LDLIBS)

$(APP).tns: $(APP).elf
	$(GENZEHN) --input $< --output $@.zehn $(ZEHNFLAGS)
	$(MAKE_PRG) $@.zehn $@
	rm -f $@.zehn

clean:
	rm -f *.o $(APP).elf $(APP).tns $(APP).tns.zehn

.PHONY: all clean
