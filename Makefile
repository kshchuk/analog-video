BREW ?= $(shell brew --prefix 2>/dev/null || echo /opt/homebrew)
CFLAGS ?= -O2 -Wall -Wextra

all: uvcgrab avlat

uvcgrab: uvcgrab.c
	clang $(CFLAGS) $< -I$(BREW)/include/libusb-1.0 -L$(BREW)/lib -lusb-1.0 -o $@

avlat: avlat.swift
	swiftc -O $< -o $@

clean:
	rm -f uvcgrab avlat

.PHONY: all clean
