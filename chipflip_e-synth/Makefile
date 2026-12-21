CC      ?= cc
CFLAGS  ?= -O2 -std=c11 -Wall -Wextra
LDFLAGS ?=
LDLIBS  := -lm -lpthread

# Audio backends are optional. SDL2 abstracts PulseAudio/PipeWire/JACK/ALSA;
# raw ALSA is the fallback. With neither, the engine runs on a silent clock
# and can still export WAV files.
ifeq ($(shell pkg-config --exists sdl2 2>/dev/null && echo yes),yes)
CFLAGS += -DHAVE_SDL $(shell pkg-config --cflags sdl2)
LDLIBS += $(shell pkg-config --libs sdl2)
endif
ifeq ($(shell pkg-config --exists alsa 2>/dev/null && echo yes),yes)
CFLAGS += -DHAVE_ALSA $(shell pkg-config --cflags alsa)
LDLIBS += $(shell pkg-config --libs alsa)
endif

BIN := chipflip-esynth

all: $(BIN)

$(BIN): chipflip.c
	$(CC) $(CFLAGS) -o $@ chipflip.c $(LDFLAGS) $(LDLIBS)

install: $(BIN)
	install -Dm755 $(BIN) $(DESTDIR)/usr/bin/$(BIN)

clean:
	rm -f $(BIN)

.PHONY: all install clean
