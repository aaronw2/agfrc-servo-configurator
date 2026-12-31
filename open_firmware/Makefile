# Needs SDCC (openSUSE: sudo zypper install sdcc). Flags such as
# DEFS=-DON_LOST_SIGNAL=LOST_BRAKE override config.h.
OUT  ?= build
DEFS ?=
SDCC ?= sdcc
$(OUT)/servo.ihx: servo.c config.h board_v42.h
	mkdir -p $(OUT)
	$(SDCC) -mmcs51 --opt-code-size --code-loc 0x400 --code-size 0x1800 \
	  --iram-size 256 --xram-size 256 $(DEFS) $(SDCCFLAGS) -o $(OUT)/ servo.c
clean:
	rm -rf $(OUT)
.PHONY: clean
