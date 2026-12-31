all: all-deps realtime user
.PHONY: all all-deps install install-user install-realtime user realtime all-tests test

-include ../config.mk
-include $(MODINC)
include Makefile.clean

#CC=g++

RTEXTRA_LDFLAGS += -Wl,--whole-archive liblcecdevices.a -Wl,--no-whole-archive -L$(LIBDIR) -llinuxcnchal -lethercat -lrt -lpthread -ldl

# optional CUSE support (exposes serial terminals like EL6001/EL6021 as
# userspace character devices); enabled when libfuse3 >= 3.12 is available
# (fuse_session_custom_io() does not exist in older releases, e.g. the
# 3.10 in Debian bullseye)
FUSE3_OK ?= $(shell pkg-config --atleast-version=3.12 fuse3 2>/dev/null && echo yes)
ifeq ($(FUSE3_OK),yes)
FUSE3_CFLAGS ?= $(shell pkg-config --cflags fuse3)
FUSE3_LIBS ?= $(shell pkg-config --libs fuse3)
EXTRA_CFLAGS += -DLCEC_HAVE_CUSE $(FUSE3_CFLAGS)
RTEXTRA_LDFLAGS += $(FUSE3_LIBS)
endif

#EXTRA_CFLAGS += --std=c2x
EXTRA_CFLAGS += -Wall # Increase debugging level
#EXTRA_CFLAGS += -fanalyzer # Use GCC's static analyzer tool, doubles compile time

## targets
lcec-common-objs := lcec_devicelist.o lcec_ethercat.o lcec_pins.o lcec_lookup.o lcec_modparam.o lcec_malloc.o lcec_home_group.o
lcec-objs := lcec_main.o $(lcec-common-objs)
lcec-conf-srcs := lcec_conf.c $(wildcard lcec_conf_*.c)
lcec-conf-objs = $(subst .c,.o,$(lcec-conf-srcs))
device-srcs := $(wildcard devices/*.c)
device-objs := $(subst .c,.o,$(device-srcs))
all-srcs := $(wildcard *.c devices/*.c tests/*.c)
all-deps := $(all-srcs:.c=.d)
all-tests-srcs := $(wildcard tests/test_*.c)
all-tests := $(all-tests-srcs:.c=.bin)

## target-specific variables

# override EXTRA_CFLAGS for lcec_conf's .c files
$(lcec-conf-objs): EXTRA_CFLAGS := $(filter-out -Wframe-larger-than=%,$(EXTRA_CFLAGS))


## build rules

# Automatically generate .d dependency files.  Mostly from GNU Make's docs.
#
# GCC Flags used:
#
#   -MT foo: explicitly set the dependency target name to 'foo'.
#        Without this, the target for 'devices/lcec_generic.o' would just
#        be 'lcec_generic.o', which breaks the makefile.
#   -MM: generate dependencies, but ignore system .h files
#   -MP: add a dummy rule for each .h that will keep make from throwing
#        errors if headers are deleted without 'make clean'.
%.d: %.c
	@set -e; rm -f $@; \
	$(CC) -MT $(subst .d,.o,$@) -MM -MP $(EXTRA_CFLAGS) $< > $@.$$$$; \
	sed 's,\($*\)\.o[ :]*,\1.o $@ : ,g' < $@.$$$$ > $@; \
	rm -f $@.$$$$

include $(all-srcs:.c=.d)
all-deps: $(all-deps)


liblcecdevices.a: $(device-objs)
	@$(ECHO) Creating library $@
	@$(Q)ar rcs liblcecdevices.a $(device-objs)


# Rules for building RTAI.  Currently disabled, and needs updated to
# work.  Ping @scottlaird if you need this and can't get it to work.
#
#ifeq ($(BUILDSYS),kbuild)
#
# dirty workaround to get the RTAI directory
#RTAIINCDIR = $(subst /rtai.h,,$(firstword $(wildcard $(foreach i,$(subst -I,,$(filter -I%,$(RTFLAGS))), $(i)/rtai.h))))
#ifneq ($(RTAIINCDIR),)
#  RTAIDIR = $(realpath $(RTAIINCDIR)/..)
#endif
#
#realtime:
#	$(MAKE) EXTRA_CFLAGS="$(EXTRA_CFLAGS)" KBUILD_EXTRA_SYMBOLS="$(RTLIBDIR)/Module.symvers $(RTAIDIR)/modules/ethercat/Module.symvers" -C $(KERNELDIR) SUBDIRS=`pwd` CC=$(CC) V=0 modules
#
#else

# This throws a warning about ignoring the old recipe for the target.
install: install-user install-realtime
	true  # override 'install' from $(MODINC)

realtime: lcec.so cia402.so
user: lcec_conf lcec_devices lcec_configgen

# Run all tests (auto-generated above from tests/test_*.c).
test: $(all-tests)
	$(foreach var, $(all-tests), $(var);)

install-user: user
	mkdir -p $(DESTDIR)$(EMC2_HOME)/bin
	cp lcec_conf $(DESTDIR)$(EMC2_HOME)/bin/
	cp lcec_configgen $(DESTDIR)$(EMC2_HOME)/bin/

install-realtime: realtime
	mkdir -p $(DESTDIR)$(RTLIBDIR)/
	@if [ -f $(DESTDIR)$(RTLIBDIR)/cia402.so ] && ! cmp -s cia402.so $(DESTDIR)$(RTLIBDIR)/cia402.so; then \
	  echo "WARNING: overwriting existing $(DESTDIR)$(RTLIBDIR)/cia402.so that differs from the packaged build."; \
	  echo "  If this is a halcompile-installed copy of the old hal-cia402 component, back it up first."; \
	fi
	cp lcec.so cia402.so $(DESTDIR)$(RTLIBDIR)/

lcec.so: lcec_main.o $(lcec-common-objs) liblcecdevices.a
	$(ECHO) Linking $@
	ld -d -r -o $@.tmp lcec_main.o $(lcec-common-objs)
	objcopy -j .rtapi_export -O binary $@.tmp $@.sym
	(echo '{ global : '; tr -s '\0' < $@.sym | xargs -r0 printf '%s;\n' | grep .; echo 'local : * ; };') > $@.ver
#$(CC) -shared -Bsymbolic -Wl,--version-script,$@.ver -o $@ lcec_main.o $(lcec-comon-objs) -lm
	$(CC) -shared -Bsymbolic -Wl,--version-script,$@.ver -o $@ lcec_main.o $(lcec-common-objs) -lm $(RTEXTRA_LDFLAGS)
	chmod -x $@

# The cia402 HAL component is a standalone RTAPI module: no ethercat or
# device-library linkage (lcec_home_group.o knows neither), HAL symbols resolve via rtapi at load time.
cia402.so: cia402.o lcec_home_group.o
	$(ECHO) Linking $@
	ld -d -r -o $@.tmp cia402.o lcec_home_group.o
	objcopy -j .rtapi_export -O binary $@.tmp $@.sym
	(echo '{ global : '; tr -s '\0' < $@.sym | xargs -r0 printf '%s;\n' | grep .; echo 'local : * ; };') > $@.ver
	$(CC) -shared -Bsymbolic -Wl,--version-script,$@.ver -o $@ cia402.o lcec_home_group.o -lm
	chmod -x $@

lcec_conf: $(lcec-conf-objs) $(lcec-common-objs) liblcecdevices.a
	$(CC) -o $@ $(lcec-conf-objs) $(lcec-common-objs) -L$(LIBDIR) -llinuxcnchal -lexpat -Wl,--whole-archive liblcecdevices.a -Wl,--no-whole-archive -lethercat -lm -ldl $(FUSE3_LIBS) $(EXTRA_LDFLAGS)

lcec_devices: lcec_devices.o $(lcec-common-objs) liblcecdevices.a
	$(CC) -o $@ lcec_devices.o $(lcec-common-objs) -L$(LIBDIR) -llinuxcnchal -lexpat -Wl,--whole-archive liblcecdevices.a -Wl,--no-whole-archive -lethercat -lm -ldl $(FUSE3_LIBS) $(EXTRA_LDFLAGS)

lcec_configgen: lcec_configgen.o $(lcec-common-objs) liblcecdevices.a
	$(CC) -o $@ lcec_configgen.o $(lcec-common-objs) -L$(LIBDIR) -llinuxcnchal -lexpat -Wl,--whole-archive liblcecdevices.a -Wl,--no-whole-archive -lethercat -lm -ldl $(FUSE3_LIBS) $(EXTRA_LDFLAGS)

# Rule for compiling tests/*.bin files.  We're naming test excutables *.bin so we can use wildcards in .gitignore and `make clean` to match them.
tests/%.bin: tests/%.o $(lcec-common-objs) lcec_conf_util.o liblcecdevices.a
	$(CC) -o $@ $(subst .bin,.o,$@) $(lcec-common-objs) lcec_conf_util.o -L$(LIBDIR) -llinuxcnchal -lexpat -Wl,--whole-archive liblcecdevices.a -Wl,--no-whole-archive -lethercat -lm -ldl -lpthread $(FUSE3_LIBS) $(EXTRA_LDFLAGS)

