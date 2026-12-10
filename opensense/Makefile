.POSIX:
# You may need to change the location of the ```TOOLCHAIN```
# Since i am using FreeBSD... and freebsd uses ```/usr/local```
TOOLCHAIN = /usr/local/OpenOrbis-PS4-Toolchain
CC  = clang
LD  = ld.lld
CFLAGS  = --target=x86_64-pc-freebsd12-elf -fPIC -mno-red-zone -funwind-tables \
          -fno-delete-null-pointer-checks -c -O2 -mtune=btver2 -Wall \
          -isysroot $(TOOLCHAIN) -isystem $(TOOLCHAIN)/include \
          -I. -D__PS4__ -D__ORBIS__
LDFLAGS = -m elf_x86_64 -pie --script $(TOOLCHAIN)/link.x \
          --eh-frame-hdr -L$(TOOLCHAIN)/lib
LIBS    = -lc -lkernel

OBJS  = main.o vpad.o syscalls.o kernel-patch.o ddebug.o dualsense.o syscalls_asm.o \
        kernel-patch_asm.o

TARGET  = opensense.elf

all: $(TARGET)

.PHONY: DEBUG debug capscan noout
DEBUG:
	$(MAKE) clean
	$(MAKE) CFLAGS="$(CFLAGS) -DDEBUG" all

debug: DEBUG

capscan:
	$(MAKE) clean
	$(MAKE) CFLAGS="$(CFLAGS) -DOS_CAPSCAN" all

noout:
	$(MAKE) clean
	$(MAKE) CFLAGS="$(CFLAGS) -DOS_DIAG_NO_OUTPUT" all

main.o: main.c opensense.h
	$(CC) $(CFLAGS) -o $@ main.c

vpad.o: vpad.c opensense.h
	$(CC) $(CFLAGS) -o $@ vpad.c

syscalls.o: syscalls.c opensense.h
	$(CC) $(CFLAGS) -o $@ syscalls.c

kernel-patch.o: kernel-patch.c opensense.h
	$(CC) $(CFLAGS) -o $@ kernel-patch.c

ddebug.o: ddebug.c opensense.h
	$(CC) $(CFLAGS) -o $@ ddebug.c

dualsense.o: dualsense.c opensense.h
	$(CC) $(CFLAGS) -o $@ dualsense.c

syscalls_asm.o: syscalls.S
	$(CC) $(CFLAGS) -o $@ syscalls.S

kernel-patch_asm.o: kernel-patch.S
	$(CC) $(CFLAGS) -o $@ kernel-patch.S

$(TARGET): $(OBJS)
	$(LD) $(LDFLAGS) -o $@ $(OBJS) $(LIBS)

clean:
	rm -f $(OBJS) $(TARGET)

# Change me
PS4_HOST = 192.168.0.58
# You don't need to change the ```PS4_PORT``` unlesss......???
PS4_PORT = 9090

# Thanks to: https://github.com/ps4-payload-dev/sdk/ for the idea of doing this
# Also don't touch this
send: $(TARGET)
	@echo "uploading $(TARGET) to $(PS4_HOST):$(PS4_PORT)"
	@{ printf 'POST / HTTP/1.1\r\nHost: $(PS4_HOST):$(PS4_PORT)\r\nContent-Length: %d\r\nContent-Type: application/octet-stream\r\nConnection: close\r\n\r\n' $$(wc -c < $(TARGET)) ; cat $(TARGET) ; } | socat -t 20 - TCP:$(PS4_HOST):$(PS4_PORT)
