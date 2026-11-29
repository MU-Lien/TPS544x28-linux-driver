obj-m += tps544x28.o
KDIR ?= $(or $(wildcard /lib/modules/$(shell uname -r)/build),/usr/src/linux-headers-$(shell uname -r))
PWD := $(shell pwd)
all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules
clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
.PHONY: all clean
