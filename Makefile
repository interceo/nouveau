KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

.PHONY: all modules clean patches checkpatch

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(PWD)/drivers/gpu/drm/nouveau \
		CONFIG_DRM_NOUVEAU=m \
		CONFIG_DRM_NOUVEAU_BACKLIGHT=y \
		modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD)/drivers/gpu/drm/nouveau clean

patches:
	mkdir -p patches
	rm -f patches/000[1-9]-*.patch
	git format-patch --subject-prefix="RFC PATCH" -o patches \
		$$(git rev-list --max-parents=0 HEAD)..HEAD -- drivers/gpu/drm/nouveau

checkpatch:
	$(KDIR)/scripts/checkpatch.pl --no-tree --max-line-length=100 patches/000[1-9]-*.patch
