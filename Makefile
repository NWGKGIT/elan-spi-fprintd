BINARY := elan-spi-fprintd
PREFIX ?= /usr/local
BINDIR := $(PREFIX)/bin
GOFLAGS ?=

.PHONY: build test vet fmt clean install-bin install-system

build:
	CGO_ENABLED=0 go build $(GOFLAGS) -o bin/$(BINARY) ./cmd/elan-spi-fprintd

test:
	go test -v -race ./...

vet:
	go vet ./...

fmt:
	gofmt -s -w ./cmd ./internal

clean:
	rm -rf bin/

install-bin: build
	install -Dm755 bin/$(BINARY) $(DESTDIR)$(BINDIR)/$(BINARY)

install-system: install-bin
	install -Dm644 system/modprobe/elan-spidev.conf $(DESTDIR)/etc/modprobe.d/elan-spidev.conf
	install -Dm644 system/udev/99-elan-spi-fprintd.rules $(DESTDIR)/etc/udev/rules.d/99-elan-spi-fprintd.rules
	install -Dm644 system/dbus/net.reactivated.Fprint.conf $(DESTDIR)/etc/dbus-1/system.d/net.reactivated.Fprint.conf
	install -Dm644 system/systemd/elan-spi-fprintd.service $(DESTDIR)/etc/systemd/system/elan-spi-fprintd.service
	install -Dm755 system/systemd/elan-spi-fprintd-resume $(DESTDIR)/usr/lib/systemd/system-sleep/elan-spi-fprintd-resume
