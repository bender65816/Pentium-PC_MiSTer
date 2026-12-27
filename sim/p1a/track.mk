# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Per-track simulation hook included by sim/Makefile.

.PHONY: test-p1a test-p1a-std test-p1a-dos
test-p1a:
	$(MAKE) -C p1a test

test-p1a-std:
	$(MAKE) -C p1a test-std

test-p1a-dos:
	$(MAKE) -C p1a test-dos
