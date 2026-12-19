# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Per-track simulation hook included by sim/Makefile.

.PHONY: test-p2a
test-p2a:
	$(MAKE) -C p2a test
