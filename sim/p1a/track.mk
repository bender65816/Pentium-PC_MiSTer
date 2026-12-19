# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
#
# Per-track simulation hook included by sim/Makefile.

.PHONY: test-p1a
test-p1a:
	$(MAKE) -C p1a test
