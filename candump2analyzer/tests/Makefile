#
# (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.
#
# This file is part of CANboat.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

PLATFORM?=$(shell uname | tr '[A-Z]' '[a-z]')-$(shell uname -m)
TARGETDIR=../../rel/$(PLATFORM)
CANDUMP2ANALYZER=$(TARGETDIR)/candump2analyzer
TEMPDIR=/tmp

.PHONY: test-pcan-view test-angstrom test-bad-length test-timed tests all

all:	tests

#
# This tests that candump2analyzer converts the PCAN-View v1.1 trace format
# (FMT_6) to the analyzer's PLAIN input format, including absolute timestamps
# derived from the ;$STARTTIME= header. See issue #250.
#
test-pcan-view:
	$(CANDUMP2ANALYZER) pcan-view.in > $(TEMPDIR)/pcan-view.out 2> $(TEMPDIR)/pcan-view.err
	diff $(TEMPDIR)/pcan-view.out pcan-view.out

tests:	test-pcan-view test-angstrom test-bad-length test-timed

#
# The Angstrom candump style ("<0x18eeff01> [8] 05 a0 ..."), FMT_1. Its lines
# carry no time, so candump2analyzer stamps them with the wall clock; compare
# everything after the timestamp column. The Rust candump reader is checked
# against the same pair (crates/canboat/tests/convert_formats.rs, #998).
#
test-angstrom:
	$(CANDUMP2ANALYZER) angstrom.in | cut -d, -f2- > $(TEMPDIR)/angstrom.out 2> $(TEMPDIR)/angstrom.err
	diff $(TEMPDIR)/angstrom.out angstrom.out

#
# Angstrom and Debian lines whose bytes do not match their [len] (cut short,
# or more than 8) are skipped with a message, not padded or passed on (#998).
# The Rust candump reader is checked against the same files.
#
test-bad-length:
	for f in angstrom-bad-length debian-bad-length; do \
	  $(CANDUMP2ANALYZER) $$f.in 2> $(TEMPDIR)/$$f.err | cut -d, -f2- > $(TEMPDIR)/$$f.out || exit 1; \
	  diff $(TEMPDIR)/$$f.out $$f.out || exit 1; \
	  diff $(TEMPDIR)/$$f.err $$f.err || exit 1; \
	done

#
# The pretty (Debian) style after the timestamp `candump -t` puts in front of
# it: epoch seconds (-ta), a local date and time (-tA), seconds since the
# previous or first frame (-td, -tz), FMT_7 (#1187). -tA is local time, read
# in the zone TZ names (Amsterdam: UTC+1 in November). The frames are checked
# against <name>.out, as the Rust candump reader is
# (crates/canboat/tests/convert_formats.rs), the timestamps against <name>.ts.
#
test-timed:
	for f in candump-t-epoch candump-t-date candump-t-relative; do \
	  TZ=Europe/Amsterdam $(CANDUMP2ANALYZER) $$f.in > $(TEMPDIR)/$$f.full 2> $(TEMPDIR)/$$f.err || exit 1; \
	  cut -d, -f2- $(TEMPDIR)/$$f.full | diff - $$f.out || exit 1; \
	  cut -d, -f1 $(TEMPDIR)/$$f.full | diff - $$f.ts || exit 1; \
	done

#
# An error frame (candump -e, or pcap2candump.py from a capture made with
# error reporting) keeps CAN_ERR_FLAG in its identifier. It is controller
# state, not NMEA 2000 data, and is skipped, as the Rust readers skip it;
# the data frame after it still comes through.
#
tests: test-error-frames

test-error-frames:
	printf '(1.000000) can0 20000004#0004000000000000\n(1.000100) can0 20000880#0000000000000000\n(1.000200) can0 09F119CC#FF765ACBF7FA04FF\n' \
	  | $(CANDUMP2ANALYZER) | cut -d, -f2- > $(TEMPDIR)/error-frames.out
	printf '2,127257,204,255,8,ff,76,5a,cb,f7,fa,04,ff\n' | diff - $(TEMPDIR)/error-frames.out
	printf ' (1700000000.000000)  can0  20000004   [8]  00 04 00 00 00 00 00 00   ERRORFRAME\n (1700000000.000100)  can0  09F119CC   [8]  FF 76 5A CB F7 FA 04 FF\n' \
	  | $(CANDUMP2ANALYZER) 2> $(TEMPDIR)/error-frames-pretty.err | cut -d, -f2- > $(TEMPDIR)/error-frames-pretty.out
	printf '2,127257,204,255,8,ff,76,5a,cb,f7,fa,04,ff\n' | diff - $(TEMPDIR)/error-frames-pretty.out
	test ! -s $(TEMPDIR)/error-frames-pretty.err

tests: test-navico-first

test-navico-first:
	python3 test_navico_first.py $(CANDUMP2ANALYZER)
