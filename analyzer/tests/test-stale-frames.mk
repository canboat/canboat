# (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

.PHONY: test-stale-frames
tests: test-stale-frames
test-stale-frames:
	$(ANALYZER) < stale-frames.in > $(TEMPDIR)/stale-frames.out -json -nv -si -q -fixtime stale 2> $(TEMPDIR)/stale-frames.err
	diff $(TEMPDIR)/stale-frames.out stale-frames.out
	diff $(TEMPDIR)/stale-frames.err stale-frames.err
