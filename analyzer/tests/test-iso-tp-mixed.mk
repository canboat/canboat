# (C) 2009-2026, Kees Verruijt, Harlingen, The Netherlands.

.PHONY: test-iso-tp-mixed
tests: test-iso-tp-mixed
test-iso-tp-mixed:
	$(ANALYZER) -json -nv -si -q -fixtime tp-mixed < iso-tp-mixed-test.in > $(TEMPDIR)/iso-tp-mixed-test.out 2> $(TEMPDIR)/iso-tp-mixed-test.err
	python3 ../validate-json.py --line-by-line $(TEMPDIR)/iso-tp-mixed-test.out
	diff $(TEMPDIR)/iso-tp-mixed-test.out iso-tp-mixed-test.out
	diff $(TEMPDIR)/iso-tp-mixed-test.err iso-tp-mixed-test.err
