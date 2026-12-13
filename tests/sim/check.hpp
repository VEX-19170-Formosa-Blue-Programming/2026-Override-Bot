// Tiny assert framework shared by both harnesses.
#pragma once

#include <cstdarg>
#include <cstdio>

namespace check {
inline int failures = 0;
inline int passes = 0;

// CHECK(cond, "name", "detail fmt", ...) prints PASS/FAIL with the detail line.
inline bool expect(bool ok, const char *name, const char *fmt, ...) {
	std::printf("  [%s] %-52s ", ok ? "PASS" : "FAIL", name);
	va_list ap;
	va_start(ap, fmt);
	std::vprintf(fmt, ap);
	va_end(ap);
	std::printf("\n");
	(ok ? passes : failures)++;
	return ok;
}

// Informational probe: prints PASS/WARN but never fails the run.
inline int warnings = 0;
inline bool probe(bool ok, const char *name, const char *fmt, ...) {
	std::printf("  [%s] %-52s ", ok ? "PASS" : "WARN", name);
	va_list ap;
	va_start(ap, fmt);
	std::vprintf(fmt, ap);
	va_end(ap);
	std::printf("\n");
	if (!ok) ++warnings;
	return ok;
}

inline int summary(const char *suite) {
	std::printf("\n%s: %d passed, %d failed, %d warnings\n", suite, passes, failures, warnings);
	return failures == 0 ? 0 : 1;
}
}  // namespace check
