// A minimal self-checking test helper: every failed expectation is printed
// and counted, and main() returns non-zero if any failed.
#ifndef TESTS_CHECK_H
#define TESTS_CHECK_H

#include <iostream>

class Checker {
  public:
    void operator()(bool ok, const char *what) {
        if (!ok) {
            std::cerr << "FAIL: " << what << '\n';
            ++m_failures;
        }
    }
    int failures() const { return m_failures; }

  private:
    int m_failures = 0;
};

#endif
