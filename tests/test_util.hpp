#pragma once

#include <cstdlib>
#include <iostream>

#define REQUIRE(cond)                                                                         \
  do {                                                                                        \
    if (!(cond)) {                                                                            \
      std::cerr << "Assertion failed: " << #cond << " at " << __FILE__ << ":" << __LINE__     \
                << "\n";                                                                      \
      std::exit(1);                                                                           \
    }                                                                                         \
  } while (0)
