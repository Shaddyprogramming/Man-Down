// =============================================================================
//  equivalence_test.h  -  Board vs Python on the same 10 windows
// -----------------------------------------------------------------------------
//  Mandatory before any test with people. Build env bratara_equiv: at boot the
//  board runs model::run() on the windows from test_windows.h and compares the
//  int8 fall output with Python's. Pass = every window within +-1 LSB
//  (~ +-0.01 probability). A mismatch means preprocessing (units, axis order,
//  normalisation), not the model.
// =============================================================================
#pragma once

namespace equivalence {

// Returns true when every window matches. Prints a table on Serial.
bool run();

}  // namespace equivalence
