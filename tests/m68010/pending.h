// The parts of these tests that the core cannot pass yet, because it does not have the feature. A run without names
// leaves them out and says so. Whoever adds a feature removes its lines here; when the 68010 is finished, this list is
// empty. The expected values in the tests don't depend on it.
#pragma once

namespace m68010 {

// "clocks": the comparisons of clocks in the other groups. "x_test": all of that test. "x_test/testY": one group
const char* const kPending[] = {
    "fault_test/testContinuation", // RTE of a format $8 frame (M9.7)
    "fault_test/testChangedFrame",
    "fault_test/testAddressError",
    "fault_test/testRteClocks",
    "fault_test/testVersion",
    "fault_test/testFrameNotReadable",
    "loop_test",
    nullptr, // no array of size 0 when the list is empty
};

} // namespace m68010
