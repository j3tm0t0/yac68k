// The parts of these tests that the core cannot pass yet, because it does not have the feature. A run without names
// leaves them out and says so. Whoever adds a feature removes its lines here; when the 68010 is finished, this list is
// empty. The expected values in the tests don't depend on it.
#pragma once

// The Bus has no cpuSpaceRead() and cpuSpaceWrite()
#define M68010_TEST_NO_CPU_SPACE

namespace m68010 {

// "clocks": the comparisons of clocks in the other groups. "x_test": all of that test. "x_test/testY": one group
const char* const kPending[] = {
    "clocks",
    "exception_test/testMoves",
    "exception_test/testMovesCpuSpaceFault", // also needs the format $8 frame
    "exception_test/testMovesCpuSpaceLong",
    "exception_test/testBreakpoint",
    "timing_test",
    "fault_test",
    "loop_test",
    nullptr, // no array of size 0 when the list is empty
};

} // namespace m68010
