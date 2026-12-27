# The ctest m68060_equiv_test: PROGRAM has to say at the end that the hash of its programs is HASH, and to end with
# status 0. Neither alone is enough: the library under test could end the process early, or go wrong after the text.
execute_process(COMMAND "${PROGRAM}" -x "${HASH}" 0 1200 RESULT_VARIABLE status OUTPUT_VARIABLE text)
message("${text}")
if(NOT "${status}" STREQUAL "0" OR NOT "${text}" MATCHES "(^|\n)all: ${HASH}, PASS[\r\n]*$")
  message(FATAL_ERROR "m68060_equiv_test failed (exit status: ${status})")
endif()
