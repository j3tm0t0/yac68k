// Semihosting output for the bare-metal test (startup.cpp)
#pragma once

void semihostPutc(char c);
void semihostPuts(const char* s);
[[noreturn]] void semihostExit(bool ok);
