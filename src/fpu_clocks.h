// yac68k: execution times of the MC68881 (tables of section 8 of the MC68881/MC68882 User's Manual, UM)
//
// Only what the FPU does by itself: conversion of the operand, calculation and rounding. The time for the transfer of
// commands and operands depends on the bus and the CPU.
#pragma once
#include "fpu_arith.h"

namespace m68k {
namespace fpu {

enum OperandType { kNumberOperand, kZeroOperand, kInfinityOperand, kNanOperand };

struct Operand {
    OperandType type;
    bool negative;
    bool normalized; // of a number: false for a denormalized or unnormalized one
    // Of a number: too small for a normalized one in its format. An unnormalized number becomes either a normalized or
    // a denormalized one with the conversion of the operand (UM 3.2.2).
    bool denormalized;
    bool signaling; // of a NAN
};

// An operand in extended precision, or the contents of an FP register
Operand classify(Extended x);
// The source operand of a command as it was in memory. A denormalized single or double is normalized in src already.
Operand classifySource(int format, const uint32_t data[3], Extended src);

// Conversion of the source operand to the internal format (Table 8-13). format: as in the command word, or
// kFromRegister. dst: for operations with two operands, else null.
const int kFromRegister = -1;
uint32_t inputClocks(int format, const Operand& src, const Operand* dst);
bool hasTwoOperands(int operation);

// Calculation and rounding (Tables 8-14, 8-15, 8-18, 8-19). operation: a valid code for bits 5-0 of the command word.
// c: with the exceptions of the operation.
uint32_t operationClocks(int operation, const Operand& dst, const Operand& source, Extended src, Extended result,
                         const Context& c);

// FMOVECR
uint32_t constantClocks(Precision precision);

// FMOVE to memory: conversion to the format of the destination (Tables 8-16, 8-17). c: with the exceptions.
uint32_t outputClocks(int format, Extended src, const Context& c);

// The longest time of all instructions: FMOVE.P to memory
const uint32_t kMaximumClocks = 1942;

// The MC68882 has a conversion unit besides the arithmetic unit. These are the clocks that the arithmetic unit needs,
// from the clocks of the MC68881 for the same instruction. The differences come from Table 8-3 less Table 8-2, see
// docs/fpu.md. Of an S, D or X operand or an FP register, the conversion is not included, but of L, W, B and P it is.
uint32_t arithmeticUnitClocks(int operation, int format, uint32_t clocks);
uint32_t arithmeticUnitConstantClocks(uint32_t clocks); // FMOVECR
uint32_t arithmeticUnitOutputClocks(int format, uint32_t clocks);
const uint32_t kMaximumClocks82 = kMaximumClocks + 4;
// Whether the source operand is one that the conversion unit moves without the arithmetic unit (UM Table 5-5)
bool isOrdinary(const Operand& src);

} // namespace fpu
} // namespace m68k
