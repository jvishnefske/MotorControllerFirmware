// The in-tree CMSIS-DSP copy (signalProcessing/CMSIS-DSP), built for the
// host the way upstream builds it for its Python wrapper (__GNUC_PYTHON__:
// plain-C intrinsics from dsp/none.h). Each function is checked against
// the arithmetic its documentation gives.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>

#include "check.h"
#include "dsp/controller_functions.h"
#include "dsp/utils.h"

namespace {

constexpr float tolerance = 1e-5F;

bool near(float a, float b) { return std::fabs(a - b) <= tolerance; }

// ---- reference arithmetic for the SIMD intrinsics ----
int32_t lane16(uint32_t x, int hi) { return static_cast<int16_t>(hi != 0 ? x >> 16 : x & 0xffffU); }
int32_t lane8(uint32_t x, int n) { return static_cast<int8_t>((x >> (8 * n)) & 0xffU); }
int32_t sat(int64_t v, int bits) {
    const int64_t max = (int64_t{1} << (bits - 1)) - 1;
    const int64_t min = -max - 1;
    return static_cast<int32_t>(std::clamp(v, min, max));
}
uint32_t pack16(int32_t hi, int32_t lo) {
    return (static_cast<uint32_t>(hi) << 16) | (static_cast<uint32_t>(lo) & 0xffffU);
}
uint32_t pack8(const std::array<int32_t, 4> &b) {
    uint32_t r = 0;
    for (int n = 0; n < 4; n++) {
        r |= (static_cast<uint32_t>(b[static_cast<std::size_t>(n)]) & 0xffU) << (8 * n);
    }
    return r;
}

// Includes every lane at its largest, smallest, +1 and -1 so that each
// saturation goes both ways in every lane.
const std::array<uint32_t, 12> words{0x00000000U, 0x7fff7fffU, 0x80008000U, 0x00017fffU, 0x7f80017fU, 0xfffe0002U,
                                     0x12345678U, 0x89abcdefU, 0x7f7f7f7fU, 0x80808080U, 0x01010101U, 0xffffffffU};

void test_scalar_intrinsics(Checker &expect) {
    expect(__CLZ(0) == 32 && __CLZ(1) == 31 && __CLZ(0x80000000U) == 0 && __CLZ(0x00010000U) == 15, "CLZ");
    expect(__SSAT(200, 8) == 127 && __SSAT(-200, 8) == -128 && __SSAT(5, 8) == 5 && __SSAT(7, 0) == 7, "SSAT");
    expect(__USAT(300, 8) == 255 && __USAT(-3, 8) == 0 && __USAT(9, 8) == 9 && __USAT(-1, 32) == 0xffffffffU, "USAT");
    expect(__ROR(0x12345678U, 8) == 0x78123456U && __ROR(0x12345678U, 0) == 0x12345678U &&
               __ROR(0x12345678U, 32) == 0x12345678U,
           "ROR");
    expect(__QADD(0x7fffffff, 1) == 0x7fffffff && __QADD(-0x7fffffff - 1, -1) == -0x7fffffff - 1 && __QADD(2, 3) == 5,
           "QADD saturates");
    expect(__QSUB(-0x7fffffff - 1, 1) == -0x7fffffff - 1 && __QSUB(0x7fffffff, -1) == 0x7fffffff && __QSUB(5, 3) == 2,
           "QSUB saturates");
    expect(__SMMLA(0x40000000, 0x40000000, 1) == 0x10000001, "SMMLA adds the high word of the product");
}

void test_simd_intrinsics(Checker &expect) {
    bool ok8 = true;
    bool ok16 = true;
    bool okx = true;
    bool okmac = true;
    for (uint32_t x : words) {
        for (uint32_t y : words) {
            std::array<int32_t, 4> add{};
            std::array<int32_t, 4> sub{};
            for (int n = 0; n < 4; n++) {
                add[static_cast<std::size_t>(n)] = sat(int64_t{lane8(x, n)} + lane8(y, n), 8);
                sub[static_cast<std::size_t>(n)] = sat(int64_t{lane8(x, n)} - lane8(y, n), 8);
            }
            ok8 = ok8 && __QADD8(x, y) == pack8(add) && __QSUB8(x, y) == pack8(sub);

            const int32_t xl = lane16(x, 0);
            const int32_t xh = lane16(x, 1);
            const int32_t yl = lane16(y, 0);
            const int32_t yh = lane16(y, 1);
            ok16 = ok16 && __QADD16(x, y) == pack16(sat(xh + yh, 16), sat(xl + yl, 16)) &&
                   __QSUB16(x, y) == pack16(sat(xh - yh, 16), sat(xl - yl, 16)) &&
                   __SHADD16(x, y) == pack16((xh + yh) >> 1, (xl + yl) >> 1) &&
                   __SHSUB16(x, y) == pack16((xh - yh) >> 1, (xl - yl) >> 1);
            okx = okx && __QASX(x, y) == pack16(sat(xh + yl, 16), sat(xl - yh, 16)) &&
                  __SHASX(x, y) == pack16((xh + yl) >> 1, (xl - yh) >> 1) &&
                  __QSAX(x, y) == pack16(sat(xh - yl, 16), sat(xl + yh, 16)) &&
                  __SHSAX(x, y) == pack16((xh - yl) >> 1, (xl + yh) >> 1);
            // Products and sums in 64 bits, then wrapped to 32 as the
            // intrinsics do (0x8000 * 0x8000 twice overflows 32 bits).
            const int64_t ll = int64_t{xl} * yl;
            const int64_t hh = int64_t{xh} * yh;
            const int64_t lh = int64_t{xl} * yh;
            const int64_t hl = int64_t{xh} * yl;
            const auto w = [](int64_t v) { return static_cast<uint32_t>(static_cast<uint64_t>(v)); };
            const int64_t acc = 0x1000;
            const int64_t acc64 = int64_t{1} << 32;
            okmac = okmac && __SMUAD(x, y) == w(ll + hh) && __SMUSD(x, y) == w(ll - hh) &&
                    __SMUADX(x, y) == w(lh + hl) && __SMUSDX(x, y) == w(lh - hl) &&
                    __SMLAD(x, y, w(acc)) == w(ll + hh + acc) && __SMLADX(x, y, w(acc)) == w(lh + hl + acc) &&
                    __SMLSDX(x, y, w(acc)) == w(lh - hl + acc);
            // The plain-C SMLALD adds its two products in 32 bits before
            // widening, which overflows only when both are -32768 squared.
            if (!(x == 0x80008000U && y == 0x80008000U)) {
                okmac = okmac &&
                        __SMLALD(x, y, static_cast<uint64_t>(acc64)) == static_cast<uint64_t>(ll + hh + acc64) &&
                        __SMLALDX(x, y, static_cast<uint64_t>(acc64)) == static_cast<uint64_t>(lh + hl + acc64);
            }
        }
    }
    expect(ok8, "QADD8 and QSUB8 add and subtract bytes with saturation");
    expect(ok16, "QADD16, QSUB16, SHADD16 and SHSUB16 work on halfwords");
    expect(okx, "QASX, SHASX, QSAX and SHSAX exchange the halfwords of the second operand");
    expect(okmac, "the dual 16-bit multiplies and accumulates");
    expect(__SXTB16(0x80ff7f01U) == 0xffff0001U && __SXTB16(0x00800001U) == 0xff800001U,
           "SXTB16 sign-extends bytes 0 and 2");
}

void test_clipping(Checker &expect) {
    expect(clip_q63_to_q31(int64_t{1} << 40) == 0x7fffffff && clip_q63_to_q31(-(int64_t{1} << 40)) == -0x7fffffff - 1 &&
               clip_q63_to_q31(-5) == -5,
           "clip q63 to q31");
    expect(clip_q63_to_q15(int64_t{1} << 40) == 0x7fff && clip_q63_to_q15(-(int64_t{1} << 40)) == -0x8000 &&
               clip_q63_to_q15(int64_t{1234} << 15) == 1234,
           "clip q63 to q15 (shifted down by 15)");
    // As implemented, values that do not fit 24 bits saturate; others are
    // truncated to their low byte.
    expect(clip_q31_to_q7(1 << 25) == 127 && clip_q31_to_q7(-(1 << 25)) == -128 && clip_q31_to_q7(-7) == -7,
           "clip q31 to q7");
    expect(clip_q31_to_q15(100000) == 0x7fff && clip_q31_to_q15(-100000) == -0x8000 && clip_q31_to_q15(-7) == -7,
           "clip q31 to q15");
    expect(mult32x64(int64_t{1} << 32, 3) == 3, "mult32x64 keeps the product's high part");
}

// arm_recip_q31/q15 are always_inline: each call site gets its own copy, and
// gcov counts that copy's branches separately. Calling them from one place
// lets every input below exercise the same copy.
__attribute__((noinline)) uint32_t recip_q31(q31_t in, q31_t *dst, const q31_t *table) {
    return arm_recip_q31(in, dst, table);
}
__attribute__((noinline)) uint32_t recip_q15(q15_t in, q15_t *dst, const q15_t *table) {
    return arm_recip_q15(in, dst, table);
}

void test_division_helpers(Checker &expect) {
    int32_t normalized = 0;
    int32_t norm = 0;
    // The value is normalized * 2^-norm, with normalized below 2^31.
    arm_norm_64_to_32u(0x0000000100000000ULL, &normalized, &norm);
    expect(normalized == 0x40000000 && norm == -2, "norm of a value above 32 bits");
    arm_norm_64_to_32u(0x00000000000000ffULL, &normalized, &norm);
    expect(normalized == (0xff << 23) && norm == 23, "norm of a small value");
    arm_norm_64_to_32u(0x0000000080000000ULL, &normalized, &norm);
    expect(normalized == 0x40000000 && norm == -1, "norm of a value with bit 31 set");
    arm_norm_64_to_32u(0, &normalized, &norm);
    expect(normalized == 0 && norm == 0, "norm of zero");
    expect(arm_div_q63_to_q31(100, 7) == 14, "division of a small value (32-bit path)");
    expect(arm_div_q63_to_q31(-100, 7) == -14, "negative small value");
    expect(arm_div_q63_to_q31(int64_t{1} << 40, 1 << 12) == (1 << 28), "division of a large value (64-bit path)");
    expect(arm_div_q63_to_q31(-(int64_t{1} << 40), 1 << 12) == -(1 << 28), "negative large value");

    // A linear table good enough to check the Newton-Raphson refinement.
    std::array<q31_t, 64> table_q31{};
    std::array<q15_t, 64> table_q15{};
    for (std::size_t i = 0; i < table_q31.size(); i++) {
        const double x = 0.5 + static_cast<double>(i) / 128.0;
        // 1/x in 1.31 (1.15) with exponent 1, capped at the largest value.
        table_q31[i] = static_cast<q31_t>(std::fmin(std::ldexp(1.0 / x / 2.0, 31), 2147483647.0));
        table_q15[i] = static_cast<q15_t>(std::fmin(std::ldexp(1.0 / x / 2.0, 15), 32767.0));
    }
    q31_t r31 = 0;
    const uint32_t shift31 = recip_q31(0x40000000, &r31, table_q31.data()); // 0.5
    const double recip31 = std::ldexp(static_cast<double>(r31), static_cast<int>(shift31) - 31);
    expect(std::fabs(recip31 - 2.0) < 1e-3, "arm_recip_q31 of 0.5 is 2");
    // (The library calls these with positive values, such as an energy.)
    const uint32_t shift31b = recip_q31(0x0c000000, &r31, table_q31.data()); // 0.09375
    expect(std::fabs(std::ldexp(static_cast<double>(r31), static_cast<int>(shift31b) - 31) - 1.0 / 0.09375) < 1e-2,
           "arm_recip_q31 of 0.09375 is 10.67");
    q15_t r15 = 0;
    const uint32_t shift15 = recip_q15(0x4000, &r15, table_q15.data()); // 0.5
    expect(std::fabs(std::ldexp(static_cast<double>(r15), static_cast<int>(shift15) - 15) - 2.0) < 1e-2,
           "arm_recip_q15 of 0.5 is 2");
    const uint32_t shift15b = recip_q15(0x0c00, &r15, table_q15.data()); // 0.09375
    expect(std::fabs(std::ldexp(static_cast<double>(r15), static_cast<int>(shift15b) - 15) - 1.0 / 0.09375) < 0.1,
           "arm_recip_q15 of 0.09375 is 10.67");

    // Negative inputs get negative reciprocals of the same size (the upstream
    // copy returned a positive, saturated value for these).
    const uint32_t shift31n = recip_q31(-0x0c000000, &r31, table_q31.data()); // -0.09375
    expect(std::fabs(std::ldexp(static_cast<double>(r31), static_cast<int>(shift31n) - 31) + 1.0 / 0.09375) < 1e-2,
           "arm_recip_q31 of -0.09375 is -10.67");
    const uint32_t shift31m = recip_q31(std::numeric_limits<q31_t>::min(), &r31, table_q31.data()); // -1.0
    expect(std::fabs(std::ldexp(static_cast<double>(r31), static_cast<int>(shift31m) - 31) + 1.0) < 1e-3,
           "arm_recip_q31 of -1.0 is -1");
    const uint32_t shift15n = recip_q15(-0x0c00, &r15, table_q15.data()); // -0.09375
    expect(std::fabs(std::ldexp(static_cast<double>(r15), static_cast<int>(shift15n) - 15) + 1.0 / 0.09375) < 0.1,
           "arm_recip_q15 of -0.09375 is -10.67");
    const uint32_t shift15m = recip_q15(std::numeric_limits<q15_t>::min(), &r15, table_q15.data()); // -1.0
    expect(std::fabs(std::ldexp(static_cast<double>(r15), static_cast<int>(shift15m) - 15) + 1.0) < 1e-3,
           "arm_recip_q15 of -1.0 is -1");

    // The reciprocal of zero saturates to the largest positive value.
    const uint32_t shift31z = recip_q31(0, &r31, table_q31.data());
    expect(r31 == std::numeric_limits<q31_t>::max() && shift31z == 32U, "arm_recip_q31 of zero saturates");
    const uint32_t shift15z = recip_q15(0, &r15, table_q15.data());
    expect(r15 == std::numeric_limits<q15_t>::max() && shift15z == 16U, "arm_recip_q15 of zero saturates");
}

void test_memory_access(Checker &expect) {
    // Little-endian packing of two q15 or four q7 values in one word.
    std::array<q15_t, 4> halves{0x1234, -2, 0x0102, 0x0304};
    expect(read_q15x2(halves.data()) == static_cast<q31_t>(0xfffe1234U), "read_q15x2 packs two halfwords");
    q15_t *cursor = halves.data();
    const q31_t first = read_q15x2_ia(&cursor);
    expect(first == static_cast<q31_t>(0xfffe1234U) && cursor == halves.data() + 2, "read_q15x2_ia moves on by two");
    const q31_t second = read_q15x2_da(&cursor);
    expect(second == 0x03040102 && cursor == halves.data(), "read_q15x2_da moves back by two");
    write_q15x2(halves.data(), 0x00050006);
    expect(halves[0] == 6 && halves[1] == 5, "write_q15x2 unpacks two halfwords");
    q15_t *out = halves.data() + 2;
    write_q15x2_ia(&out, 0x00070008);
    expect(halves[2] == 8 && halves[3] == 7 && out == halves.data() + 4, "write_q15x2_ia moves on by two");

    std::array<q7_t, 8> bytes{1, 2, 3, 4, -1, -2, -3, -4};
    expect(read_q7x4(bytes.data()) == 0x04030201, "read_q7x4 packs four bytes");
    q7_t *bcursor = bytes.data();
    expect(read_q7x4_ia(&bcursor) == 0x04030201 && bcursor == bytes.data() + 4, "read_q7x4_ia moves on by four");
    expect(read_q7x4_da(&bcursor) == static_cast<q31_t>(0xfcfdfeffU) && bcursor == bytes.data(),
           "read_q7x4_da moves back by four");
    q7_t *bout = bytes.data();
    write_q7x4_ia(&bout, 0x0d0c0b0a);
    expect(bytes[0] == 0x0a && bytes[3] == 0x0d && bout == bytes.data() + 4, "write_q7x4_ia unpacks and moves on");
}

void test_pid_f32(Checker &expect) {
    arm_pid_instance_f32 pid{};
    pid.Kp = 2.0F;
    pid.Ki = 0.5F;
    pid.Kd = 0.25F;
    pid.state[0] = 9.0F;
    arm_pid_init_f32(&pid, 1);
    expect(near(pid.A0, 2.75F) && near(pid.A1, -2.5F) && near(pid.A2, 0.25F), "init derives A0, A1 and A2");
    expect(pid.state[0] == 0.0F && pid.state[1] == 0.0F && pid.state[2] == 0.0F, "and resets the state");
    expect(near(arm_pid_f32(&pid, 1.0F), 2.75F), "first output: A0 * e");
    // y[n] = y[n-1] + A0 e[n] + A1 e[n-1] + A2 e[n-2]: 2.75 + 2.75 - 2.5.
    expect(near(arm_pid_f32(&pid, 1.0F), 3.0F), "then the previous output and error feed in");
    pid.state[2] = 42.0F;
    arm_pid_init_f32(&pid, 0);
    expect(pid.state[2] == 42.0F, "init without reset keeps the state");
}

void test_pid_fixed(Checker &expect) {
    arm_pid_instance_q31 q31{};
    q31.A0 = 0x20000000; // 0.25
    q31.A1 = 0;
    q31.A2 = 0;
    expect(arm_pid_q31(&q31, 0x40000000) == 0x10000000, "q31 PID: 0.25 * 0.5");
    q31.A1 = 0x20000000;
    expect(arm_pid_q31(&q31, 0) == 0x10000000 + 0x10000000, "q31 PID: previous output plus A1 * e[n-1]");
    expect(q31.state[0] == 0 && q31.state[1] == 0x40000000, "q31 PID shifts its error history");

    arm_pid_instance_q15 q15{};
    q15.A0 = 0x2000;  // 0.25
    q15.A1 = 0;       // packed A1/A2, both zero
    expect(arm_pid_q15(&q15, 0x4000) == 0x1000, "q15 PID: 0.25 * 0.5");
    q15.A0 = 0x7fff;
    q15.state[2] = 0x7fff;
    expect(arm_pid_q15(&q15, 0x7fff) == 0x7fff, "q15 PID saturates");
}

void test_transforms_f32(Checker &expect) {
    float alpha = 0;
    float beta = 0;
    arm_clarke_f32(1.0F, -0.5F, &alpha, &beta);
    expect(near(alpha, 1.0F) && near(beta, 0.0F), "Clarke of a balanced set at phase 0");
    float a = 0;
    float b = 0;
    arm_inv_clarke_f32(alpha, beta, &a, &b);
    expect(near(a, 1.0F) && near(b, -0.5F), "inverse Clarke gets the phases back");
    const float theta = 0.7F;
    float d = 0;
    float q = 0;
    arm_park_f32(0.3F, -0.8F, &d, &q, std::sin(theta), std::cos(theta));
    float alpha2 = 0;
    float beta2 = 0;
    arm_inv_park_f32(d, q, &alpha2, &beta2, std::sin(theta), std::cos(theta));
    expect(near(alpha2, 0.3F) && near(beta2, -0.8F), "inverse Park undoes Park");
    expect(near(d * d + q * q, 0.3F * 0.3F + 0.8F * 0.8F), "Park keeps the vector's length");
}

void test_transforms_q31(Checker &expect) {
    q31_t alpha = 0;
    q31_t beta = 0;
    arm_clarke_q31(0x40000000, -0x20000000, &alpha, &beta);
    expect(alpha == 0x40000000 && std::abs(beta) <= 2, "q31 Clarke of a balanced set at phase 0");
    q31_t a = 0;
    q31_t b = 0;
    arm_inv_clarke_q31(alpha, beta, &a, &b);
    expect(a == 0x40000000 && std::abs(b + 0x20000000) <= 4, "q31 inverse Clarke");
    const q31_t sin_q = 0;
    const q31_t cos_q = 0x7fffffff;
    q31_t d = 0;
    q31_t q = 0;
    arm_park_q31(0x20000000, 0x10000000, &d, &q, sin_q, cos_q);
    expect(std::abs(d - 0x20000000) <= 2 && std::abs(q - 0x10000000) <= 2, "q31 Park at angle 0 is the identity");
    q31_t alpha2 = 0;
    q31_t beta2 = 0;
    arm_inv_park_q31(d, q, &alpha2, &beta2, sin_q, cos_q);
    expect(std::abs(alpha2 - 0x20000000) <= 4 && std::abs(beta2 - 0x10000000) <= 4, "q31 inverse Park");
}

} // namespace

int main() {
    Checker expect;
    test_scalar_intrinsics(expect);
    test_simd_intrinsics(expect);
    test_clipping(expect);
    test_division_helpers(expect);
    test_memory_access(expect);
    test_pid_f32(expect);
    test_pid_fixed(expect);
    test_transforms_f32(expect);
    test_transforms_q31(expect);
    if (expect.failures() != 0) {
        std::cerr << expect.failures() << " expectation(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "all CMSIS-DSP tests passed\n";
    return EXIT_SUCCESS;
}
