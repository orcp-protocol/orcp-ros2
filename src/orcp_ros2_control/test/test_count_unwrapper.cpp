// Tests for the encoder count unwrapper.
//
// This is the only arithmetic in the plugin that cannot be checked by reading
// it, because it has to be simultaneously right for two conformant devices that
// disagree: MC1 truncates its int64 totals to 32 bits on the wire, while the
// reference simulator sends unbounded integers. ORCP v1.2 §4 permits both.
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

#include "orcp_ros2_control/orcp_system.hpp"

using orcp_ros2_control::CountUnwrapper;

namespace {

constexpr std::int64_t kSpan = 4294967296LL;   // 2^32
constexpr std::int64_t kHalf = 2147483648LL;   // 2^31
constexpr std::int64_t kInt32Min = -2147483648LL;
constexpr std::int64_t kInt32Max = 2147483647LL;

/// What MC1 puts on the wire for a given true total: the low 32 bits, read as
/// a signed value.
///
/// 📋 Done with arithmetic rather than a narrowing cast on purpose. Casting an
/// out-of-range int64 to int32 is implementation-defined, and a test for
/// wrap handling should not itself depend on how the compiler happens to
/// truncate — least of all one built under UBSan to catch exactly that class
/// of thing.
std::int64_t to_wire(std::int64_t total) {
    std::int64_t low = total % kSpan;
    if (low < 0) {
        low += kSpan;
    }
    return (low >= kHalf) ? low - kSpan : low;
}

}  // namespace

TEST(CountUnwrapper, StartsUnprimedAndAtZero) {
    CountUnwrapper u;
    EXPECT_FALSE(u.primed());
    EXPECT_EQ(u.total(), 0);
}

TEST(CountUnwrapper, TheFirstSampleSetsTheOriginAndReportsNoMotion) {
    CountUnwrapper u;
    // ⚠️ The absolute count is meaningless — v1.2 §4 makes the origin arbitrary
    // — so a first reading of 18421 must not be reported as 18421 counts of
    // travel. A robot does not leap forward when the driver starts.
    EXPECT_EQ(u.update(18421), 0);
    EXPECT_TRUE(u.primed());
    EXPECT_EQ(u.total(), 0);
}

TEST(CountUnwrapper, AccumulatesForwardMotion) {
    CountUnwrapper u;
    u.update(1000);
    EXPECT_EQ(u.update(1100), 100);
    EXPECT_EQ(u.update(1500), 500);
}

TEST(CountUnwrapper, AccumulatesReverseMotion) {
    CountUnwrapper u;
    u.update(1000);
    EXPECT_EQ(u.update(900), -100);
    EXPECT_EQ(u.update(500), -500);
}

TEST(CountUnwrapper, FoldsAWrapAtThePositiveEdgeOfAnInt32) {
    // MC1's (long) cast: the counter runs off the top of int32 and reappears at
    // the bottom. A naive difference reads this as about -4.3 billion counts,
    // which at 1440 counts/rev is three million wheel turns backwards inside one
    // sample period.
    CountUnwrapper u;
    u.update(to_wire(kInt32Max - 500));
    EXPECT_EQ(u.update(to_wire(kInt32Max + 500)), 1000);
}

TEST(CountUnwrapper, FoldsAWrapAtTheNegativeEdgeOfAnInt32) {
    CountUnwrapper u;
    u.update(to_wire(kInt32Min + 500));
    EXPECT_EQ(u.update(to_wire(kInt32Min - 500)), -1000);
}

TEST(CountUnwrapper, SurvivesManyConsecutiveWraps) {
    CountUnwrapper u;
    std::int64_t truth = kInt32Max - 1000;
    u.update(to_wire(truth));

    std::int64_t expected = 0;
    for (int i = 0; i < 5000; ++i) {
        truth += 1000;
        expected += 1000;
        ASSERT_EQ(u.update(to_wire(truth)), expected) << "at iteration " << i;
    }
}

TEST(CountUnwrapper, DoesNotCorrectAnUnboundedSenderPastTheInt32Edge) {
    // ⚠️ The reference simulator sends Python ints, which keep growing. Crossing
    // 2^31 is not a wrap there, and "correcting" it would invent a 4.3-billion
    // count jump on a device that never wrapped at all. The threshold is a
    // single-sample JUMP, not an absolute magnitude, which is what makes one
    // implementation correct for both senders.
    CountUnwrapper u;
    std::int64_t raw = kInt32Max - 2000;
    u.update(raw);

    std::int64_t expected = 0;
    for (int i = 0; i < 10; ++i) {
        raw += 1000;                 // walks straight past INT32_MAX, no wrap
        expected += 1000;
        ASSERT_EQ(u.update(raw), expected) << "at iteration " << i;
    }
    EXPECT_GT(raw, kInt32Max) << "the test must actually cross the edge";
}

TEST(CountUnwrapper, CannotTellAHugeSingleSampleJumpFromAWrap) {
    // ⚠️ The known limit of this approach, recorded rather than hidden: a jump
    // of more than 2^31 counts between two consecutive samples is read as a
    // wrap, because at that size the two are genuinely indistinguishable from
    // the differences alone.
    //
    // 📋 It does not matter in practice, and the numbers are worth keeping
    // here so nobody has to re-derive them. At MC1's default 1440 counts/rev a
    // 2^31 jump is about 1.5 million wheel revolutions; inside one 20 ms frame
    // at 50 Hz that is roughly 23 000 m/s. A device that really did produce
    // such a step has a broken counter, and the only alternative — trusting
    // the step — would feed that break straight into the pose estimate.
    CountUnwrapper u;
    u.update(0);
    const std::int64_t jump = kHalf + 1000;
    EXPECT_EQ(u.update(jump), jump - kSpan) << "read as a wrap, as documented";
}

TEST(CountUnwrapper, RebaseDropsTheDeltaAndKeepsTheTotal) {
    CountUnwrapper u;
    u.update(1000);
    EXPECT_EQ(u.update(1500), 500);

    // An ENCODER_STALL, or the encoder_resync() that MC1's ENABLE performs: the
    // counts either side are not comparable, so travel across the gap is
    // unknown and must not be reported.
    u.rebase(999999);
    EXPECT_EQ(u.total(), 500) << "the accumulated position must not move";
    EXPECT_EQ(u.update(1000099), 600) << "and counting resumes from the new origin";
}

TEST(CountUnwrapper, RebasePrimesAnUntouchedUnwrapper) {
    CountUnwrapper u;
    u.rebase(4242);
    EXPECT_TRUE(u.primed());
    EXPECT_EQ(u.total(), 0);
    EXPECT_EQ(u.update(4342), 100);
}

TEST(CountUnwrapper, ResetClearsEverything) {
    CountUnwrapper u;
    u.update(1000);
    u.update(2000);
    EXPECT_EQ(u.total(), 1000);

    u.reset();
    EXPECT_FALSE(u.primed());
    EXPECT_EQ(u.total(), 0);
    EXPECT_EQ(u.update(500000), 0) << "after a reset the next sample is a fresh origin";
}

TEST(CountUnwrapper, DoesNotOverflowOnInt64Extremes) {
    // Not a plausible device reading, but a pair this far apart is what makes a
    // naive signed subtraction undefined rather than merely wrong. Built under
    // UBSan, this is the test that catches it.
    CountUnwrapper u;
    u.update(std::numeric_limits<std::int64_t>::min());
    // The modular difference between INT64_MAX and INT64_MIN is -1, which is
    // small enough that no wrap correction applies.
    EXPECT_EQ(u.update(std::numeric_limits<std::int64_t>::max()), -1);
}
