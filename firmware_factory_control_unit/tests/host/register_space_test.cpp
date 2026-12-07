// The pages in which the web page reads the registers (src/register_space.hpp).
#include <gtest/gtest.h>

#include "register_space.hpp"

namespace {

using fcu::register_space::Page;
using fcu::register_space::page;
using fcu::register_space::page_size;

TEST(RegisterPages, AWholePageFromTheStart) {
    EXPECT_EQ(page(0, page_size, 600), (Page{0, page_size}));
    EXPECT_EQ(page(300, page_size, 600), (Page{300, page_size}));  // the second and last page of the address space
}

TEST(RegisterPages, ThePageEndsWithTheTable) {
    EXPECT_EQ(page(0, page_size, 112), (Page{0, 112}));      // one page holds the table
    EXPECT_EQ(page(250, page_size, 262), (Page{250, 12}));   // start + count beyond the end: the rest
    EXPECT_EQ(page(261, 1, 262), (Page{261, 1}));            // the last register
    EXPECT_EQ(page(262, page_size, 262), (Page{262, 0}));    // start at the end: empty, no error
    EXPECT_EQ(page(5, 0, 262), (Page{5, 0}));                // count 0: this table not
}

TEST(RegisterPages, InvalidRangesAreRefused) {
    EXPECT_EQ(page(263, 1, 262), std::nullopt);              // start beyond the table
    EXPECT_EQ(page(0xFFFF, 0xFFFF, 262), std::nullopt);      // start + count would overflow 16 bits
    EXPECT_EQ(page(0, page_size + 1, 600), std::nullopt);    // more than a page
    EXPECT_EQ(page(0xFFFF, page_size, 0xFFFF), (Page{0xFFFF, 0}));  // the largest start, at the end
}

TEST(RegisterPages, TwoPagesCoverTheAddressSpace) {
    // FU-20 300..399, scale 400..499, IO-Link sensor 500..599
    static_assert(fcu::register_space::address_space >= 600 && 2 * page_size >= fcu::register_space::address_space);
    std::size_t read = 0;
    for (std::size_t start = 0; start < fcu::register_space::address_space;) {
        const auto p = page(start, page_size, fcu::register_space::address_space);
        ASSERT_TRUE(p && p->count > 0);
        start += p->count;
        read = start;
    }
    EXPECT_EQ(read, fcu::register_space::address_space);
}

}  // namespace
