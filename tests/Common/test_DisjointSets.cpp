#include "Common/DisjointSets.h"

#include <gtest/gtest.h>

TEST(DisjointSetsTest, StartsWithOneSetPerIndex)
{
    Common::DisjointSets sets(3);

    EXPECT_EQ(sets.getSetCount(), 3u);
    EXPECT_NE(sets.findRoot(0), sets.findRoot(1));
}

TEST(DisjointSetsTest, UniteJoinsSetsOnce)
{
    Common::DisjointSets sets(4);

    EXPECT_TRUE(sets.unite(0, 1));
    EXPECT_TRUE(sets.unite(2, 1));
    EXPECT_FALSE(sets.unite(0, 2));

    EXPECT_EQ(sets.getSetCount(), 2u);
    EXPECT_EQ(sets.findRoot(0), sets.findRoot(2));
    EXPECT_NE(sets.findRoot(0), sets.findRoot(3));
}
