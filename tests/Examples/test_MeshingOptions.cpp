#include "MeshingOptions.h"

#include <string>
#include <vector>

#include <gtest/gtest.h>

TEST(MeshingOptionsTest, QualityOptionsReachTheSettings)
{
    auto options = MeshingOptions::parse({"--minimum-feature-width", "0.5", "--maximum-element-size", "2.5",
                                          "--chord-tolerance", "0.02", "--maximum-insertions", "70000"});
    ASSERT_TRUE(options.has_value());

    auto settings = options->qualitySettings();
    EXPECT_EQ(settings.minimumFeatureWidth, 0.5);
    EXPECT_EQ(settings.maximumElementSize, 2.5);
    EXPECT_EQ(settings.chordDeviationTolerance, 0.02);
    EXPECT_EQ(settings.maxRefinementIterations, 70000u);
}

TEST(MeshingOptionsTest, WithoutOptionsSettingsAreTheDefaults)
{
    auto options = MeshingOptions::parse({});
    ASSERT_TRUE(options.has_value());

    Meshing::SurfaceMesh3DQualitySettings defaults;
    auto settings = options->qualitySettings();
    EXPECT_EQ(settings.minimumFeatureWidth, defaults.minimumFeatureWidth);
    EXPECT_EQ(settings.maximumElementSize, defaults.maximumElementSize);
    EXPECT_EQ(settings.chordDeviationTolerance, defaults.chordDeviationTolerance);
    EXPECT_EQ(settings.maxRefinementIterations, defaults.maxRefinementIterations);
}

TEST(MeshingOptionsTest, MalformedArgumentsAreRefused)
{
    std::vector<std::vector<std::string>> malformed = {
        {"--maximum-element-size"},       {"--maximum-element-size", "small"}, {"--maximum-element-size", "2mm"},
        {"--chord-tolerance"},            {"--chord-tolerance", ""},           {"--maximum-insertions"},
        {"--maximum-insertions", "1.5"}, {"--maximum-insertions", "-1"},      {"--unknown", "1"}};
    for (auto& arguments : malformed)
        EXPECT_FALSE(MeshingOptions::parse(arguments).has_value())
            << arguments.front() << " " << (arguments.size() > 1 ? arguments[1] : "(no value)");
}
