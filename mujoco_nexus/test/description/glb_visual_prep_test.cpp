/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  Copyright (c) 2026, Neura Robotics
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Bielefeld University nor Neura Robotics nor
 *     the names of their contributors may be used to endorse or promote
 *     products derived from this software without specific prior written
 *     permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include <gtest/gtest.h>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>

#include <mujoco_nexus/glb_visual_prep.hpp>

namespace fs = std::filesystem;

TEST(GlbVisualPrep, TexturedGlbWritesObjAndPng)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "textured_tri.glb";
	auto r   = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::TexturedObj);
	EXPECT_TRUE(fs::exists(r.obj_path));
	EXPECT_TRUE(fs::exists(r.png_path));
	EXPECT_EQ(r.obj_path.extension(), ".obj");

	// Fixture UVs include (0,0); OBJ must use OpenGL V (1-v) → "vt 0 1".
	std::ifstream in(r.obj_path);
	ASSERT_TRUE(in) << r.obj_path;
	bool saw_flipped = false;
	std::string line;
	while (std::getline(in, line)) {
		if (line == "vt 0 1" || line.rfind("vt 0 1 ", 0) == 0) {
			saw_flipped = true;
			break;
		}
	}
	EXPECT_TRUE(saw_flipped);
}

TEST(GlbVisualPrep, FactorOnlyWritesUntexturedObjAndRgba)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "factor_only.glb";
	auto r   = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	EXPECT_TRUE(fs::exists(r.obj_path));
	EXPECT_EQ(r.obj_path.extension(), ".obj");
	EXPECT_TRUE(r.has_rgba);
	EXPECT_NEAR(r.rgba[0], 0.2f, 1e-3);
	EXPECT_NEAR(r.rgba[1], 0.4f, 1e-3);
	EXPECT_NEAR(r.rgba[2], 0.6f, 1e-3);
}

TEST(GlbVisualPrep, MetallicRoughnessFactorsReachTheParts)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "pbr_factors.glb";
	auto r   = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_EQ(r.parts.size(), 1u);
	EXPECT_NEAR(r.parts[0].metallic, 0.5f, 1e-3);
	EXPECT_NEAR(r.parts[0].roughness, 0.25f, 1e-3);
}

TEST(GlbVisualPrep, MateriallessPrimitiveLeavesPbrUnset)
{
	auto r = mujoco_nexus::ExtractGlbVisual(fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "no_uv.glb");
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_EQ(r.parts.size(), 1u);
	EXPECT_LT(r.parts[0].metallic, 0.f);
	EXPECT_LT(r.parts[0].roughness, 0.f);
}

TEST(GlbVisualPrep, PrePbrCacheEntryIsNotReused)
{
	// A part cache written before metallic/roughness were extracted would be served without the
	// factors. Rebuild the pre-PBR cache location and require extraction to ignore it.
	auto tmp_dir = fs::temp_directory_path() / "glb_pre_pbr_cache";
	fs::remove_all(tmp_dir);
	fs::create_directories(tmp_dir);
	auto glb = tmp_dir / "pbr_stale.glb";
	fs::copy_file(fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "pbr_factors.glb", glb);

	std::ifstream in(glb, std::ios::binary);
	std::stringstream bytes;
	bytes << in.rdbuf();
	std::ostringstream legacy_key;
	legacy_key << "uv_vflip1_untex_colorparts1" << '\0' << fs::absolute(glb).string() << '\0' << fs::file_size(glb)
	           << '\0' << std::hash<std::string>{}(bytes.str());
	std::ostringstream legacy_hex;
	legacy_hex << std::hex << std::hash<std::string>{}(legacy_key.str());

	const fs::path legacy_dir = fs::path("/tmp/mujoco_ros_glb_cache") / legacy_hex.str();
	fs::create_directories(legacy_dir);
	const fs::path legacy_part = legacy_dir / ("pbr_stale_" + legacy_hex.str() + "_p0.obj");
	std::ofstream(legacy_part) << "v 0 0 0\n";

	auto r = mujoco_nexus::ExtractGlbVisual(glb);
	fs::remove_all(legacy_dir);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_EQ(r.parts.size(), 1u);
	EXPECT_NE(r.parts[0].obj_path, legacy_part);
	EXPECT_NEAR(r.parts[0].metallic, 0.5f, 1e-3);
}

TEST(GlbVisualPrep, NoUvWritesUntexturedObj)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "no_uv.glb";
	auto r   = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	EXPECT_TRUE(fs::exists(r.obj_path));
	EXPECT_EQ(r.obj_path.extension(), ".obj");
}

TEST(GlbVisualPrep, CacheSurvivesMtimeChangeWithSameContent)
{
	// Git LFS's smudge filter rewrites mtime on every checkout even when
	// content is byte-identical; the cache key must not churn from that alone.
	auto src     = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "factor_only.glb";
	auto tmp_dir = fs::temp_directory_path() / "glb_mtime_churn";
	fs::create_directories(tmp_dir);
	auto glb = tmp_dir / "factor_only.glb";
	fs::copy_file(src, glb, fs::copy_options::overwrite_existing);

	auto r1 = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r1.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_TRUE(fs::exists(r1.obj_path));

	fs::last_write_time(glb, fs::last_write_time(glb) + std::chrono::hours(1));

	auto r2 = mujoco_nexus::ExtractGlbVisual(glb);
	EXPECT_EQ(r2.obj_path, r1.obj_path);
}

TEST(GlbVisualPrep, MultiMaterialGlbSplitsIntoOneObjPerColor)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "two_colors.glb";
	auto r   = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_EQ(r.parts.size(), 2u);
	EXPECT_NE(r.parts[0].obj_path, r.parts[1].obj_path);
	for (const auto &part : r.parts) {
		EXPECT_TRUE(fs::exists(part.obj_path));
		EXPECT_TRUE(part.has_rgba);
	}
	EXPECT_NEAR(r.parts[0].rgba[0], 1.f, 1e-3);
	EXPECT_NEAR(r.parts[0].rgba[2], 0.f, 1e-3);
	EXPECT_NEAR(r.parts[1].rgba[0], 0.f, 1e-3);
	EXPECT_NEAR(r.parts[1].rgba[2], 1.f, 1e-3);
	// Legacy single-result fields mirror the first part.
	EXPECT_EQ(r.obj_path, r.parts[0].obj_path);
}

TEST(GlbVisualPrep, WhiteMaterialStillGetsExplicitRgba)
{
	// A default (1,1,1,1) factor used to be skipped, leaving MuJoCo's grey default color.
	auto tmp_dir = fs::temp_directory_path() / "glb_white_factor";
	fs::create_directories(tmp_dir);
	auto glb = tmp_dir / "no_uv_white.glb";
	fs::copy_file(fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "no_uv.glb", glb,
	              fs::copy_options::overwrite_existing);
	auto r = mujoco_nexus::ExtractGlbVisual(glb);
	ASSERT_EQ(r.kind, mujoco_nexus::GlbVisualKind::UntexturedObj);
	ASSERT_EQ(r.parts.size(), 1u);
	EXPECT_TRUE(r.parts[0].has_rgba);
	EXPECT_NEAR(r.parts[0].rgba[0], 1.f, 1e-3);
	EXPECT_NEAR(r.parts[0].rgba[3], 1.f, 1e-3);
}

TEST(GlbVisualPrep, MissingOrCorruptFileSoftFails)
{
	auto missing = mujoco_nexus::ExtractGlbVisual(fs::temp_directory_path() / "glb_missing_no_such.glb");
	EXPECT_EQ(missing.kind, mujoco_nexus::GlbVisualKind::StlOnly);
	EXPECT_TRUE(missing.obj_path.empty());

	auto tmp_dir = fs::temp_directory_path() / "glb_corrupt_soft";
	fs::create_directories(tmp_dir);
	auto corrupt = tmp_dir / "corrupt.glb";
	std::ofstream(corrupt) << "not a glb";
	auto bad = mujoco_nexus::ExtractGlbVisual(corrupt);
	EXPECT_EQ(bad.kind, mujoco_nexus::GlbVisualKind::StlOnly);
	EXPECT_TRUE(bad.obj_path.empty());
}

TEST(GlbVisualPrep, TexturedNonTrianglesFailsLoud)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "textured_lines.glb";
	try {
		mujoco_nexus::ExtractGlbVisual(glb);
		FAIL() << "expected runtime_error for non-TRIANGLES textured primitive";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("only TRIANGLES primitives are supported"), std::string::npos) << e.what();
	}
}

TEST(GlbVisualPrep, TexturedMissingPositionFailsLoud)
{
	auto glb = fs::path(TEST_RESOURCES_DIR) / "glb_textured" / "textured_no_position.glb";
	try {
		mujoco_nexus::ExtractGlbVisual(glb);
		FAIL() << "expected runtime_error for textured primitive without POSITION";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("primitive has no POSITION attribute"), std::string::npos) << e.what();
	}
}
