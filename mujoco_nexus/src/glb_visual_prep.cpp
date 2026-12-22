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

#include <mujoco_nexus/glb_visual_prep.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

namespace mujoco_nexus {

namespace {

constexpr const char *kCacheDir = "/tmp/mujoco_ros_glb_cache";

std::string HashFileContents(const std::filesystem::path &path)
{
	std::ifstream in(path, std::ios::binary);
	std::string bytes(std::filesystem::file_size(path), '\0');
	in.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
	return std::to_string(std::hash<std::string>{}(bytes));
}

// Content-addressed, not mtime-addressed: these mesh files are Git LFS
// tracked, and LFS's smudge filter rewrites mtime on every checkout even
// when content is byte-identical -- an mtime-keyed cache would silently
// miss (and reconvert) on every fresh checkout of unchanged assets.
std::string CacheDirName(const std::filesystem::path &path)
{
	const auto abs  = std::filesystem::absolute(path);
	const auto size = std::filesystem::file_size(path);

	// Salt bumps invalidate stale OBJ caches when extract rules change.
	std::ostringstream key;
	key << "uv_vflip1_untex_colorparts2_pbr" << '\0' << abs.string() << '\0' << size << '\0' << HashFileContents(path);
	const auto digest = std::hash<std::string>{}(key.str());

	std::ostringstream hex;
	hex << std::hex << digest;
	return hex.str();
}

const cgltf_accessor *FindAttribute(const cgltf_primitive &prim, cgltf_attribute_type type, int set_index = 0)
{
	for (cgltf_size i = 0; i < prim.attributes_count; ++i) {
		if (prim.attributes[i].type == type && prim.attributes[i].index == set_index)
			return prim.attributes[i].data;
	}
	return nullptr;
}

const cgltf_image *GetBaseColorImage(const cgltf_material *mat)
{
	if (!mat || !mat->has_pbr_metallic_roughness)
		return nullptr;
	const auto &tv = mat->pbr_metallic_roughness.base_color_texture;
	if (!tv.texture || !tv.texture->image)
		return nullptr;
	return tv.texture->image;
}

bool IsPngImage(const cgltf_image *image)
{
	if (!image)
		return false;
	if (image->mime_type && std::string(image->mime_type) == "image/png")
		return true;
	if (image->uri) {
		const std::string uri = image->uri;
		if (uri.size() >= 4 && (uri.rfind(".png") != std::string::npos || uri.rfind(".PNG") != std::string::npos))
			return true;
	}
	if (image->buffer_view && image->buffer_view->buffer && image->buffer_view->buffer->data &&
	    image->buffer_view->size >= 8) {
		const auto *data  = static_cast<const uint8_t *>(image->buffer_view->buffer->data);
		const auto offset = image->buffer_view->offset;
		return data[offset] == 0x89 && data[offset + 1] == 'P' && data[offset + 2] == 'N' && data[offset + 3] == 'G';
	}
	return false;
}

std::vector<uint8_t> ReadImageBytes(const cgltf_image *image)
{
	if (!image || !image->buffer_view || !image->buffer_view->buffer || !image->buffer_view->buffer->data)
		return {};
	const auto *base  = static_cast<const uint8_t *>(image->buffer_view->buffer->data);
	const auto offset = image->buffer_view->offset;
	const auto size   = image->buffer_view->size;
	std::vector<uint8_t> out(size);
	std::memcpy(out.data(), base + offset, size);
	return out;
}

// World transform of a glTF node (column-major 4x4; identity when null).
struct NodeXf
{
	cgltf_float m[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

	explicit NodeXf(const cgltf_node *node = nullptr)
	{
		if (node)
			cgltf_node_transform_world(node, m);
	}

	void Point(const cgltf_float *in, cgltf_float *out) const
	{
		for (int r = 0; r < 3; ++r)
			out[r] = m[r] * in[0] + m[4 + r] * in[1] + m[8 + r] * in[2] + m[12 + r];
	}

	// Normals use the inverse transpose of the upper 3x3 (cofactor matrix, renormalized).
	void Normal(const cgltf_float *in, cgltf_float *out) const
	{
		const cgltf_float a = m[0], b = m[4], c = m[8], d = m[1], e = m[5], f = m[9], g = m[2], h = m[6], i = m[10];
		const cgltf_float cof[3][3] = { { e * i - f * h, f * g - d * i, d * h - e * g },
			                             { c * h - b * i, a * i - c * g, b * g - a * h },
			                             { b * f - c * e, c * d - a * f, a * e - b * d } };
		cgltf_float len             = 0;
		for (int r = 0; r < 3; ++r) {
			out[r] = cof[r][0] * in[0] + cof[r][1] * in[1] + cof[r][2] * in[2];
			len += out[r] * out[r];
		}
		len = std::sqrt(len);
		if (len > 0)
			for (int r = 0; r < 3; ++r)
				out[r] /= len;
	}

	// A mirroring transform flips triangle winding.
	bool Mirrors() const
	{
		return m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2]) +
		           m[8] * (m[1] * m[6] - m[5] * m[2]) <
		       0;
	}
};

// Append one TRIANGLES primitive. vertex_count = # of `v` lines already written.
// Faces use 1-based OBJ indices. emit_uv writes vt with OpenGL V flip.
void AppendObjFromPrimitive(const cgltf_primitive &prim, const NodeXf &xf, std::ostream &out, int &vertex_count,
                            bool emit_uv)
{
	if (prim.type != cgltf_primitive_type_triangles)
		throw std::runtime_error("GLB extract: only TRIANGLES primitives are supported");

	const auto *pos_acc  = FindAttribute(prim, cgltf_attribute_type_position);
	const auto *uv_acc   = emit_uv ? FindAttribute(prim, cgltf_attribute_type_texcoord, 0) : nullptr;
	const auto *norm_acc = FindAttribute(prim, cgltf_attribute_type_normal);
	if (!pos_acc)
		throw std::runtime_error("GLB extract: primitive has no POSITION attribute");
	if (emit_uv && !uv_acc)
		throw std::runtime_error("GLB extract: textured path requires TEXCOORD_0");

	cgltf_size tri_count = 0;
	if (prim.indices)
		tri_count = prim.indices->count / 3;
	else
		tri_count = pos_acc->count / 3;

	for (cgltf_size t = 0; t < tri_count; ++t) {
		// Emit corners as 0,1,2 then face them. glTF is CCW; MuJoCo/OpenGL expect
		// that winding for front faces. UV V is flipped: glTF image origin is top-left,
		// OBJ/OpenGL UV origin is bottom-left.
		const bool mirrored = xf.Mirrors();
		for (cgltf_size corner = 0; corner < 3; ++corner) {
			// Mirroring transforms swap corners 1 and 2 to keep CCW front faces.
			const cgltf_size c_src    = mirrored ? (corner == 0 ? 0 : 3 - corner) : corner;
			const cgltf_size idx      = t * 3 + c_src;
			const cgltf_size vert_idx = prim.indices ? cgltf_accessor_read_index(prim.indices, idx) : idx;

			cgltf_float pos[3] = {};
			if (!cgltf_accessor_read_float(pos_acc, vert_idx, pos, 3))
				throw std::runtime_error("GLB extract: failed reading position");
			cgltf_float wpos[3] = {};
			xf.Point(pos, wpos);
			out << "v " << wpos[0] << ' ' << wpos[1] << ' ' << wpos[2] << '\n';

			if (norm_acc) {
				cgltf_float n[3] = {};
				cgltf_accessor_read_float(norm_acc, vert_idx, n, 3);
				cgltf_float wn[3] = {};
				xf.Normal(n, wn);
				out << "vn " << wn[0] << ' ' << wn[1] << ' ' << wn[2] << '\n';
			}

			if (uv_acc) {
				cgltf_float uv[2] = {};
				cgltf_accessor_read_float(uv_acc, vert_idx, uv, 2);
				out << "vt " << uv[0] << ' ' << (1.f - uv[1]) << '\n';
			}
		}

		const int base = vertex_count + static_cast<int>(t * 3) + 1;
		if (uv_acc && norm_acc)
			out << "f " << base << '/' << base << '/' << base << ' ' << (base + 1) << '/' << (base + 1) << '/'
			    << (base + 1) << ' ' << (base + 2) << '/' << (base + 2) << '/' << (base + 2) << '\n';
		else if (uv_acc)
			out << "f " << base << '/' << base << ' ' << (base + 1) << '/' << (base + 1) << ' ' << (base + 2) << '/'
			    << (base + 2) << '\n';
		else if (norm_acc)
			out << "f " << base << "//" << base << ' ' << (base + 1) << "//" << (base + 1) << ' ' << (base + 2) << "//"
			    << (base + 2) << '\n';
		else
			out << "f " << base << ' ' << (base + 1) << ' ' << (base + 2) << '\n';
	}

	vertex_count += static_cast<int>(tri_count * 3);
}

void WriteObjFromPrimitive(const cgltf_primitive &prim, const NodeXf &xf, const std::filesystem::path &obj_path,
                           bool emit_uv)
{
	// Validate before creating the cache file: a throw after ofstream opens would leave an empty
	// OBJ that pairs with a just-written PNG as a false textured cache hit on the next extract.
	if (prim.type != cgltf_primitive_type_triangles)
		throw std::runtime_error("GLB extract: only TRIANGLES primitives are supported");
	if (!FindAttribute(prim, cgltf_attribute_type_position))
		throw std::runtime_error("GLB extract: primitive has no POSITION attribute");
	if (emit_uv && !FindAttribute(prim, cgltf_attribute_type_texcoord, 0))
		throw std::runtime_error("GLB extract: textured path requires TEXCOORD_0");

	std::filesystem::create_directories(obj_path.parent_path());
	std::ofstream out(obj_path);
	if (!out)
		throw std::runtime_error("GLB extract: cannot write OBJ '" + obj_path.string() + "'");
	int vertex_count = 0;
	AppendObjFromPrimitive(prim, xf, out, vertex_count, emit_uv);
}

// One placement of a glTF mesh: CAD exports carry unit scale and part placement in the node
// tree, not in the vertices, so every node instance is emitted at its world transform.
struct MeshInstance
{
	const cgltf_mesh *mesh;
	NodeXf xf;
};

std::vector<MeshInstance> CollectMeshInstances(const cgltf_data *data)
{
	std::vector<MeshInstance> out;
	for (cgltf_size ni = 0; ni < data->nodes_count; ++ni)
		if (data->nodes[ni].mesh)
			out.push_back({ data->nodes[ni].mesh, NodeXf(&data->nodes[ni]) });
	if (out.empty())
		for (cgltf_size mi = 0; mi < data->meshes_count; ++mi)
			out.push_back({ &data->meshes[mi], NodeXf() });
	return out;
}

// glTF default material is opaque white when a primitive has no material or no PBR block.
std::array<float, 4> PrimitiveBaseColor(const cgltf_primitive &prim)
{
	std::array<float, 4> c{ { 1.f, 1.f, 1.f, 1.f } };
	if (prim.material && prim.material->has_pbr_metallic_roughness) {
		const auto &f = prim.material->pbr_metallic_roughness.base_color_factor;
		c             = { { f[0], f[1], f[2], f[3] } };
	}
	return c;
}

// Negative = no material on the primitive: left unset so the renderer keeps its non-PBR default.
struct PbrFactors
{
	float metallic  = -1.f;
	float roughness = -1.f;
};

PbrFactors PrimitivePbrFactors(const cgltf_primitive &prim)
{
	PbrFactors f;
	if (prim.material && prim.material->has_pbr_metallic_roughness) {
		f.metallic  = prim.material->pbr_metallic_roughness.metallic_factor;
		f.roughness = prim.material->pbr_metallic_roughness.roughness_factor;
	}
	return f;
}

// 8-bit quantization: materials that differ below display precision share one part.
uint64_t QuantizeMaterial(const std::array<float, 4> &c, const PbrFactors &pbr)
{
	uint64_t key         = 0;
	const auto quantize8 = [](float v) {
		const float clamped = v < 0.f ? 0.f : (v > 1.f ? 1.f : v);
		return static_cast<uint64_t>(std::lround(clamped * 255.f));
	};
	// Unset (no material) gets its own code 256 so it never merges with an explicit 0.
	const auto quantize_factor = [&](float v) { return v < 0.f ? uint64_t{ 256 } : quantize8(v); };
	for (float v : c)
		key = (key << 8) | quantize8(v);
	key = (key << 9) | quantize_factor(pbr.metallic);
	return (key << 9) | quantize_factor(pbr.roughness);
}

struct ColorGroup
{
	std::array<float, 4> rgba;
	PbrFactors pbr;
	std::vector<std::pair<const cgltf_primitive *, size_t>> members; // primitive, MeshInstance index
};

// Groups triangle primitives by base color, ordered by first appearance (deterministic).
std::vector<ColorGroup> GroupPrimitivesByColor(const std::vector<MeshInstance> &instances)
{
	std::vector<ColorGroup> groups;
	std::vector<uint64_t> keys;
	for (size_t ii = 0; ii < instances.size(); ++ii) {
		const cgltf_mesh &mesh = *instances[ii].mesh;
		for (cgltf_size pi = 0; pi < mesh.primitives_count; ++pi) {
			const cgltf_primitive &prim = mesh.primitives[pi];
			if (prim.type != cgltf_primitive_type_triangles) {
				std::cerr << "GLB extract: skipping non-TRIANGLES primitive in untextured merge\n";
				continue;
			}
			if (!FindAttribute(prim, cgltf_attribute_type_position))
				continue;
			const auto color   = PrimitiveBaseColor(prim);
			const auto pbr     = PrimitivePbrFactors(prim);
			const uint64_t key = QuantizeMaterial(color, pbr);
			size_t group_index = keys.size();
			for (size_t k = 0; k < keys.size(); ++k)
				if (keys[k] == key) {
					group_index = k;
					break;
				}
			if (group_index == keys.size()) {
				keys.push_back(key);
				groups.push_back({ color, pbr, {} });
			}
			groups[group_index].members.emplace_back(&prim, ii);
		}
	}
	return groups;
}

bool WriteColorGroupObj(const ColorGroup &group, const std::vector<MeshInstance> &instances,
                        const std::filesystem::path &obj_path)
{
	std::filesystem::create_directories(obj_path.parent_path());
	std::ofstream out(obj_path);
	if (!out)
		throw std::runtime_error("GLB extract: cannot write OBJ '" + obj_path.string() + "'");
	int vertex_count = 0;
	for (const auto &[prim, instance_index] : group.members)
		AppendObjFromPrimitive(*prim, instances[instance_index].xf, out, vertex_count, /*emit_uv=*/false);
	return vertex_count > 0;
}

void WritePng(const std::filesystem::path &png_path, const std::vector<uint8_t> &bytes)
{
	std::filesystem::create_directories(png_path.parent_path());
	std::ofstream out(png_path, std::ios::binary | std::ios::trunc);
	if (!out)
		throw std::runtime_error("GLB extract: cannot write PNG '" + png_path.string() + "'");
	out.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

struct CgltfDataDeleter
{
	void operator()(cgltf_data *data) const
	{
		if (data)
			cgltf_free(data);
	}
};

} // namespace

GlbVisualExtractResult ExtractGlbVisual(const std::filesystem::path &glb_abs)
{
	GlbVisualExtractResult result;

	if (!std::filesystem::exists(glb_abs))
		return result;

	// VFS keys meshes by basename only — filenames must be unique across all
	// GLBs (maira has many Link*_body.glb that would otherwise all become
	// mesh.obj). Cache identity depends only on file content, not on parsed
	// cgltf structure, so it can be resolved before touching cgltf at all.
	const std::string cache_key   = CacheDirName(glb_abs);
	const auto cache_dir          = std::filesystem::path(kCacheDir) / cache_key;
	const std::string unique_stem = glb_abs.stem().string() + "_" + cache_key;
	const auto obj_path           = cache_dir / (unique_stem + ".obj");
	const auto png_path           = cache_dir / (unique_stem + ".png");
	const auto part_path          = [&](size_t index) {
      return cache_dir / (unique_stem + "_p" + std::to_string(index) + ".obj");
	};

	if (std::filesystem::exists(obj_path) && std::filesystem::exists(png_path)) {
		// Full hit: previously written as a textured OBJ+PNG pair. This kind
		// carries no rgba override, so no cgltf work is needed at all.
		result.kind     = GlbVisualKind::TexturedObj;
		result.obj_path = obj_path;
		result.png_path = png_path;
		return result;
	}

	cgltf_options options{};
	cgltf_data *raw_data = nullptr;
	if (cgltf_parse_file(&options, glb_abs.string().c_str(), &raw_data) != cgltf_result_success || !raw_data) {
		std::cerr << "GLB extract: failed to parse '" << glb_abs.string() << "'\n";
		return result;
	}
	std::unique_ptr<cgltf_data, CgltfDataDeleter> data(raw_data);

	// Untextured cache hit: one OBJ per base color. The grouping needs only the material
	// structure from cgltf_parse_file, not the geometry buffers.
	const auto instances  = CollectMeshInstances(data.get());
	const auto groups     = GroupPrimitivesByColor(instances);
	const auto fill_parts = [&](GlbVisualExtractResult &r) {
		r.kind = GlbVisualKind::UntexturedObj;
		for (size_t i = 0; i < groups.size(); ++i) {
			GlbVisualPart part;
			part.obj_path  = part_path(i);
			part.has_rgba  = true;
			part.rgba      = groups[i].rgba;
			part.metallic  = groups[i].pbr.metallic;
			part.roughness = groups[i].pbr.roughness;
			r.parts.push_back(std::move(part));
		}
		r.obj_path = r.parts.front().obj_path;
		r.has_rgba = true;
		r.rgba     = r.parts.front().rgba;
	};
	bool parts_cached = !groups.empty();
	for (size_t i = 0; parts_cached && i < groups.size(); ++i)
		parts_cached = std::filesystem::exists(part_path(i));
	if (parts_cached) {
		fill_parts(result);
		return result;
	}

	// True miss: need the actual geometry/image bytes.
	if (cgltf_load_buffers(&options, data.get(), glb_abs.string().c_str()) != cgltf_result_success) {
		std::cerr << "GLB extract: failed to load buffers for '" << glb_abs.string() << "'\n";
		return result;
	}

	if (data->meshes_count == 0)
		return result;

	const cgltf_mesh &mesh0 = data->meshes[0];
	if (mesh0.primitives_count == 0)
		return result;

	cgltf_size total_prims = 0;
	for (cgltf_size mi = 0; mi < data->meshes_count; ++mi)
		total_prims += data->meshes[mi].primitives_count;
	if (data->materials_count > 1 || data->meshes_count > 1 || total_prims > 1) {
		std::cerr << "GLB extract: multi-part GLB '" << glb_abs.string() << "' (materials=" << data->materials_count
		          << ", meshes=" << data->meshes_count << ", primitives=" << total_prims << ")\n";
	}

	const cgltf_primitive &prim0 = mesh0.primitives[0];
	const cgltf_accessor *uv_acc = FindAttribute(prim0, cgltf_attribute_type_texcoord, 0);

	cgltf_material *mat = prim0.material;
	if (!mat && data->materials_count > 0)
		mat = data->materials;

	const cgltf_image *image = mat ? GetBaseColorImage(mat) : nullptr;
	const bool has_texture   = image && image->buffer_view && IsPngImage(image);

	if (has_texture && uv_acc) {
		const auto png_bytes = ReadImageBytes(image);
		if (!png_bytes.empty()) {
			const cgltf_node *mesh0_node = nullptr;
			for (cgltf_size ni = 0; ni < data->nodes_count && !mesh0_node; ++ni)
				if (data->nodes[ni].mesh == &mesh0)
					mesh0_node = &data->nodes[ni];
			// OBJ first: rejects non-TRIANGLES / missing POSITION before any cache file is written.
			WriteObjFromPrimitive(prim0, NodeXf(mesh0_node), obj_path, /*emit_uv=*/true);
			WritePng(png_path, png_bytes);

			result.kind     = GlbVisualKind::TexturedObj;
			result.obj_path = obj_path;
			result.png_path = png_path;
			return result;
		}
		// Fall through to untextured geometry.
	}

	// No usable baseColor texture: one untextured OBJ per distinct base color.
	if (groups.empty())
		return result;
	for (size_t i = 0; i < groups.size(); ++i) {
		if (!WriteColorGroupObj(groups[i], instances, part_path(i))) {
			std::filesystem::remove(part_path(i));
			return result; // StlOnly fallback; a partial part set must never be cached
		}
	}
	fill_parts(result);
	return result;
}

} // namespace mujoco_nexus
