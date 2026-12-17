// Changed by us (David P. Leins): per-viewer UI state, so each viewer's UI reads its own host guard and role.

#ifndef MUJOCO_STUDIO_UX_VIEWER_UI_CONTEXT_H_
#define MUJOCO_STUDIO_UX_VIEWER_UI_CONTEXT_H_

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include "studio/ux/camera_control.h"
#include "studio/ux/gui_theme.h"
#include "studio/ux/interaction.h"
#include "studio/ux/mutation_guard.h"
#include "studio/ux/viewer_role.h"

namespace mujoco::studio {

// The UI state of one viewer that draws Studio's UI: the native window or one Web viewer. App builds a viewer's UI
// and applies its input with that viewer's context, so that viewer's host guard and role decide, never another
// viewer's. Simulation state (model, data, run state, history) stays shared in App.
struct ViewerUiContext
{
	enum class Host
	{
		kNative,
		kWeb,
	};

	enum class SpecPropertiesMode
	{
		kSpec,
		kModel,
		kData,
	};

	// The scene view state (camera, perturb, visualization options, render flags) and the theme and font scale start
	// out owned by this context. App points its native context at its own members instead, which feed the physics
	// step, the host renderer and the native settings file.
	ViewerUiContext(Host host, MutationGuard may_mutate, ViewerRoleProvider role, TakeControlRequest take_control)
	    : host(host), may_mutate(std::move(may_mutate)), role(std::move(role)), take_control(std::move(take_control))
	{
		mjv_defaultCamera(&own_camera_);
		mjv_defaultPerturb(&own_perturb_);
		mjv_defaultOption(&own_vis_options_);
		// ADR-0012: group 2 is collision; hide it in interactive viewers by default.
		own_vis_options_.geomgroup[2] = 0;
		for (int i = 0; i < mjNRNDFLAG; i++) {
			own_render_flags_[i] = (mjRNDSTRING[i][1][0] == '1');
		}
	}

	ViewerUiContext(const ViewerUiContext &)            = delete;
	ViewerUiContext &operator=(const ViewerUiContext &) = delete;

	const Host host;

	// Asked before every action of this viewer that mutates the shared simulation; unset denies.
	MutationGuard may_mutate;
	ViewerRoleProvider role;
	TakeControlRequest take_control;
	TakeControlNotice take_control_notice;

	mjvCamera *camera      = &own_camera_;
	mjvPerturb *perturb    = &own_perturb_;
	mjvOption *vis_options = &own_vis_options_;
	mjtByte *render_flags  = own_render_flags_;
	GuiTheme *theme        = &own_theme_;
	float *font_scale      = &own_font_scale_;

	// Windows.
	bool help               = false;
	bool info               = false;
	bool profiler           = false;
	bool profiler_show_iter = false;
	bool options_panel      = true;
	bool toolbar            = true;
	bool view_gizmo         = true;
	bool status_bar         = true;
	bool console            = false;
	bool inspector_panel    = true;
	bool editor_panel       = false;
	bool full_screen        = false;
	bool style_editor       = false;
	bool imgui_demo         = false;
	bool implot_demo        = false;
	float editor_split      = -1;
	float explorer_split    = -1;

	int camera_idx = kTumbleCameraIdx;
	// Set while the viewer's browser moves the camera itself (and sends it back): drags, the wheel and the fly keys
	// then leave the camera alone, so the host and the browser never move it twice.
	bool client_moves_camera = false;
	ViewGizmoAnimation view_gizmo_animation;
	float cam_speed = kMinFlySpeed;

	// Spec explorer selection. Points into the shared spec, so App clears it whenever the model changes.
	SpecPropertiesMode spec_prop_mode = SpecPropertiesMode::kSpec;
	mjsElement *curr_element          = nullptr;

	// Watch.
	char watch_field[1000] = "qpos";
	int watch_index        = 0;

	// State.
	int state_sig = 0;
	std::vector<mjtNum> state;

	// The App model change this context's model-dependent state was last reset for.
	std::uint64_t model_change = 0;
	// The App camera reset this context's camera was last reset for; unset until its first reset.
	std::optional<std::uint64_t> camera_reset;

private:
	mjvCamera own_camera_;
	mjvPerturb own_perturb_;
	mjvOption own_vis_options_;
	mjtByte own_render_flags_[mjNRNDFLAG];
	// The native viewer's default theme.
	GuiTheme own_theme_   = GuiTheme::kDark;
	float own_font_scale_ = 1.0f;
};

// The context of the viewer that holds Active: the native one, the Web holder's, or null when the slot is vacant (or
// Web holds it but no Web frame has built its context yet). Both the Web viz feed and the physics perturb source use
// this one resolution, so they can never disagree on who is Active.
inline ViewerUiContext *ResolveActiveContext(std::optional<ViewerUiContext::Host> active, ViewerUiContext &native,
                                             ViewerUiContext *web)
{
	if (!active) {
		return nullptr;
	}
	return *active == ViewerUiContext::Host::kNative ? &native : web;
}

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_UX_VIEWER_UI_CONTEXT_H_
