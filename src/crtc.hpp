#pragma once

#include <lil/intel.h>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>

#include "src/gpu.hpp"
#include "src/plane.hpp"

template <Generation G>
struct Crtc final : CrtcOps<G> {
	// Allocates the CRTC of the connector, with one primary plane.
	static Crtc *create(
	    LilConnector *connector, uint32_t pipe_id, LilTranscoder transcoder, bool plane_enabled
	) {
		auto crtc = static_cast<Crtc *>(lil_malloc(sizeof(Crtc)));
		new (crtc) Crtc{connector, pipe_id, transcoder, plane_enabled};
		return crtc;
	}

	static Crtc *from(LilCrtc *crtc) { return static_cast<Crtc *>(crtc); }

	Plane<G> &primary() { return *Plane<G>::from(&this->planes[0]); }

private:
	Crtc(LilConnector *connector, uint32_t pipe_id, LilTranscoder transcoder, bool plane_enabled)
	: CrtcOps<G>{} {
		static_assert(
		    requires(CrtcOps<G> &ops, GpuImpl<G> *gpu) {
			    ops.modeset(gpu);
			    ops.disable(gpu);
		    }, "CrtcOps<G> must provide modeset() and disable()"
		);

		this->connector = connector;
		this->pipe_id = pipe_id;
		this->transcoder = transcoder;
		this->num_planes = 1;
		this->planes = Plane<G>::allocate(1, pipe_id, plane_enabled);

		this->commit_modeset = [](LilGpu *gpu, LilCrtc *crtc) -> LilError {
			if constexpr (std::is_void_v<decltype(from(crtc)->modeset(GpuImpl<G>::from(gpu)))>) {
				from(crtc)->modeset(GpuImpl<G>::from(gpu));
				return LIL_SUCCESS;
			} else {
				return from(crtc)->modeset(GpuImpl<G>::from(gpu));
			}
		};
		this->shutdown = [](LilGpu *gpu, LilCrtc *crtc) {
			from(crtc)->disable(GpuImpl<G>::from(gpu));
		};
	}
};
