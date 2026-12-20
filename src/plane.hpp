#pragma once

#include <lil/fourcc.h>
#include <lil/intel.h>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>

#include "src/gpu.hpp"

template <Generation G>
struct Plane final : PlaneOps<G> {
	// Allocates `count` primary planes of the pipe.
	static Plane *allocate(size_t count, uint32_t pipe_id, bool enabled) {
		static_assert(sizeof(Plane) == sizeof(LilPlane) && std::is_standard_layout_v<Plane>);

		auto planes = static_cast<Plane *>(lil_malloc(sizeof(Plane) * count));
		for (size_t i = 0; i < count; i++)
			new (&planes[i]) Plane{pipe_id, enabled};
		return planes;
	}

	static Plane *from(LilPlane *plane) { return static_cast<Plane *>(plane); }

private:
	Plane(uint32_t pipe_id, bool enabled) : PlaneOps<G>{} {
		static_assert(
		    requires(PlaneOps<G> &ops, GpuImpl<G> *gpu, GpuAddr address) {
			    PlaneOps<G>::formats();
			    ops.set_surface(gpu, address, address);
		    }, "PlaneOps<G> must provide formats() and set_surface()"
		);

		this->type = PRIMARY;
		this->enabled = enabled;
		this->pipe_id = pipe_id;
		this->pixel_format = FORMAT_XRGB8888;

		this->update_surface = [](LilGpu *gpu, LilPlane *plane, GpuAddr address, GpuAddr stride) {
			return from(plane)->set_surface(GpuImpl<G>::from(gpu), address, stride);
		};
		this->get_formats = [](LilGpu *, size_t *count) {
			auto supported = PlaneOps<G>::formats();
			*count = supported.size();
			return supported.data();
		};

		if constexpr (requires(PlaneOps<G> &ops, GpuImpl<G> *gpu) { ops.surface_pending(gpu); }) {
			this->update_pending = [](LilGpu *gpu, LilPlane *plane) {
				return from(plane)->surface_pending(GpuImpl<G>::from(gpu));
			};
		} else {
			this->update_pending = nullptr;
		}
	}
};
